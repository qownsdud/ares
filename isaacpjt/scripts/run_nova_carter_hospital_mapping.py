"""Drive Nova Carter through the hospital zones and save camera/RTX lidar samples.

Run the complete Isaac Sim + ROS 2 SLAM + RViz pipeline with:
  ~/ares/isaacpjt/scripts/launch_nova_carter_slam.sh

Run the simulation by itself with Isaac Sim's bundled Python:
  source /opt/ros/jazzy/setup.bash
  source ~/isaacsim/setup_ros_env.sh
  ~/isaacsim/python.sh ~/ares/isaacpjt/scripts/run_nova_carter_hospital_mapping.py

In GUI mode, the viewport follows Nova Carter from behind; --headless disables viewport tracking.
The launcher starts the converter, SLAM Toolbox, and RViz automatically and waits for /map.
RViz opens with Fixed Frame "map" and the /map and /nova_carter/lidar/scan displays enabled.

ROS 2 sensor topics:
  /nova_carter/camera/image_raw
  /nova_carter/camera/camera_info
  /nova_carter/lidar/points
  /clock
"""

import argparse
import json
import math
import time
from datetime import datetime
from pathlib import Path

parser = argparse.ArgumentParser()
parser.add_argument("--headless", action="store_true", help="Run without the GUI")
parser.add_argument("--output-dir", type=Path, help="Override the sensor output directory")
args, _ = parser.parse_known_args()

from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": args.headless, "enable_motion_bvh": True})

import numpy as np
import omni.graph.core as og
import omni.physx
import omni.usd
import usdrt.Sdf
from isaacsim.core.api import World
from isaacsim.core.utils.extensions import enable_extension
from isaacsim.core.utils.rotations import quat_to_rot_matrix
from isaacsim.core.utils.viewports import set_camera_view
from isaacsim.robot.wheeled_robots.controllers.differential_controller import DifferentialController
from isaacsim.robot.wheeled_robots.robots import WheeledRobot
from isaacsim.sensors.camera import Camera
from isaacsim.sensors.rtx import LidarRtx
from isaacsim.storage.native import get_assets_root_path
from pxr import Usd, UsdGeom, UsdPhysics

from hospital_zone_data import build_hospital_patrol_route

ISAACPJT_DIR = Path(__file__).resolve().parent.parent
HOSPITAL_USD = ISAACPJT_DIR / "scenes" / "hospital_fire_disaster.usd"
LIDAR_ANNOTATOR = "IsaacExtractRTXSensorPointCloudNoAccumulator"
COLLISION_ROOTS = (
    "/World/Disaster/AshCollapsePiles",
    "/World/Disaster/HospitalFireDebris",
    "/World/Disaster/EdgeProps",
)
OBSTACLE_COLLISION_HINTS = (
    "bed",
    "beam",
    "bench",
    "cabinet",
    "cart",
    "chair",
    "ceiling",
    "column",
    "counter",
    "desk",
    "dispenser",
    "drink",
    "door",
    "drawer",
    "equipment",
    "frame",
    "fridge",
    "gurney",
    "machine",
    "medical",
    "monitor",
    "partition",
    "pillar",
    "plant",
    "rack",
    "refrigerator",
    "shelf",
    "sink",
    "sofa",
    "stool",
    "stretcher",
    "table",
    "toilet",
    "trash",
    "trim",
    "vending",
    "wheelchair",
    "wall",
)
SPAWN_XY = np.array([4.6, -1.2], dtype=np.float32)
WHEEL_RADIUS = 0.04295
WHEEL_BASE = 0.4132
MAX_LINEAR_SPEED = 0.35
MAX_ANGULAR_SPEED = 0.90
LINEAR_HEADING_TOLERANCE = math.radians(15.0)
ARRIVAL_RADIUS = 0.40
CONNECTOR_ARRIVAL_RADIUS = 0.18
STUCK_TIMEOUT = 5.0
SENSOR_SETTLE_STEPS = 30
CHASE_CAMERA_DISTANCE = 3.5
CHASE_CAMERA_HEIGHT = 2.0
CHASE_CAMERA_LOOK_AHEAD = 0.8
CHASE_CAMERA_TARGET_HEIGHT = 0.45


def uninstance_hierarchy(root) -> None:
    while True:
        instanceable_prims = [
            prim for prim in Usd.PrimRange(root) if prim.IsInstanceable()
        ]
        if not instanceable_prims:
            return
        for prim in instanceable_prims:
            prim.SetInstanceable(False)


def disable_added_obstacle_collisions(stage) -> int:
    """Disable disaster debris and named hospital obstacles while retaining the floor."""
    disabled_paths: set[str] = set()
    for path in COLLISION_ROOTS:
        root = stage.GetPrimAtPath(path)
        if not root or not root.IsValid():
            raise RuntimeError(f"Expected obstacle prim is missing: {path}")
        uninstance_hierarchy(root)
        for prim in Usd.PrimRange(root):
            if prim.HasAPI(UsdPhysics.CollisionAPI):
                UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Set(False)
                disabled_paths.add(str(prim.GetPath()))

    hospital_root = stage.GetPrimAtPath("/World/Hospital")
    if not hospital_root or not hospital_root.IsValid():
        raise RuntimeError("Hospital root prim is missing: /World/Hospital")
    for child in hospital_root.GetChildren():
        if not any(hint in child.GetName().lower() for hint in OBSTACLE_COLLISION_HINTS):
            continue
        uninstance_hierarchy(child)
        for prim in Usd.PrimRange(child):
            if prim.HasAPI(UsdPhysics.CollisionAPI):
                UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Set(False)
                disabled_paths.add(str(prim.GetPath()))

    if not disabled_paths:
        raise RuntimeError("No obstacle colliders were found to disable")
    return len(disabled_paths)


def create_ros2_sensor_graph(camera: Camera, lidar: LidarRtx) -> None:
    camera_render_product = camera.get_render_product_path()
    lidar_render_product = lidar.get_render_product_path()
    if not camera_render_product or not lidar_render_product:
        raise RuntimeError("Camera or lidar render product is unavailable for ROS 2 publishing")

    keys = og.Controller.Keys
    og.Controller.edit(
        {"graph_path": "/ROS2_Sensors", "evaluator_name": "execution"},
        {
            keys.CREATE_NODES: [
                ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                ("ROS2Context", "isaacsim.ros2.bridge.ROS2Context"),
                ("CameraImage", "isaacsim.ros2.bridge.ROS2CameraHelper"),
                ("CameraInfo", "isaacsim.ros2.bridge.ROS2CameraInfoHelper"),
                ("LidarPointCloud", "isaacsim.ros2.bridge.ROS2RtxLidarHelper"),
                ("PublishTransformTree", "isaacsim.ros2.bridge.ROS2PublishTransformTree"),
                ("PublishClock", "isaacsim.ros2.bridge.ROS2PublishClock"),
                ("ReadSimulationTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
            ],
            keys.SET_VALUES: [
                ("CameraImage.inputs:renderProductPath", camera_render_product),
                ("CameraImage.inputs:topicName", "/nova_carter/camera/image_raw"),
                ("CameraImage.inputs:type", "rgb"),
                ("CameraImage.inputs:frameId", "FrontCamera"),
                ("CameraImage.inputs:frameSkipCount", 6),
                ("CameraInfo.inputs:renderProductPath", camera_render_product),
                ("CameraInfo.inputs:topicName", "/nova_carter/camera/camera_info"),
                ("CameraInfo.inputs:frameId", "FrontCamera"),
                ("CameraInfo.inputs:frameSkipCount", 6),
                ("LidarPointCloud.inputs:renderProductPath", lidar_render_product),
                ("LidarPointCloud.inputs:topicName", "/nova_carter/lidar/points"),
                ("LidarPointCloud.inputs:type", "point_cloud"),
                ("LidarPointCloud.inputs:frameId", "front_3d_lidar"),
                ("LidarPointCloud.inputs:frameSkipCount", 3),
                ("LidarPointCloud.inputs:fullScan", True),
                (
                    "PublishTransformTree.inputs:targetPrims",
                    [
                        usdrt.Sdf.Path("/World/Carter"),
                        usdrt.Sdf.Path("/World/Carter/chassis_link"),
                        usdrt.Sdf.Path("/World/Carter/chassis_link/FrontCamera"),
                        usdrt.Sdf.Path(
                            "/World/Carter/chassis_link/sensors/XT_32/PandarXT_32_10hz"
                        ),
                    ],
                ),
                ("PublishTransformTree.inputs:topicName", "/tf"),
                ("PublishClock.inputs:topicName", "/clock"),
            ],
            keys.CONNECT: [
                ("OnPlaybackTick.outputs:tick", "CameraImage.inputs:execIn"),
                ("OnPlaybackTick.outputs:tick", "CameraInfo.inputs:execIn"),
                ("OnPlaybackTick.outputs:tick", "LidarPointCloud.inputs:execIn"),
                ("OnPlaybackTick.outputs:tick", "PublishTransformTree.inputs:execIn"),
                ("OnPlaybackTick.outputs:tick", "PublishClock.inputs:execIn"),
                ("ROS2Context.outputs:context", "CameraImage.inputs:context"),
                ("ROS2Context.outputs:context", "CameraInfo.inputs:context"),
                ("ROS2Context.outputs:context", "LidarPointCloud.inputs:context"),
                ("ROS2Context.outputs:context", "PublishTransformTree.inputs:context"),
                ("ROS2Context.outputs:context", "PublishClock.inputs:context"),
                (
                    "ReadSimulationTime.outputs:simulationTime",
                    "PublishTransformTree.inputs:timeStamp",
                ),
                (
                    "ReadSimulationTime.outputs:simulationTime",
                    "PublishClock.inputs:timeStamp",
                ),
            ],
        },
    )


def get_yaw(orientation: np.ndarray) -> float:
    rotation = quat_to_rot_matrix(orientation)
    return math.atan2(float(rotation[1, 0]), float(rotation[0, 0]))


def set_chase_camera(position: np.ndarray, yaw: float) -> None:
    forward_x = math.cos(yaw)
    forward_y = math.sin(yaw)
    eye = np.array(
        [
            position[0] - CHASE_CAMERA_DISTANCE * forward_x,
            position[1] - CHASE_CAMERA_DISTANCE * forward_y,
            position[2] + CHASE_CAMERA_HEIGHT,
        ]
    )
    target = np.array(
        [
            position[0] + CHASE_CAMERA_LOOK_AHEAD * forward_x,
            position[1] + CHASE_CAMERA_LOOK_AHEAD * forward_y,
            position[2] + CHASE_CAMERA_TARGET_HEIGHT,
        ]
    )
    set_camera_view(eye=eye, target=target)


def get_drive_command(
    position: np.ndarray,
    yaw: float,
    goal_xy: np.ndarray,
    arrival_radius: float,
) -> tuple[float, float, float, float]:
    delta = goal_xy - position[:2]
    distance = float(np.linalg.norm(delta))
    if distance <= arrival_radius:
        return 0.0, 0.0, distance, 0.0

    desired_yaw = math.atan2(float(delta[1]), float(delta[0]))
    yaw_error = math.atan2(math.sin(desired_yaw - yaw), math.cos(desired_yaw - yaw))
    angular_speed = float(np.clip(1.6 * yaw_error, -MAX_ANGULAR_SPEED, MAX_ANGULAR_SPEED))
    linear_speed = (
        0.0
        if abs(yaw_error) > LINEAR_HEADING_TOLERANCE
        else min(MAX_LINEAR_SPEED, distance * 0.6)
    )
    return linear_speed, angular_speed, distance, abs(yaw_error)


def get_blocking_prim(scene_query, position: np.ndarray, goal_xy: np.ndarray, distance: float) -> str:
    direction = goal_xy - position[:2]
    direction_length = float(np.linalg.norm(direction))
    if direction_length == 0.0:
        return "none"
    direction /= direction_length
    ray_start_offset = 0.10
    origin = (
        float(position[0] + direction[0] * ray_start_offset),
        float(position[1] + direction[1] * ray_start_offset),
        float(position[2] + 0.10),
    )
    hit = scene_query.raycast_closest(
        origin,
        (float(direction[0]), float(direction[1]), 0.0),
        max(0.1, distance - ray_start_offset),
    )
    if not hit["hit"]:
        return "none"
    return hit.get("collision", "unknown")


def get_nearby_collision_prims(stage, position: np.ndarray, radius: float = 1.5) -> list[str]:
    root = stage.GetPrimAtPath("/World/Hospital")
    bounds_cache = UsdGeom.BBoxCache(
        Usd.TimeCode.Default(),
        [UsdGeom.Tokens.default_],
        useExtentsHint=True,
    )
    nearby: list[tuple[float, str]] = []
    for prim in Usd.PrimRange(root):
        if not prim.HasAPI(UsdPhysics.CollisionAPI):
            continue
        if not UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Get():
            continue

        bounds = bounds_cache.ComputeWorldBound(prim).ComputeAlignedRange()
        minimum = bounds.GetMin()
        maximum = bounds.GetMax()
        if maximum[2] < position[2] + 0.05 or minimum[2] > position[2] + 0.7:
            continue

        dx = max(float(minimum[0] - position[0]), 0.0, float(position[0] - maximum[0]))
        dy = max(float(minimum[1] - position[1]), 0.0, float(position[1] - maximum[1]))
        distance = math.hypot(dx, dy)
        if distance <= radius:
            nearby.append((distance, str(prim.GetPath())))

    nearby.sort()
    return [f"{path} ({distance:.2f}m)" for distance, path in nearby[:10]]


def save_sensor_sample(
    index: int,
    zone_name: str,
    robot,
    camera: Camera,
    lidar: LidarRtx,
    world: World,
    output_dir: Path,
    manifest,
) -> None:
    for _ in range(SENSOR_SETTLE_STEPS):
        world.step(render=True)

    rgba = camera.get_rgba(device="cpu")
    lidar_frame = lidar.get_current_frame().get(LIDAR_ANNOTATOR)
    if rgba is None:
        raise RuntimeError(f"Camera has no image data at zone {zone_name}")
    if not lidar_frame or "data" not in lidar_frame:
        raise RuntimeError(f"RTX lidar has no point-cloud data at zone {zone_name}")

    rgba = np.asarray(rgba)
    lidar_points = np.asarray(lidar_frame["data"])
    if rgba.size == 0 or lidar_points.size == 0:
        raise RuntimeError(f"Camera or lidar returned an empty sample at zone {zone_name}")

    position, orientation = robot.get_world_pose()
    yaw = get_yaw(orientation)
    sample_name = f"{index:03d}_{zone_name}.npz"
    np.savez_compressed(
        output_dir / sample_name,
        rgba=rgba,
        lidar_points=lidar_points,
        lidar_transform=np.asarray(lidar_frame["info"]["transform"]),
        position=np.asarray(position),
        yaw=np.float32(yaw),
        simulation_time=np.float32(world.current_time),
    )
    manifest.write(
        json.dumps(
            {
                "index": index,
                "zone": zone_name,
                "file": sample_name,
                "simulation_time": world.current_time,
                "position": np.asarray(position).tolist(),
                "yaw": yaw,
                "camera_shape": list(rgba.shape),
                "lidar_points": int(lidar_points.shape[0]),
            }
        )
        + "\n"
    )
    manifest.flush()
    print(
        f"[CAPTURE {index:02d}] {zone_name}: "
        f"camera={rgba.shape}, lidar_points={lidar_points.shape[0]}",
        flush=True,
    )


def main() -> None:
    if not HOSPITAL_USD.is_file():
        raise FileNotFoundError(f"Hospital scene not found: {HOSPITAL_USD}")

    enable_extension("omni.flowusd")
    enable_extension("isaacsim.ros2.bridge")
    simulation_app.update()

    assets_root = get_assets_root_path()
    if not assets_root:
        raise RuntimeError("Could not resolve the Isaac Sim asset root")

    output_dir = args.output_dir
    if output_dir is None:
        run_stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        output_dir = ISAACPJT_DIR / "data" / "nova_carter_mapping" / run_stamp
    output_dir = output_dir.expanduser().resolve()
    output_dir.mkdir(parents=True, exist_ok=True)

    context = omni.usd.get_context()
    context.open_stage(str(HOSPITAL_USD))
    for _ in range(5):
        simulation_app.update()
    stage = context.get_stage()
    if stage is None:
        raise RuntimeError(f"Could not open hospital stage: {HOSPITAL_USD}")

    disabled_count = disable_added_obstacle_collisions(stage)
    print(
        f"[COLLISION] Disabled {disabled_count} obstacle colliders; "
        "hospital floor and Nova Carter colliders remain enabled.",
        flush=True,
    )

    world = World(stage_units_in_meters=1.0, physics_dt=1.0 / 100.0, rendering_dt=1.0 / 30.0)
    carter = world.scene.add(
        WheeledRobot(
            prim_path="/World/Carter",
            name="nova_carter",
            wheel_dof_names=["joint_wheel_left", "joint_wheel_right"],
            create_robot=True,
            usd_path=assets_root + "/Isaac/Robots/NVIDIA/NovaCarter/nova_carter.usd",
            position=np.array([SPAWN_XY[0], SPAWN_XY[1], 0.5]),
        )
    )
    camera = world.scene.add(
        Camera(
            prim_path="/World/Carter/chassis_link/FrontCamera",
            name="front_camera",
            frequency=5,
            resolution=(320, 240),
            translation=np.array([0.35, 0.0, 0.28]),
            orientation=np.array([1.0, 0.0, 0.0, 0.0]),
            annotator_device="cpu",
        )
    )
    lidar = world.scene.add(
        LidarRtx(
            prim_path="/World/Carter/chassis_link/sensors/XT_32/PandarXT_32_10hz",
            name="front_lidar",
        )
    )

    world.reset()
    lidar.attach_annotator(LIDAR_ANNOTATOR)
    lidar.enable_visualization()
    create_ros2_sensor_graph(camera, lidar)
    scene_query = omni.physx.get_physx_scene_query_interface()
    controller = DifferentialController(
        name="nova_carter_diff_drive",
        wheel_radius=WHEEL_RADIUS,
        wheel_base=WHEEL_BASE,
        max_linear_speed=MAX_LINEAR_SPEED,
        max_angular_speed=MAX_ANGULAR_SPEED,
    )
    route = build_hospital_patrol_route()
    target_zone_count = sum(waypoint[0] is not None for waypoint in route)
    print(f"[ROUTE] Capturing all {target_zone_count} hospital zones", flush=True)

    if not args.headless:
        initial_position, initial_orientation = carter.get_world_pose()
        set_chase_camera(initial_position, get_yaw(initial_orientation))

    world.play()

    route_index = 0
    capture_index = 0
    frame_count = 0
    best_distance = float("inf")
    best_heading_error = float("inf")
    last_progress_time = world.current_time
    last_status_time = world.current_time
    manifest_path = output_dir / "manifest.jsonl"

    with manifest_path.open("w", encoding="utf-8") as manifest:
        while simulation_app.is_running() and route_index < len(route):
            world.step(render=True)
            frame_count += 1
            if not world.is_playing():
                continue

            waypoint_name, target_x, target_y = route[route_index]
            position, orientation = carter.get_world_pose()
            yaw = get_yaw(orientation)
            if not args.headless:
                set_chase_camera(position, yaw)
            linear_speed, angular_speed, distance, heading_error = get_drive_command(
                position,
                yaw,
                np.array([target_x, target_y], dtype=np.float32),
                CONNECTOR_ARRIVAL_RADIUS if waypoint_name is None else ARRIVAL_RADIUS,
            )

            arrival_radius = CONNECTOR_ARRIVAL_RADIUS if waypoint_name is None else ARRIVAL_RADIUS
            if distance <= arrival_radius:
                carter.apply_wheel_actions(controller.forward(command=[0.0, 0.0]))
                if waypoint_name is not None:
                    save_sensor_sample(
                        capture_index,
                        waypoint_name,
                        carter,
                        camera,
                        lidar,
                        world,
                        output_dir,
                        manifest,
                    )
                    capture_index += 1
                route_index += 1
                best_distance = float("inf")
                best_heading_error = float("inf")
                last_progress_time = world.current_time
                continue

            carter.apply_wheel_actions(controller.forward(command=[linear_speed, angular_speed]))
            if distance < best_distance - 0.10 or heading_error < best_heading_error - 0.10:
                best_distance = min(best_distance, distance)
                best_heading_error = min(best_heading_error, heading_error)
                last_progress_time = world.current_time
            elif world.current_time - last_progress_time > STUCK_TIMEOUT:
                target_label = waypoint_name or f"connector ({target_x:.1f}, {target_y:.1f})"
                blocker = get_blocking_prim(
                    scene_query,
                    position,
                    np.array([target_x, target_y], dtype=np.float32),
                    distance,
                )
                nearby_colliders = get_nearby_collision_prims(stage, position)
                nearby = ", ".join(nearby_colliders) if nearby_colliders else "none"
                joint_velocities = np.round(carter.get_joint_velocities(), 3)
                message = (
                    f"Nova Carter stopped making progress toward {target_label} at "
                    f"{np.round(position, 2)} with heading error "
                    f"{math.degrees(heading_error):.1f} degrees; drive command "
                    f"(linear={linear_speed:.2f} m/s, angular={angular_speed:.2f} rad/s); "
                    f"joint velocities={joint_velocities}; "
                    f"blocking prim: {blocker}; "
                    f"nearby collision prims: {nearby}"
                )
                print(f"[ERROR] {message}", flush=True)
                carter.apply_wheel_actions(controller.forward(command=[0.0, 0.0]))
                if args.headless:
                    raise RuntimeError(message)

                world.pause()
                print(
                    "[PAUSED] Isaac Sim remains open for inspection. "
                    "Close the window when you are done.",
                    flush=True,
                )
                while simulation_app.is_running():
                    simulation_app.update()
                return

            if world.current_time - last_status_time >= 10.0:
                target_label = waypoint_name or f"connector ({target_x:.1f}, {target_y:.1f})"
                print(
                    f"[NAV] target={target_label} distance={distance:.2f}m "
                    f"position={np.round(position[:2], 2)} "
                    f"captured={capture_index}/{target_zone_count}",
                    flush=True,
                )
                last_status_time = world.current_time

    if route_index != len(route) or capture_index != target_zone_count:
        raise RuntimeError(
            f"Simulation stopped before route completion: "
            f"captured {capture_index}/{target_zone_count} zones"
        )

    carter.apply_wheel_actions(controller.forward(command=[0.0, 0.0]))
    world.stop()
    print(f"[DONE] Saved {capture_index} samples under {output_dir}", flush=True)


if __name__ == "__main__":
    try:
        main()
    finally:
        simulation_app.close()
