"""Run URDF-imported Unitree Go2 with the 2026 pretrained rough-terrain RL policy
inside the Fire-Damaged Hospital Disaster scene (Stratified Ceiling Smoke + Burned Rough Terrain).

- Robot: Unitree Go2 imported from go2_description.urdf -> assets/go2/go2_from_urdf.usd
- RL Policy: cagataydev/strands-isaaclab-go2-rough-policy (2026-09-29, 97.9% success rate)
- Scene: scenes/hospital_fire_disaster.usd
  * Stratified black ceiling smoke (dense near ceiling, clear air below Z=1.4m)
  * 8 focused high-res NVIDIA Flow roaring fire plumes
  * Fire-burned sagging ceiling panels & blackout interior (NO earthquake furniture barricades)
  * Open, continuous 3~11cm charred rough terrain across corridors & rooms for Go2 traversal!

Usage:
  ~/isaacsim/python.sh ~/ares/isaacpjt/scripts/run_go2_hospital_disaster.py
"""

import math
import os
import time
import csv
import json
import argparse
from pathlib import Path

ISAACPJT_DIR = Path(__file__).resolve().parent.parent
FIRE_MODEL_DEFAULT = ISAACPJT_DIR / "runs/go2_thermal/wispy_curriculum_100ep/weights/best.pt"
FIRE_EVAL_OUTPUT_DEFAULT = ISAACPJT_DIR / "runs/wispy_hospital_eval"

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument(
    "--wispy-fire-eval",
    action="store_true",
    help="Replace scene fires with six WispyFire sites and record Go2 RGB/thermal detections",
)
parser.add_argument("--fire-model", type=Path, default=FIRE_MODEL_DEFAULT)
parser.add_argument("--fire-eval-output", type=Path, default=FIRE_EVAL_OUTPUT_DEFAULT)
parser.add_argument("--eval-frames", type=int, default=2500)
parser.add_argument("--eval-stride", type=int, default=10)
args, _ = parser.parse_known_args()
if args.wispy_fire_eval and (args.eval_frames < 1 or args.eval_stride < 1):
    parser.error("--eval-frames and --eval-stride must be positive")

from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": False})

import carb.settings
import numpy as np
import omni.physx
import omni.usd
import torch
from isaacsim.core.api import World
from isaacsim.core.prims import SingleArticulation
from isaacsim.core.utils.extensions import enable_extension
from isaacsim.core.utils.rotations import quat_to_rot_matrix
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.core.utils.types import ArticulationAction
from isaacsim.core.utils.viewports import set_camera_view
from pxr import Gf, UsdGeom, UsdLux, UsdPhysics

HOSPITAL_USD = str(ISAACPJT_DIR / "scenes" / "hospital_fire_disaster.usd")
GO2_URDF_USD = str(ISAACPJT_DIR / "assets" / "go2" / "go2_from_urdf.usd")
POLICY_PATH = ISAACPJT_DIR / "policies" / "go2" / "rough_2026" / "policy.pt"
SNAP_PATH = os.environ.get("GO2_HOSPITAL_SNAP", "")

POLICY_JOINT_ORDER = [
    "FL_hip_joint",
    "FR_hip_joint",
    "RL_hip_joint",
    "RR_hip_joint",
    "FL_thigh_joint",
    "FR_thigh_joint",
    "RL_thigh_joint",
    "RR_thigh_joint",
    "FL_calf_joint",
    "FR_calf_joint",
    "RL_calf_joint",
    "RR_calf_joint",
]

DEFAULT_POS_BY_NAME = {
    "FL_hip_joint": 0.1,
    "RL_hip_joint": 0.1,
    "FR_hip_joint": -0.1,
    "RR_hip_joint": -0.1,
    "FL_thigh_joint": 0.8,
    "FR_thigh_joint": 0.8,
    "RL_thigh_joint": 1.0,
    "RR_thigh_joint": 1.0,
    "FL_calf_joint": -1.5,
    "FR_calf_joint": -1.5,
    "RL_calf_joint": -1.5,
    "RR_calf_joint": -1.5,
}

ACTION_SCALE = 0.25
SPAWN_POS = np.array([3.4, 1.25, 0.42], dtype=np.float32)
SPAWN_YAW = math.radians(176.0)
SPAWN_QUAT = np.array([math.cos(SPAWN_YAW * 0.5), 0.0, 0.0, math.sin(SPAWN_YAW * 0.5)], dtype=np.float32)

# Patrol right down the open burning Lobby -> Main Hallway -> West Rooms & back!
WAYPOINTS = [
    np.array([1.0, 1.35], dtype=np.float32),
    np.array([-3.2, 1.45], dtype=np.float32),
    np.array([-8.0, 1.65], dtype=np.float32),
    np.array([-14.0, 1.75], dtype=np.float32),
    np.array([-19.5, 1.95], dtype=np.float32),
    np.array([-14.0, 1.75], dtype=np.float32),
    np.array([-4.5, 1.50], dtype=np.float32),
    np.array([2.5, 1.30], dtype=np.float32),
]

GX = np.linspace(-0.8, 0.8, 17, dtype=np.float32)
GY = np.linspace(-0.5, 0.5, 11, dtype=np.float32)

WISPY_FIRE_SITES = (
    ("dark_1", "dark", (0.7, 1.65, 0.33)),
    ("dark_2", "dark", (1.2, 2.35, 0.33)),
    ("medium_1", "medium", (-2.6, 1.25, 0.33)),
    ("medium_2", "medium", (-6.4, 2.45, 0.33)),
    ("bright_1", "bright", (-10.8, 1.35, 0.33)),
    ("bright_2", "bright", (-15.5, 2.35, 0.33)),
)


def apply_rtx_disaster_settings():
    settings = carb.settings.get_settings()
    settings.set("/rtx/flow/enabled", True)
    settings.set("/rtx/flow/pathTracingEnabled", True)
    settings.set("/rtx/flow/rayTracedReflectionsEnabled", True)
    settings.set("/rtx/flow/rayTracedTranslucencyEnabled", True)
    settings.set("/rtx/flow/rayTracedShadowsEnabled", True)
    settings.set("/rtx/flow/maxBlocks", 8192)

    settings.set("/rtx/fog/enabled", True)
    settings.set("/rtx/fog/fogZup/enabled", True)
    settings.set_float_array("/rtx/fog/fogColor", [0.04, 0.035, 0.035])
    settings.set("/rtx/fog/fogColorIntensity", 0.80)
    settings.set("/rtx/fog/fogStartDist", 12.0)
    settings.set("/rtx/fog/fogEndDist", 45.0)
    settings.set("/rtx/fog/fogDistanceDensity", 0.35)
    settings.set("/rtx/fog/fogStartHeight", 0.0)
    settings.set("/rtx/fog/fogHeightDensity", 0.0)
    settings.set("/rtx/fog/fogHeightFalloff", 1.0)


def add_wispy_fire_evaluation(stage):
    from level3_fire import Level3Fire

    for path in (
        "/World/Disaster/FlowFire",
        "/World/Disaster/FireHearths",
        "/World/Disaster/Lights",
        "/World/Disaster/SmokeCanopy",
    ):
        prim = stage.GetPrimAtPath(path)
        if prim and prim.IsValid():
            prim.SetActive(False)

    root = "/World/WispyFireEvaluation"
    UsdGeom.Xform.Define(stage, root)
    UsdGeom.Xform.Define(stage, f"{root}/Lighting")
    fires = []
    for name, difficulty, position in WISPY_FIRE_SITES:
        fire_root = f"{root}/Fire_{name}"
        fires.append(
            Level3Fire(
                stage,
                {
                    "enabled": True,
                    "root": fire_root,
                    "position": list(position),
                    "width_m": 0.95,
                    "height_m": 1.25,
                    "ceiling_z": 2.95,
                    "smoke": 0.22,
                    "cell_m": 0.02,
                    "max_blocks": 4096,
                    "light": 0.0,
                    "rail_bounce": 0.0,
                },
            )
        )
        print(
            f"[WISPY] Placed {name} difficulty={difficulty} at {position}",
            flush=True,
        )

    light_settings = {
        "dark": (1300.0, (0.38, 0.46, 0.68)),
        "medium": (9000.0, (0.78, 0.84, 0.94)),
        "bright": (42000.0, (1.0, 0.76, 0.54)),
    }
    for difficulty, (intensity, color) in light_settings.items():
        center = {
            "dark": (-0.3, 1.9),
            "medium": (-4.5, 1.9),
            "bright": (-13.2, 1.9),
        }[difficulty]
        light = UsdLux.SphereLight.Define(stage, f"{root}/Lighting/{difficulty}")
        light.CreateIntensityAttr(intensity)
        light.CreateRadiusAttr(2.4 if difficulty != "bright" else 4.0)
        light.CreateTreatAsPointAttr(True)
        light.CreateColorAttr(Gf.Vec3f(*color))
        UsdGeom.XformCommonAPI(light).SetTranslate(Gf.Vec3d(*center, 2.35))

    return fires


def fire_visible_from_go2(position: np.ndarray, yaw: float) -> tuple[bool, str, float]:
    nearest_name = "none"
    nearest_distance = float("inf")
    visible_name = "none"
    visible_distance = float("inf")
    half_fov = math.radians(36.9)
    for name, _, (fire_x, fire_y, _) in WISPY_FIRE_SITES:
        dx = fire_x - float(position[0])
        dy = fire_y - float(position[1])
        distance = math.hypot(dx, dy)
        angle = math.atan2(math.sin(math.atan2(dy, dx) - yaw), math.cos(math.atan2(dy, dx) - yaw))
        if distance < nearest_distance:
            nearest_name = name
            nearest_distance = distance
        if 0.45 < distance <= 8.0 and abs(angle) <= half_fov:
            if distance < visible_distance:
                visible_name = name
                visible_distance = distance
    if visible_name != "none":
        return True, visible_name, visible_distance
    return False, nearest_name, nearest_distance


def mount_fire_evaluation_camera(stage, viewport):
    from pxr import Gf

    camera_mount = stage.GetPrimAtPath("/World/Go2/front_camera")
    if not camera_mount.IsValid():
        raise RuntimeError("The Go2 URDF has no front_camera link")
    camera = UsdGeom.Camera.Define(stage, camera_mount.GetPath().AppendChild("RGB"))
    pitch = math.radians(17.0)
    c, s = math.cos(pitch), math.sin(pitch)
    camera.AddTransformOp().Set(
        Gf.Matrix4d(
            0, -1, 0, 0,
            -s, 0, c, 0,
            -c, 0, -s, 0,
            0, 0, 0, 1,
        )
    )
    camera.CreateFocalLengthAttr(16.0)
    camera.CreateHorizontalApertureAttr(24.0)
    camera.CreateVerticalApertureAttr(18.0)
    camera.CreateClippingRangeAttr(Gf.Vec2f(0.05, 30.0))
    viewport.camera_path = camera.GetPath()
    viewport.resolution = (640, 480)
    return camera.GetPath()


def save_fire_eval_frame(cv2, output: Path, frame_index: int, panels, expected: bool, detected: bool):
    panel = np.hstack(panels)
    ground_truth = "FIRE IN VIEW" if expected else "NO FIRE IN VIEW"
    prediction = "DETECTED" if detected else "NO DETECTION"
    panel = cv2.copyMakeBorder(panel, 0, 34, 0, 0, cv2.BORDER_CONSTANT, value=(28, 23, 21))
    cv2.putText(
        panel,
        f"{ground_truth}  |  {prediction}",
        (16, 600),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.62,
        (70, 235, 120) if detected == expected else (40, 80, 255),
        2,
        cv2.LINE_AA,
    )
    path = output / f"frame_{frame_index:05d}.png"
    if not cv2.imwrite(str(path), panel):
        raise RuntimeError(f"Could not write fire evaluation frame: {path}")


def raycast_height_scan(scene_query, pos: np.ndarray, yaw: float) -> np.ndarray:
    """17x11 (187-ray) PhysX downward height scan across charred rough terrain & debris."""
    cy, sy = math.cos(yaw), math.sin(yaw)
    scan = np.empty(11 * 17, dtype=np.float32)
    idx = 0
    ray_dir = (0.0, 0.0, -1.0)
    start_z = float(pos[2]) + 0.30

    for dy in GY:
        for dx in GX:
            wx = float(pos[0]) + cy * float(dx) - sy * float(dy)
            wy = float(pos[1]) + sy * float(dx) + cy * float(dy)
            z_cur = start_z
            hit_z = 0.0
            for _ in range(3):
                hit = scene_query.raycast_closest((wx, wy, z_cur), ray_dir, 2.5)
                if not hit["hit"]:
                    hit_z = 0.0
                    break
                col_path = hit.get("collision", "")
                if "/World/Go2" in col_path:
                    z_cur = float(hit["position"][2]) - 0.02
                    continue
                hit_z = float(hit["position"][2])
                break
            scan[idx] = float(np.clip(float(pos[2]) - hit_z - 0.5, -1.0, 1.0))
            idx += 1
    return scan


def compute_nav_command(
    scene_query,
    pos: np.ndarray,
    yaw: float,
    goal_xy: np.ndarray,
    height_scan: np.ndarray,
    proj_gravity: np.ndarray,
    prev_vx: float,
) -> np.ndarray:
    """Waypoint tracking + wall/edge avoidance + rough-terrain adaptive speed."""
    to_goal = goal_xy - pos[:2]
    if float(np.linalg.norm(to_goal)) < 1e-3:
        return np.zeros(3, dtype=np.float32)

    target_yaw = math.atan2(float(to_goal[1]), float(to_goal[0]))
    yaw_err = math.atan2(math.sin(target_yaw - yaw), math.cos(target_yaw - yaw))

    # Horizontal 5-ray fan (including wide shoulder rays) to smoothly avoid walls & desk corners
    ray_origin = (float(pos[0]), float(pos[1]), float(pos[2]) + 0.02)
    angles = [-0.95, -0.38, 0.0, 0.38, 0.95]
    dists = []
    for a in angles:
        ang = yaw + a
        d_vec = (math.cos(ang), math.sin(ang), 0.0)
        hit = scene_query.raycast_closest(ray_origin, d_vec, 2.0)
        if hit["hit"] and "/World/Go2" not in hit.get("collision", ""):
            dists.append(float(hit["distance"]))
        else:
            dists.append(2.0)

    left_clear = 0.5 * (dists[3] + dists[4])
    right_clear = 0.5 * (dists[0] + dists[1])
    center_clear = dists[2]

    avoid_wz = 0.0
    if center_clear < 1.10 or min(dists[1], dists[3]) < 0.78 or min(dists[0], dists[4]) < 0.52:
        avoid_wz = 0.90 if left_clear >= right_clear else -0.90

    wz = float(np.clip(1.15 * yaw_err + avoid_wz, -0.90, 0.90))

    front_grid = height_scan.reshape(11, 17)[:, 9:]
    front_std = float(np.std(front_grid))
    tilt = float(np.linalg.norm(proj_gravity[:2]))
    difficulty = float(np.clip(front_std * 5.0 + tilt * 1.1, 0.0, 1.0))

    target_vx = (1.05 - 0.45 * difficulty) - 0.20 * abs(yaw_err)
    if center_clear < 0.60:
        target_vx = 0.30
    target_vx = float(np.clip(target_vx, 0.30, 1.10))
    vx = 0.85 * prev_vx + 0.15 * target_vx
    return np.array([vx, 0.0, wz], dtype=np.float32)


def main():
    enable_extension("omni.flowusd")
    simulation_app.update()
    apply_rtx_disaster_settings()

    ctx = omni.usd.get_context()
    ctx.open_stage(HOSPITAL_USD)
    for _ in range(5):
        simulation_app.update()
    apply_rtx_disaster_settings()

    stage = ctx.get_stage()

    # Blackout original bright hospital ceiling lights & fixtures
    if stage:
        original_light_scale = 0.0 if args.wispy_fire_eval else 0.04
        for prim in stage.Traverse():
            pstr = str(prim.GetPath())
            if not pstr.startswith("/World/Hospital/"):
                continue
            pname = prim.GetName().lower()
            if "geo_m_light" in pname or "light_test" in pname:
                UsdGeom.Imageable(prim).MakeInvisible()
            elif prim.IsA(UsdLux.LightAPI) or "Light" in prim.GetTypeName():
                inten = prim.GetAttribute("inputs:intensity") or prim.GetAttribute("intensity")
                if inten and inten.IsValid():
                    val = inten.Get()
                    if isinstance(val, (int, float)) and val > 15.0:
                        inten.Set(float(val) * original_light_scale)

    eval_output = None
    eval_fires = []
    if args.wispy_fire_eval:
        if not stage:
            raise RuntimeError("Hospital USD stage did not open")
        model_path = args.fire_model.expanduser().resolve()
        if not model_path.is_file():
            raise FileNotFoundError(f"Fire model checkpoint not found: {model_path}")
        eval_output = args.fire_eval_output.expanduser().resolve()
        if eval_output.exists():
            raise FileExistsError(
                f"Evaluation output already exists: {eval_output}; choose a new --fire-eval-output"
            )
        eval_output.mkdir(parents=True)
        stage.SetEditTarget(stage.GetSessionLayer())
        eval_fires = add_wispy_fire_evaluation(stage)
        (eval_output / "evaluation_config.json").write_text(
            json.dumps(
                {
                    "model": str(model_path),
                    "frames": args.eval_frames,
                    "stride": args.eval_stride,
                    "sites": [
                        {"name": name, "difficulty": difficulty, "position": position}
                        for name, difficulty, position in WISPY_FIRE_SITES
                    ],
                    "ground_truth": "geometric horizontal FOV and 8m range; occlusion not checked",
                },
                indent=2,
            )
        )

    world = World(stage_units_in_meters=1.0, physics_dt=1.0 / 200.0, rendering_dt=1.0 / 50.0)

    # Spawn URDF-imported Unitree Go2 with "force" angular drives
    add_reference_to_stage(GO2_URDF_USD, "/World/Go2")
    if stage:
        for prim in stage.Traverse():
            if "/World/Go2" in str(prim.GetPath()) and prim.IsA(UsdPhysics.RevoluteJoint):
                drv = UsdPhysics.DriveAPI.Get(prim, "angular")
                if drv:
                    drv.CreateTypeAttr("force")

    robot = SingleArticulation(
        prim_path="/World/Go2",
        name="go2",
        position=SPAWN_POS,
        orientation=SPAWN_QUAT,
    )
    world.scene.add(robot)
    world.reset()

    eval_model = None
    eval_detect = None
    eval_views = None
    eval_cv2 = None
    eval_rgb = None
    eval_csv_file = None
    eval_writer = None
    eval_timeline = None
    eval_counts = {"TP": 0, "FP": 0, "TN": 0, "FN": 0}
    eval_zone_counts = {
        difficulty: {"samples": 0, "detected": 0, "missed": 0}
        for difficulty in ("dark", "medium", "bright")
    }
    if args.wispy_fire_eval:
        import cv2
        import omni.replicator.core as rep
        import omni.timeline as omni_timeline
        from go2_thermal import detect as detect_fire, views as fire_views
        from omni.kit.viewport.utility import get_active_viewport
        from ultralytics import YOLO

        eval_cv2 = cv2
        eval_detect = detect_fire
        eval_views = fire_views
        eval_model = YOLO(str(model_path))
        eval_device = "cuda:0" if torch.cuda.is_available() else "cpu"
        eval_model.to(eval_device)
        eval_timeline = omni_timeline.get_timeline_interface()
        viewport = get_active_viewport()
        if viewport is None:
            raise RuntimeError("No active Isaac Sim viewport for fire evaluation")
        camera_path = mount_fire_evaluation_camera(stage, viewport)
        for _ in range(10):
            simulation_app.update()
        eval_rgb = rep.AnnotatorRegistry.get_annotator("rgb")
        eval_rgb.attach(viewport.get_render_product_path())
        eval_csv_file = (eval_output / "frames.csv").open("w", newline="", buffering=1)
        eval_writer = csv.DictWriter(
            eval_csv_file,
            fieldnames=(
                "frame",
                "sim_time",
                "robot_x",
                "robot_y",
                "yaw_deg",
                "fire_in_view",
                "nearest_fire",
                "distance_m",
                "detected",
                "mask_pixels",
                "thermal_pixels",
            ),
        )
        eval_writer.writeheader()
        print(
            f"[WISPY EVAL] model={model_path} device={eval_device} camera={camera_path} "
            f"output={eval_output}",
            flush=True,
        )

    dof_names = list(robot.dof_names)
    sim_to_pol = np.array([dof_names.index(n) for n in POLICY_JOINT_ORDER], dtype=np.int64)
    pol_to_sim = np.array([POLICY_JOINT_ORDER.index(n) for n in dof_names], dtype=np.int64)

    default_pos_pol = np.array([DEFAULT_POS_BY_NAME[n] for n in POLICY_JOINT_ORDER], dtype=np.float32)
    default_pos_sim = default_pos_pol[pol_to_sim]
    kps = np.full(12, 25.0, dtype=np.float32)
    kds = np.full(12, 0.5, dtype=np.float32)

    policy = torch.jit.load(str(POLICY_PATH), map_location="cpu")
    policy.eval()
    scene_query = omni.physx.get_physx_scene_query_interface()

    fire_lights = []
    emergency_lights = []
    smoke_layers = []
    if stage:
        lights_root = stage.GetPrimAtPath("/World/Disaster/Lights")
        if lights_root and lights_root.IsValid():
            for idx, child in enumerate(lights_root.GetChildren()):
                light = UsdLux.SphereLight(child)
                inten_attr = light.GetIntensityAttr()
                if not inten_attr or not inten_attr.IsValid():
                    continue
                base_val = float(inten_attr.Get() or 24000.0)
                if child.GetName().startswith("FireLight_"):
                    fire_lights.append((inten_attr, base_val, idx * 1.37))
                elif child.GetName().startswith("EmergencyRed_"):
                    emergency_lights.append((inten_attr, base_val, idx * 0.9))

        canopy_root = stage.GetPrimAtPath("/World/Disaster/SmokeCanopy")
        if canopy_root and canopy_root.IsValid():
            for idx, child in enumerate(canopy_root.GetChildren()):
                xf = UsdGeom.XformCommonAPI(child)
                speed_x = 0.22 * (1.0 if idx % 2 == 0 else -0.8) * (1.0 + 0.1 * idx)
                speed_y = 0.14 * (-1.0 if idx % 3 == 0 else 0.7)
                smoke_layers.append((xf, speed_x, speed_y))

    if not args.wispy_fire_eval:
        set_camera_view(
            eye=np.array([4.8, 0.3, 1.52]),
            target=np.array([-1.5, 2.1, 0.72]),
        )

    goal_idx = 0
    last_action_pol = np.zeros(12, dtype=np.float32)
    base_command = np.array([0.75, 0.0, 0.0], dtype=np.float32)
    physics_step = 0
    decimation = 4
    first_step = True
    reset_needed = False
    patrol_enabled = not args.wispy_fire_eval
    t0 = time.monotonic()

    def reset_robot_state():
        nonlocal goal_idx, last_action_pol, base_command, physics_step
        ctrl = robot.get_articulation_controller()
        ctrl.set_gains(kps=kps, kds=kds)
        ctrl.set_max_efforts(np.full(12, 35.0, dtype=np.float32))
        robot.set_world_pose(position=SPAWN_POS, orientation=SPAWN_QUAT)
        robot.set_linear_velocity(np.zeros(3, dtype=np.float32))
        robot.set_angular_velocity(np.zeros(3, dtype=np.float32))
        robot.set_joint_positions(default_pos_sim)
        robot.set_joint_velocities(np.zeros(12, dtype=np.float32))
        goal_idx = 0
        last_action_pol = np.zeros(12, dtype=np.float32)
        base_command = np.array([0.75, 0.0, 0.0], dtype=np.float32)
        physics_step = 0

    def on_physics_step(step_size: float):
        nonlocal first_step, physics_step, goal_idx, last_action_pol, base_command

        if not patrol_enabled:
            return
        if first_step:
            reset_robot_state()
            first_step = False

        if physics_step % decimation == 0:
            pos, quat = robot.get_world_pose()
            R_wb = quat_to_rot_matrix(quat)
            R_bw = R_wb.T

            lin_vel_b = (R_bw @ robot.get_linear_velocity()).astype(np.float32)
            ang_vel_b = (R_bw @ robot.get_angular_velocity()).astype(np.float32)
            proj_gravity = (R_bw @ np.array([0.0, 0.0, -1.0], dtype=np.float32)).astype(np.float32)
            yaw = math.atan2(float(R_wb[1, 0]), float(R_wb[0, 0]))

            if float(proj_gravity[2]) > -0.25 or float(pos[2]) < 0.05:
                reset_robot_state()
                return

            height_scan = raycast_height_scan(scene_query, pos, yaw)

            goal_xy = WAYPOINTS[goal_idx]
            if float(np.linalg.norm(goal_xy - pos[:2])) < 0.85:
                goal_idx = (goal_idx + 1) % len(WAYPOINTS)
                goal_xy = WAYPOINTS[goal_idx]

            base_command = compute_nav_command(
                scene_query, pos, yaw, goal_xy, height_scan, proj_gravity, float(base_command[0])
            )

            q_sim = robot.get_joint_positions().astype(np.float32)
            qd_sim = robot.get_joint_velocities().astype(np.float32)
            q_pol = q_sim[sim_to_pol]
            qd_pol = qd_sim[sim_to_pol]

            obs = np.concatenate(
                [
                    lin_vel_b,
                    ang_vel_b,
                    proj_gravity,
                    base_command,
                    q_pol - default_pos_pol,
                    qd_pol,
                    last_action_pol,
                    height_scan,
                ]
            ).astype(np.float32)

            with torch.no_grad():
                action_pol = policy(torch.from_numpy(obs).unsqueeze(0)).squeeze(0).numpy().astype(np.float32)
            action_pol = np.clip(action_pol, -10.0, 10.0)
            last_action_pol = action_pol

            target_pol = default_pos_pol + ACTION_SCALE * action_pol
            target_sim = target_pol[pol_to_sim]
            robot.apply_action(ArticulationAction(joint_positions=target_sim))

        physics_step += 1

    world.add_physics_callback("go2_hospital_rl", on_physics_step)
    world.play()

    render_frame = 0
    captured = False
    if args.wispy_fire_eval:
        for _ in range(150):
            fire_time = eval_timeline.get_current_time()
            for fire in eval_fires:
                fire.update(fire_time)
            world.step(render=True)
        patrol_enabled = True
        print("[WISPY EVAL] Flow warm-up complete; starting Go2 patrol", flush=True)

    while simulation_app.is_running():
        if args.wispy_fire_eval:
            fire_time = eval_timeline.get_current_time()
            for fire in eval_fires:
                fire.update(fire_time)
        world.step(render=True)
        render_frame += 1

        if world.is_stopped():
            reset_needed = True
        elif world.is_playing():
            if reset_needed:
                world.reset()
                first_step = True
                reset_needed = False

        if render_frame % 3 == 0:
            t = time.monotonic() - t0
            for attr, base, phase in fire_lights:
                flicker = 1.0 + 0.22 * math.sin(7.0 * t + phase) + 0.12 * math.sin(14.3 * t + phase * 1.9)
                attr.Set(base * flicker)
            for attr, base, phase in emergency_lights:
                pulse = 0.20 + 0.80 * (0.5 + 0.5 * math.sin(4.0 * t + phase))
                attr.Set(base * pulse)
            for xf, sx, sy in smoke_layers:
                dx = 1.6 * math.sin(0.18 * t * sx)
                dy = 1.4 * math.cos(0.16 * t * sy)
                xf.SetTranslate(Gf.Vec3d(dx, dy, 0.0))

        if render_frame % 100 == 0:
            p, _ = robot.get_world_pose()
            print(
                f"[Go2] frame={render_frame} pos=({p[0]:.2f}, {p[1]:.2f}, {p[2]:.2f}) "
                f"cmd=({base_command[0]:.2f}, {base_command[2]:.2f}) wp={goal_idx}",
                flush=True,
            )

        if args.wispy_fire_eval and render_frame % args.eval_stride == 0:
            rgba = np.asarray(eval_rgb.get_data())
            if rgba.ndim != 3 or rgba.shape[0] != 480 or rgba.shape[1] != 640 or rgba.shape[2] < 3:
                raise RuntimeError(f"Unexpected Go2 RGB frame shape: {rgba.shape}")
            bgr = rgba[:, :, :3][:, :, ::-1].copy()
            mask, temp, heat = eval_detect(eval_model, bgr)
            detected = bool(mask.any())
            if not detected and np.any(heat):
                raise RuntimeError("Synthetic thermal output was nonzero without a fire mask")

            position, orientation = robot.get_world_pose()
            rotation = quat_to_rot_matrix(orientation)
            yaw = math.atan2(float(rotation[1, 0]), float(rotation[0, 0]))
            expected, nearest_fire, distance = fire_visible_from_go2(position, yaw)
            if expected:
                difficulty = nearest_fire.split("_", maxsplit=1)[0]
                zone = eval_zone_counts[difficulty]
                zone["samples"] += 1
                zone["detected"] += int(detected)
                zone["missed"] += int(not detected)
            outcome = (
                "TP" if expected and detected else
                "FN" if expected else
                "FP" if detected else
                "TN"
            )
            eval_counts[outcome] += 1
            eval_writer.writerow(
                {
                    "frame": render_frame,
                    "sim_time": f"{eval_timeline.get_current_time():.3f}",
                    "robot_x": f"{float(position[0]):.3f}",
                    "robot_y": f"{float(position[1]):.3f}",
                    "yaw_deg": f"{math.degrees(yaw):.1f}",
                    "fire_in_view": int(expected),
                    "nearest_fire": nearest_fire,
                    "distance_m": f"{distance:.3f}",
                    "detected": int(detected),
                    "mask_pixels": int(mask.sum()),
                    "thermal_pixels": int(np.count_nonzero(heat)),
                }
            )
            save_fire_eval_frame(
                eval_cv2,
                eval_output,
                render_frame,
                eval_views(bgr, mask, temp, heat),
                expected,
                detected,
            )

        if SNAP_PATH and not captured and render_frame == 120:
            try:
                from omni.kit.viewport.utility import capture_viewport_to_file, get_active_viewport

                vp = get_active_viewport()
                if vp is not None:
                    capture_viewport_to_file(vp, SNAP_PATH)
                    print(f"[SNAPSHOT] Captured Go2 fire-hospital view to {SNAP_PATH}", flush=True)
            except Exception as exc:
                print(f"[SNAPSHOT] Failed: {exc}", flush=True)
            captured = True

        if args.wispy_fire_eval and render_frame >= args.eval_frames:
            break

    if args.wispy_fire_eval:
        eval_csv_file.close()
        tp, fp, tn, fn = (eval_counts[key] for key in ("TP", "FP", "TN", "FN"))

        def ratio(numerator, denominator):
            return numerator / denominator if denominator else None

        summary = {
            "model": str(model_path),
            "sampled_frames": sum(eval_counts.values()),
            "confusion_matrix": eval_counts,
            "precision": ratio(tp, tp + fp),
            "recall": ratio(tp, tp + fn),
            "false_positive_rate": ratio(fp, fp + tn),
            "thermal_gate_verified": True,
            "per_difficulty": eval_zone_counts,
            "ground_truth": "geometric horizontal FOV and 8m range; occlusion not checked",
        }
        (eval_output / "summary.json").write_text(json.dumps(summary, indent=2))
        with (eval_output / "confusion_matrix.csv").open("w", newline="") as matrix_file:
            writer = csv.writer(matrix_file)
            writer.writerow(["actual/predicted", "fire", "no_fire"])
            writer.writerow(["fire", tp, fn])
            writer.writerow(["no_fire", fp, tn])
        print(
            f"[WISPY EVAL] samples={summary['sampled_frames']} TP={tp} FP={fp} TN={tn} FN={fn} "
            f"precision={summary['precision']} recall={summary['recall']} "
            f"output={eval_output}",
            flush=True,
        )

    simulation_app.close()


if __name__ == "__main__":
    main()
