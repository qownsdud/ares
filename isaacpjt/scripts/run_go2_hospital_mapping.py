"""Run scout and support NVIDIA Unitree Go2 robots with an RL policy in the lite hospital scene.

Usage:
  ~/isaacsim/python.sh /home/rokey/test1/isaacpjt/scripts/run_go2_hospital_mapping.py [--policy run|moe_cts]

The scout publishes RGB+Depth, LiDAR, odometry, TF, and /clock and receives /cmd_vel.
The second Go2 has its own RGB camera, 360-degree LiDAR, odometry, and /robot2/cmd_vel.
Both robots use independent copies of the selected RL policy and independent command state.
The support robot's navigation node supplies the /robot2 TF frames and chooses victim staging goals.
"""

import argparse
import math
import secrets
import traceback
from pathlib import Path

parser = argparse.ArgumentParser()
parser.add_argument("--headless", action="store_true", help="Run without GUI")
parser.add_argument(
    "--policy",
    choices=("mixed_74k", "moe_cts", "run"),
    default="mixed_74k",
    help="RL policy: 'mixed_74k' (go2_mixed_moe_cts_v1.3.2resume_74k_0.687, default), 'moe_cts' (176k), or 'run' (flat 2.0 m/s)",
)
parser.add_argument(
    "--full-scene",
    action="store_true",
    help="Keep full hospital wings and Flow fire/smoke (default prunes for GPU performance)",
)
parser.add_argument(
    "--camera-hd",
    action="store_true",
    help="Use 640x480 camera resolution instead of 320x240",
)
parser.add_argument(
    "--no-rgb",
    action="store_true",
    help="Disable RGB topic publishing to save GPU bandwidth (keeps Depth + 360 LiDAR)",
)
parser.add_argument(
    "--no-lidar",
    action="store_true",
    help="Disable 360 deg 2D RTX LiDAR (/scan)",
)
parser.add_argument(
    "--no-people",
    action="store_true",
    help="Do not spawn hospital survivor person assets for YOLO detection",
)
parser.add_argument(
    "--headlight-intensity",
    type=float,
    default=15000.0,
    help="Go2 front-camera light intensity in lumens (set 0 to test without the headlight)",
)
parser.add_argument(
    "--fire-test",
    action="store_true",
    help="Add concentrated floor Flow fires along the Go2 camera path",
)
parser.add_argument(
    "--wispy-fire-test",
    action="store_true",
    help="Place animated WispyFire assets at random corridor sites in three lighting zones",
)
parser.add_argument(
    "--fire-seed",
    type=int,
    help="Reproducible random seed for --wispy-fire-test (otherwise generated per run)",
)
args, _ = parser.parse_known_args()
if args.headlight_intensity < 0:
    parser.error("--headlight-intensity must be non-negative")
if args.fire_test and not args.full_scene:
    parser.error("--fire-test requires --full-scene to keep Flow fire enabled")
if args.wispy_fire_test and not args.full_scene:
    parser.error("--wispy-fire-test requires --full-scene")
if args.fire_test and args.wispy_fire_test:
    parser.error("Choose either --fire-test or --wispy-fire-test")
if args.fire_seed is not None and not args.wispy_fire_test:
    parser.error("--fire-seed requires --wispy-fire-test")

from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": args.headless, "enable_motion_bvh": True})

import numpy as np
import omni.graph.core as og
import omni.kit.commands
import omni.replicator.core as rep
import omni.usd
import torch
import torch.nn as nn
import usdrt.Sdf
from isaacsim.core.api import World
from isaacsim.core.prims import SingleArticulation
from isaacsim.core.utils.extensions import enable_extension
from isaacsim.core.utils.rotations import quat_to_rot_matrix
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.core.utils.types import ArticulationAction
from isaacsim.core.utils.viewports import set_camera_view
from isaacsim.sensors.camera import Camera
from isaacsim.storage.native import get_assets_root_path
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics

ISAACPJT_DIR = Path(__file__).resolve().parent.parent
HOSPITAL_USD = str(ISAACPJT_DIR / "scenes" / "hospital_fire_disaster.usd")
RUN_POLICY_PATH = ISAACPJT_DIR / "policies" / "go2" / "flat" / "model_500.pt"
MOE_CTS_POLICY_PATH = ISAACPJT_DIR / "policies" / "go2" / "moe_cts_2026" / "go2_moe_cts_176k_0.6984.pt"
MIXED_74K_POLICY_PATH = ISAACPJT_DIR / "policies" / "go2" / "mixed_moe_cts_74k" / "exported" / "policy.pt"

MODEL_JOINT_NAMES = [
    "FL_hip_joint",
    "FL_thigh_joint",
    "FL_calf_joint",
    "FR_hip_joint",
    "FR_thigh_joint",
    "FR_calf_joint",
    "RL_hip_joint",
    "RL_thigh_joint",
    "RL_calf_joint",
    "RR_hip_joint",
    "RR_thigh_joint",
    "RR_calf_joint",
]

# Running policy (diasAiMaster/unitree-go2-velocity-flat, model_500.pt, 2026-02-06, up to 2.0 m/s)
RUN_DEFAULT_POS = np.array(
    [0.1, 0.9, -1.8, -0.1, 0.9, -1.8, 0.1, 0.9, -1.8, -0.1, 0.9, -1.8],
    dtype=np.float32,
)
RUN_KP = np.array([20, 20, 40, 20, 20, 40, 20, 20, 40, 20, 20, 40], dtype=np.float32)
RUN_KD = np.array([1, 1, 2, 1, 1, 2, 1, 1, 2, 1, 1, 2], dtype=np.float32)
RUN_ACTION_SCALE = 0.5

# RSS 2026 MoE-CTS policy (wertyuilife2/go2_rl_robotlab, 176k)
MOE_DEFAULT_POS = np.array(
    [0.1, 0.8, -1.5, -0.1, 0.8, -1.5, 0.1, 1.0, -1.5, -0.1, 1.0, -1.5],
    dtype=np.float32,
)
MOE_EFFORT_LIMITS = np.array(
    [23.7, 23.7, 45.43, 23.7, 23.7, 45.43, 23.7, 23.7, 45.43, 23.7, 23.7, 45.43],
    dtype=np.float32,
)

SPAWN_POS = np.array([3.4, 1.25, 0.42], dtype=np.float32)
SPAWN_YAW = math.radians(176.0)
SPAWN_QUAT = np.array(
    [math.cos(SPAWN_YAW * 0.5), 0.0, 0.0, math.sin(SPAWN_YAW * 0.5)],
    dtype=np.float32,
)
SUPPORT_SPAWN_POS = np.array([6.8, 1.25, 0.42], dtype=np.float32)
CHASE_DIST = 2.6
CHASE_HEIGHT = 1.4


class Go2RunActorPolicy(nn.Module):
    """RSL-RL Actor MLP + observation normalizer for unitree-go2-velocity-flat (model_500.pt, up to 2.0 m/s)."""

    def __init__(self, ckpt_path: Path):
        super().__init__()
        ckpt = torch.load(str(ckpt_path), map_location="cpu", weights_only=False)
        sd = ckpt["model_state_dict"]
        self.actor = nn.Sequential(
            nn.Linear(45, 512),
            nn.ELU(),
            nn.Linear(512, 256),
            nn.ELU(),
            nn.Linear(256, 128),
            nn.ELU(),
            nn.Linear(128, 12),
        )
        for i in (0, 2, 4, 6):
            self.actor[i].weight.data.copy_(sd[f"actor.{i}.weight"])
            self.actor[i].bias.data.copy_(sd[f"actor.{i}.bias"])
        self.register_buffer("obs_mean", sd["actor_obs_normalizer._mean"].squeeze(0).float())
        self.register_buffer("obs_std", sd["actor_obs_normalizer._std"].squeeze(0).float())
        self.eval()

    @torch.no_grad()
    def act(self, obs_np: np.ndarray) -> np.ndarray:
        x = torch.from_numpy(obs_np).float()
        x = (x - self.obs_mean) / (self.obs_std + 1e-8)
        return self.actor(x).numpy().astype(np.float32)


PERSON_ASSET_REL = "Isaac/People/Characters/F_Business_02/F_Business_02.usd"
# name, x, y, floor_z, yaw, pose, pitch, roll; lying poses rotate the whole character asset.
HOSPITAL_PEOPLE_SPAWNS = (
    ("Person_1", 0.0, 0.80, 0.0, 90.0, "standing", 0.0, 0.0),
    ("Person_2", 5.5, 3.20, 0.0, 180.0, "side-lying", 0.0, 90.0),
    ("Person_3", -4.0, -0.50, 0.0, 90.0, "prone", 90.0, 0.0),
)


def spawn_hospital_people(stage, assets_root: str) -> int:
    """Spawn static survivor assets in varied poses without per-person lights."""
    person_url = f"{assets_root.rstrip('/')}/{PERSON_ASSET_REL}"
    UsdGeom.Xform.Define(stage, "/World/HospitalPeople")
    spawned = 0
    for name, px, py, pz, rot_z, pose, rot_y, rot_x in HOSPITAL_PEOPLE_SPAWNS:
        mount_path = f"/World/HospitalPeople/{name}"
        mount = UsdGeom.Xform.Define(stage, mount_path)
        translate = mount.AddTranslateOp()
        translate.Set(Gf.Vec3d(px, py, 0.0))
        mount.AddRotateZOp().Set(float(rot_z))
        mount.AddRotateYOp().Set(float(rot_y))
        mount.AddRotateXOp().Set(float(rot_x))
        char_prim = stage.DefinePrim(f"{mount_path}/Character")
        if char_prim.GetReferences().AddReference(person_url):
            bounds = UsdGeom.BBoxCache(
                Usd.TimeCode.Default(), [UsdGeom.Tokens.default_]
            ).ComputeWorldBound(mount.GetPrim()).ComputeAlignedRange()
            if bounds.IsEmpty():
                print(
                    f"[WARN] Could not calculate floor clearance for {name} ({pose}); "
                    f"keeping its configured height {pz:.2f}m",
                    flush=True,
                )
            else:
                floor_z = float(bounds.GetMin()[2])
                translate.Set(Gf.Vec3d(px, py, pz - floor_z))
            spawned += 1
        else:
            print(f"[WARN] Could not reference person asset {person_url} for {name}", flush=True)
    return spawned


def add_floor_fire_test_zone(stage) -> tuple[str, int]:
    root = "/World/Disaster/FlowFire/Go2ThermalFireZone"
    if not stage.GetPrimAtPath("/World/Disaster/FlowFire").IsValid():
        raise RuntimeError("The full hospital scene has no FlowFire pipeline")
    UsdGeom.Xform.Define(stage, root)

    positions = [
        (x, y, 0.14)
        for x in (2.45, 1.90, 1.35, 0.80)
        for y in (0.90, 1.55)
    ]
    types = Sdf.ValueTypeNames
    for index, position in enumerate(positions):
        emitter = stage.DefinePrim(f"{root}/Emitter_{index:02d}", "FlowEmitterSphere")
        for name, value_type, value in [
            ("enabled", types.Bool, True),
            ("layer", types.Int, 0),
            ("position", types.Float3, Gf.Vec3f(*position)),
            ("radius", types.Float, 0.18),
            ("radiusIsWorldSpace", types.Bool, True),
            ("allocationScale", types.Float, 1.0),
            ("temperature", types.Float, 2.1),
            ("coupleRateTemperature", types.Float, 9.0),
            ("fuel", types.Float, 0.82),
            ("coupleRateFuel", types.Float, 2.2),
            ("smoke", types.Float, 0.95),
            ("coupleRateSmoke", types.Float, 3.2),
            ("velocity", types.Float3, Gf.Vec3f(0.0, 0.0, 0.85)),
            ("coupleRateVelocity", types.Float, 2.0),
            ("velocityIsWorldSpace", types.Bool, True),
        ]:
            emitter.CreateAttribute(name, value_type).Set(value)
    return root, len(positions)


def add_wispy_fire_corridor_test(stage, seed: int):
    from level3_fire import Level3Fire
    from wispy_fire_layout import corridor_fire_layout

    flow_fire = stage.GetPrimAtPath("/World/Disaster/FlowFire")
    if not flow_fire.IsValid():
        raise RuntimeError("The full hospital scene has no FlowFire pipeline")
    flow_fire.SetActive(False)

    root = "/World/WispyFireCorridorTest"
    UsdGeom.Xform.Define(stage, root)
    layout = corridor_fire_layout(seed)
    fires = []
    for name, difficulty, position in layout:
        fire_root = f"{root}/{name}"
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
            f"[WISPY] Placed {name} difficulty={difficulty} at "
            f"({position[0]:.2f}, {position[1]:.2f}, {position[2]:.2f})",
            flush=True,
        )
    print(
        f"[WISPY] Random layout seed={seed}; stage lights were not modified.",
        flush=True,
    )
    return fires


def prune_hospital_scene(
    stage,
    x_bounds: tuple[float, float] = (-18.0, 10.0),
    y_bounds: tuple[float, float] = (-6.0, 10.0),
    *,
    preserve_flow: bool = False,
) -> int:
    """Deactivate heavy Flow volumetric simulation and distant hospital wings."""
    deactivated = 0
    keep_hints = ("floor", "ground", "light", "dome", "sky", "material", "look")

    flow_prim = stage.GetPrimAtPath("/World/Disaster/FlowFire")
    if not preserve_flow and flow_prim and flow_prim.IsValid() and flow_prim.IsActive():
        flow_prim.SetActive(False)
        deactivated += 1

    bounds_cache = UsdGeom.BBoxCache(
        Usd.TimeCode.Default(),
        [UsdGeom.Tokens.default_, UsdGeom.Tokens.render],
        useExtentsHint=True,
    )
    for root_path in (
        "/World/Hospital",
        "/World/Disaster/AshCollapsePiles",
        "/World/Disaster/HospitalFireDebris",
        "/World/Disaster/EdgeProps",
    ):
        root = stage.GetPrimAtPath(root_path)
        if not root or not root.IsValid():
            continue
        for child in root.GetChildren():
            if not child.IsActive():
                continue
            name_lower = child.GetName().lower()
            if any(hint in name_lower for hint in keep_hints):
                continue
            bbox = bounds_cache.ComputeWorldBound(child).ComputeAlignedRange()
            if bbox.IsEmpty():
                continue
            bmin, bmax = bbox.GetMin(), bbox.GetMax()
            if (
                bmax[0] < x_bounds[0]
                or bmin[0] > x_bounds[1]
                or bmax[1] < y_bounds[0]
                or bmin[1] > y_bounds[1]
            ):
                child.SetActive(False)
                deactivated += 1
    return deactivated


def gravity_from_quat(quat_wxyz: np.ndarray) -> np.ndarray:
    qw, qx, qy, qz = (float(quat_wxyz[0]), float(quat_wxyz[1]), float(quat_wxyz[2]), float(quat_wxyz[3]))
    return np.array(
        [
            2.0 * (-qz * qx + qw * qy),
            -2.0 * (qz * qy + qw * qx),
            1.0 - 2.0 * (qw * qw + qz * qz),
        ],
        dtype=np.float32,
    )


def create_go2_ros2_graph(
    camera: Camera,
    lidar_render_product: str | None = None,
    lidar_prim_path: str | None = None,
    lidar_frame_id: str | None = None,
    publish_rgb: bool = True,
    rgb_render_product: str | None = None,
) -> None:
    render_product = camera.get_render_product_path()
    if not render_product:
        raise RuntimeError("Go2 front camera render product is unavailable")
    rgb_product = rgb_render_product or render_product

    # Depth ~12-15 Hz (skip 3), RGB ~7-8 Hz (skip 6) to keep Isaac Sim GPU FPS crisp
    depth_skip = 3
    rgb_skip = 6
    keys = og.Controller.Keys

    create_nodes = [
        ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
        ("ROS2Context", "isaacsim.ros2.bridge.ROS2Context"),
        ("CameraDepth", "isaacsim.ros2.bridge.ROS2CameraHelper"),
        ("CameraInfo", "isaacsim.ros2.bridge.ROS2CameraInfoHelper"),
        ("PublishTransformTree", "isaacsim.ros2.bridge.ROS2PublishTransformTree"),
        ("ComputeOdometry", "isaacsim.core.nodes.IsaacComputeOdometry"),
        ("PublishOdometry", "isaacsim.ros2.bridge.ROS2PublishOdometry"),
        ("SubscribeTwist", "isaacsim.ros2.bridge.ROS2SubscribeTwist"),
        ("PublishClock", "isaacsim.ros2.bridge.ROS2PublishClock"),
        ("ReadSimulationTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
    ]
    tf_prims = [
        usdrt.Sdf.Path("/World/Go2"),
        usdrt.Sdf.Path("/World/Go2/base"),
        usdrt.Sdf.Path("/World/Go2/base/FrontCamera"),
    ]
    if lidar_prim_path:
        tf_prims.append(usdrt.Sdf.Path(lidar_prim_path))

    set_values = [
        ("CameraDepth.inputs:renderProductPath", render_product),
        ("CameraDepth.inputs:topicName", "/go2/camera/depth/image_raw"),
        ("CameraDepth.inputs:type", "depth"),
        ("CameraDepth.inputs:frameId", "FrontCamera"),
        ("CameraDepth.inputs:frameSkipCount", depth_skip),
        ("CameraInfo.inputs:renderProductPath", render_product),
        ("CameraInfo.inputs:topicName", "/go2/camera/camera_info"),
        ("CameraInfo.inputs:frameId", "FrontCamera"),
        ("CameraInfo.inputs:frameSkipCount", depth_skip),
        ("PublishTransformTree.inputs:targetPrims", tf_prims),
        ("PublishTransformTree.inputs:topicName", "/tf"),
        ("ComputeOdometry.inputs:chassisPrim", [usdrt.Sdf.Path("/World/Go2/base")]),
        ("PublishOdometry.inputs:topicName", "/odom"),
        ("PublishOdometry.inputs:odomFrameId", "world"),
        ("PublishOdometry.inputs:chassisFrameId", "base"),
        ("SubscribeTwist.inputs:topicName", "/cmd_vel"),
        ("PublishClock.inputs:topicName", "/clock"),
    ]
    connects = [
        ("OnPlaybackTick.outputs:tick", "CameraDepth.inputs:execIn"),
        ("OnPlaybackTick.outputs:tick", "CameraInfo.inputs:execIn"),
        ("OnPlaybackTick.outputs:tick", "PublishTransformTree.inputs:execIn"),
        ("OnPlaybackTick.outputs:tick", "ComputeOdometry.inputs:execIn"),
        ("ComputeOdometry.outputs:execOut", "PublishOdometry.inputs:execIn"),
        ("OnPlaybackTick.outputs:tick", "SubscribeTwist.inputs:execIn"),
        ("OnPlaybackTick.outputs:tick", "PublishClock.inputs:execIn"),
        ("ROS2Context.outputs:context", "CameraDepth.inputs:context"),
        ("ROS2Context.outputs:context", "CameraInfo.inputs:context"),
        ("ROS2Context.outputs:context", "PublishTransformTree.inputs:context"),
        ("ROS2Context.outputs:context", "PublishOdometry.inputs:context"),
        ("ROS2Context.outputs:context", "SubscribeTwist.inputs:context"),
        ("ROS2Context.outputs:context", "PublishClock.inputs:context"),
        ("ComputeOdometry.outputs:position", "PublishOdometry.inputs:position"),
        ("ComputeOdometry.outputs:orientation", "PublishOdometry.inputs:orientation"),
        ("ComputeOdometry.outputs:linearVelocity", "PublishOdometry.inputs:linearVelocity"),
        ("ComputeOdometry.outputs:angularVelocity", "PublishOdometry.inputs:angularVelocity"),
        ("ReadSimulationTime.outputs:simulationTime", "PublishTransformTree.inputs:timeStamp"),
        ("ReadSimulationTime.outputs:simulationTime", "PublishOdometry.inputs:timeStamp"),
        ("ReadSimulationTime.outputs:simulationTime", "PublishClock.inputs:timeStamp"),
    ]

    if publish_rgb:
        create_nodes.append(("CameraImage", "isaacsim.ros2.bridge.ROS2CameraHelper"))
        set_values.extend(
            [
                ("CameraImage.inputs:renderProductPath", rgb_product),
                ("CameraImage.inputs:topicName", "/go2/camera/image_raw"),
                ("CameraImage.inputs:type", "rgb"),
                ("CameraImage.inputs:frameId", "FrontCamera"),
                ("CameraImage.inputs:frameSkipCount", rgb_skip),
            ]
        )
        connects.extend(
            [
                ("OnPlaybackTick.outputs:tick", "CameraImage.inputs:execIn"),
                ("ROS2Context.outputs:context", "CameraImage.inputs:context"),
            ]
        )

    if lidar_render_product and lidar_frame_id:
        create_nodes.append(("LidarScan", "isaacsim.ros2.bridge.ROS2RtxLidarHelper"))
        set_values.extend(
            [
                ("LidarScan.inputs:renderProductPath", lidar_render_product),
                ("LidarScan.inputs:topicName", "/scan"),
                ("LidarScan.inputs:type", "laser_scan"),
                ("LidarScan.inputs:frameId", lidar_frame_id),
                ("LidarScan.inputs:resetSimulationTimeOnStop", True),
                ("LidarScan.inputs:useSystemTime", False),
            ]
        )
        connects.extend(
            [
                ("OnPlaybackTick.outputs:tick", "LidarScan.inputs:execIn"),
                ("ROS2Context.outputs:context", "LidarScan.inputs:context"),
            ]
        )

    og.Controller.edit(
        {"graph_path": "/ROS2_Go2", "evaluator_name": "execution"},
        {
            keys.CREATE_NODES: create_nodes,
            keys.SET_VALUES: set_values,
            keys.CONNECT: connects,
        },
    )


def create_support_go2_ros2_graph(
    camera: Camera,
    lidar_render_product: str | None,
    publish_rgb: bool = True,
) -> None:
    render_product = camera.get_render_product_path() if publish_rgb else None
    if publish_rgb and not render_product:
        raise RuntimeError("Go2 support camera render product is unavailable")

    keys = og.Controller.Keys
    create_nodes = [
        ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
        ("ROS2Context", "isaacsim.ros2.bridge.ROS2Context"),
        ("ComputeOdometry", "isaacsim.core.nodes.IsaacComputeOdometry"),
        ("PublishOdometry", "isaacsim.ros2.bridge.ROS2PublishOdometry"),
        ("SubscribeTwist", "isaacsim.ros2.bridge.ROS2SubscribeTwist"),
        ("ReadSimulationTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
    ]
    set_values = [
        (
            "ComputeOdometry.inputs:chassisPrim",
            [usdrt.Sdf.Path("/World/Go2Support/base")],
        ),
        ("PublishOdometry.inputs:topicName", "/robot2/odom"),
        ("PublishOdometry.inputs:odomFrameId", "world"),
        ("PublishOdometry.inputs:chassisFrameId", "robot2/base"),
        ("SubscribeTwist.inputs:topicName", "/robot2/cmd_vel"),
    ]
    connects = [
        ("OnPlaybackTick.outputs:tick", "ComputeOdometry.inputs:execIn"),
        ("ComputeOdometry.outputs:execOut", "PublishOdometry.inputs:execIn"),
        ("OnPlaybackTick.outputs:tick", "SubscribeTwist.inputs:execIn"),
        ("ROS2Context.outputs:context", "PublishOdometry.inputs:context"),
        ("ROS2Context.outputs:context", "SubscribeTwist.inputs:context"),
        ("ComputeOdometry.outputs:position", "PublishOdometry.inputs:position"),
        ("ComputeOdometry.outputs:orientation", "PublishOdometry.inputs:orientation"),
        ("ComputeOdometry.outputs:linearVelocity", "PublishOdometry.inputs:linearVelocity"),
        ("ComputeOdometry.outputs:angularVelocity", "PublishOdometry.inputs:angularVelocity"),
        ("ReadSimulationTime.outputs:simulationTime", "PublishOdometry.inputs:timeStamp"),
    ]

    if publish_rgb and render_product:
        create_nodes.extend(
            [
                ("CameraImage", "isaacsim.ros2.bridge.ROS2CameraHelper"),
                ("CameraInfo", "isaacsim.ros2.bridge.ROS2CameraInfoHelper"),
            ]
        )
        set_values.extend(
            [
                ("CameraImage.inputs:renderProductPath", render_product),
                ("CameraImage.inputs:topicName", "/robot2/camera/image_raw"),
                ("CameraImage.inputs:type", "rgb"),
                ("CameraImage.inputs:frameId", "robot2/FrontCamera"),
                ("CameraImage.inputs:frameSkipCount", 6),
                ("CameraInfo.inputs:renderProductPath", render_product),
                ("CameraInfo.inputs:topicName", "/robot2/camera/camera_info"),
                ("CameraInfo.inputs:frameId", "robot2/FrontCamera"),
                ("CameraInfo.inputs:frameSkipCount", 6),
            ]
        )
        connects.extend(
            [
                ("OnPlaybackTick.outputs:tick", "CameraImage.inputs:execIn"),
                ("OnPlaybackTick.outputs:tick", "CameraInfo.inputs:execIn"),
                ("ROS2Context.outputs:context", "CameraImage.inputs:context"),
                ("ROS2Context.outputs:context", "CameraInfo.inputs:context"),
            ]
        )

    if lidar_render_product:
        create_nodes.append(("LidarScan", "isaacsim.ros2.bridge.ROS2RtxLidarHelper"))
        set_values.extend(
            [
                ("LidarScan.inputs:renderProductPath", lidar_render_product),
                ("LidarScan.inputs:topicName", "/robot2/scan"),
                ("LidarScan.inputs:type", "laser_scan"),
                ("LidarScan.inputs:frameId", "robot2/Lidar360"),
                ("LidarScan.inputs:resetSimulationTimeOnStop", True),
                ("LidarScan.inputs:useSystemTime", False),
            ]
        )
        connects.extend(
            [
                ("OnPlaybackTick.outputs:tick", "LidarScan.inputs:execIn"),
                ("ROS2Context.outputs:context", "LidarScan.inputs:context"),
            ]
        )

    og.Controller.edit(
        {"graph_path": "/ROS2_Go2Support", "evaluator_name": "execution"},
        {
            keys.CREATE_NODES: create_nodes,
            keys.SET_VALUES: set_values,
            keys.CONNECT: connects,
        },
    )


def set_chase_camera(
    pos: np.ndarray,
    yaw: float,
    *,
    viewport_api=None,
    distance: float = CHASE_DIST,
    side_offset: float = 0.0,
) -> None:
    fx, fy = math.cos(yaw), math.sin(yaw)
    side_x, side_y = -fy, fx
    eye = np.array(
        [
            pos[0] - distance * fx + side_offset * side_x,
            pos[1] - distance * fy + side_offset * side_y,
            pos[2] + CHASE_HEIGHT,
        ]
    )
    target = np.array([pos[0] + 0.8 * fx, pos[1] + 0.8 * fy, pos[2] + 0.25])
    set_camera_view(eye=eye, target=target, viewport_api=viewport_api)


def main() -> None:
    use_run_policy = args.policy == "run"
    use_mixed_74k = args.policy == "mixed_74k"
    if use_run_policy:
        policy_file = RUN_POLICY_PATH
    elif use_mixed_74k:
        policy_file = MIXED_74K_POLICY_PATH
    else:
        policy_file = MOE_CTS_POLICY_PATH
    if not policy_file.is_file():
        raise FileNotFoundError(f"Go2 RL policy not found: {policy_file}")

    # Exact PD gains & command obs scaling per policy config.yaml
    moe_pd_kp = 25.0 if use_mixed_74k else 20.0
    moe_pd_kd = 0.5
    moe_cmd_obs_scale = (
        np.array([0.5, 1.0, 1.0], dtype=np.float32)
        if use_mixed_74k
        else np.array([1.0, 1.0, 1.0], dtype=np.float32)
    )

    enable_extension("omni.flowusd")
    enable_extension("isaacsim.ros2.bridge")
    enable_extension("isaacsim.sensors.rtx")
    simulation_app.update()
    if args.full_scene:
        import carb.settings

        flow_settings = carb.settings.get_settings()
        for key in (
            "/rtx/flow/enabled",
            "/rtx/flow/pathTracingEnabled",
            "/rtx/flow/rayTracedReflectionsEnabled",
            "/rtx/flow/rayTracedTranslucencyEnabled",
            "/rtx/flow/rayTracedShadowsEnabled",
        ):
            flow_settings.set(key, True)
        flow_settings.set("/rtx/flow/maxBlocks", 8192)

    assets_root = get_assets_root_path()
    if not assets_root:
        raise RuntimeError("Could not resolve Isaac Sim assets root path")

    ctx = omni.usd.get_context()
    ctx.open_stage(HOSPITAL_USD)
    for _ in range(5):
        simulation_app.update()
    stage = ctx.get_stage()
    if stage is None:
        raise RuntimeError(f"Could not open hospital scene: {HOSPITAL_USD}")

    if not args.full_scene:
        pruned = prune_hospital_scene(stage)
        print(
            f"[LITE-SCENE] Deactivated {pruned} heavy/distant prims "
            "(FlowFire + East/West/North wings removed; Lobby + Main Hall retained; all active obstacle colliders ON).",
            flush=True,
        )

    if args.fire_test:
        zone_path, emitter_count = add_floor_fire_test_zone(stage)
        print(
            f"[FIRE] Floor test zone: {zone_path}, "
            f"real Flow emitters={emitter_count}, "
            "area=x[0.80,2.45] y[0.90,1.55] z=0.14m",
            flush=True,
        )

    wispy_fires = []
    if args.wispy_fire_test:
        fire_seed = args.fire_seed if args.fire_seed is not None else secrets.randbits(32)
        wispy_fires = add_wispy_fire_corridor_test(stage, fire_seed)

    if not args.no_people:
        n_people = spawn_hospital_people(stage, assets_root)
        coords_str = ", ".join(
            f"{name}=({x:.1f},{y:.1f}; {pose})"
            for name, x, y, _, _, pose, _, _ in HOSPITAL_PEOPLE_SPAWNS
        )
        print(
            f"[PEOPLE] Spawned {n_people} hospital survivor asset(s) for YOLO detection: {coords_str}",
            flush=True,
        )

    # physics_dt = 0.005s (200 Hz), decimation = 4 -> 50 Hz RL control
    world = World(stage_units_in_meters=1.0, physics_dt=1.0 / 200.0, rendering_dt=1.0 / 50.0)

    # Use NVIDIA official factory Unitree Go2 USD (clean physics & inertias)
    go2_usd = assets_root + "/Isaac/Robots/Unitree/Go2/go2.usd"
    add_reference_to_stage(go2_usd, "/World/Go2")
    add_reference_to_stage(go2_usd, "/World/Go2Support")
    if not use_run_policy:
        for prim in stage.Traverse():
            prim_path = str(prim.GetPath())
            if (
                prim_path.startswith("/World/Go2/")
                or prim_path.startswith("/World/Go2Support/")
            ) and prim.IsA(UsdPhysics.RevoluteJoint):
                drv = UsdPhysics.DriveAPI.Get(prim, "angular")
                if drv:
                    drv.CreateTypeAttr("force")
                    drv.CreateStiffnessAttr(0.0)
                    drv.CreateDampingAttr(0.0)

    robot = world.scene.add(
        SingleArticulation(
            prim_path="/World/Go2",
            name="go2",
            position=SPAWN_POS,
            orientation=SPAWN_QUAT,
        )
    )
    support_robot = world.scene.add(
        SingleArticulation(
            prim_path="/World/Go2Support",
            name="go2_support",
            position=SUPPORT_SPAWN_POS,
            orientation=SPAWN_QUAT,
        )
    )

    cam_res = (640, 480) if args.camera_hd else (320, 240)
    # 18 deg downward pitch (+Y rotation in base frame) + wide-angle RealSense-like FOV (~87x71 deg)
    # so Go2 sees BOTH tall walls/landmarks AND low floor debris starting at ~0.28 m ahead!
    cam_pitch = math.radians(18.0)
    cam_quat = np.array([math.cos(cam_pitch * 0.5), 0.0, math.sin(cam_pitch * 0.5), 0.0], dtype=np.float32)
    camera = world.scene.add(
        Camera(
            prim_path="/World/Go2/base/FrontCamera",
            name="go2_front_camera",
            frequency=15,
            resolution=cam_res,
            translation=np.array([0.32, 0.0, 0.06]),
            orientation=cam_quat,
            annotator_device="cpu",
        )
    )
    camera.set_clipping_range(near_distance=0.05, far_distance=50.0)
    # Wide-angle optics (focalLength=11.0mm on 20.955x15.716mm 4:3 aperture -> HFOV ~87 deg, VFOV ~71 deg)
    camera.prim.GetAttribute("focalLength").Set(11.0)
    camera.prim.GetAttribute("horizontalAperture").Set(20.955)
    camera.prim.GetAttribute("verticalAperture").Set(15.716)

    headlight = UsdLux.SphereLight.Define(stage, "/World/Go2/base/FrontCamera/Headlight")
    headlight.CreateRadiusAttr(0.08)
    headlight.CreateIntensityAttr(args.headlight_intensity)

    support_camera = world.scene.add(
        Camera(
            prim_path="/World/Go2Support/base/FrontCamera",
            name="go2_support_front_camera",
            frequency=15,
            resolution=cam_res,
            translation=np.array([0.32, 0.0, 0.06]),
            orientation=cam_quat,
            annotator_device="cpu",
        )
    )
    support_camera.set_clipping_range(near_distance=0.05, far_distance=50.0)
    support_camera.prim.GetAttribute("focalLength").Set(11.0)
    support_camera.prim.GetAttribute("horizontalAperture").Set(20.955)
    support_camera.prim.GetAttribute("verticalAperture").Set(15.716)
    support_headlight = UsdLux.SphereLight.Define(
        stage, "/World/Go2Support/base/FrontCamera/Headlight"
    )
    support_headlight.CreateRadiusAttr(0.08)
    support_headlight.CreateIntensityAttr(args.headlight_intensity)

    # Mount lightweight 360 deg 2D RTX LiDAR (Slamtec RPLIDAR S2E) on Go2's back for full 360 wall/corridor view
    lidar_rp_path = None
    lidar_prim_path = None
    lidar_frame_id = None
    support_lidar_rp_path = None
    if not args.no_lidar:
        _, lidar_prim = omni.kit.commands.execute(
            "IsaacSensorCreateRtxLidar",
            path="/Lidar360",
            parent="/World/Go2/base",
            config="Slamtec_RPLIDAR_S2E",
            translation=Gf.Vec3d(0.0, 0.0, 0.14),
        )
        lidar_prim_path = str(lidar_prim.GetPath())
        lidar_frame_id = lidar_prim.GetName()
        lidar_rp = rep.create.render_product(
            lidar_prim_path,
            resolution=(128, 128),
            render_vars=["GenericModelOutput", "RtxSensorMetadata"],
        )
        lidar_rp_path = lidar_rp.path
        _, support_lidar_prim = omni.kit.commands.execute(
            "IsaacSensorCreateRtxLidar",
            path="/Lidar360Support",
            parent="/World/Go2Support/base",
            config="Slamtec_RPLIDAR_S2E",
            translation=Gf.Vec3d(0.0, 0.0, 0.14),
        )
        support_lidar_rp = rep.create.render_product(
            str(support_lidar_prim.GetPath()),
            resolution=(128, 128),
            render_vars=["GenericModelOutput", "RtxSensorMetadata"],
        )
        support_lidar_rp_path = support_lidar_rp.path
        print(
            f"[LIDAR-360] Mounted scout LiDAR at {lidar_prim_path} -> /scan and support LiDAR "
            f"at {support_lidar_prim.GetPath()} -> /robot2/scan",
            flush=True,
        )

    world.reset()
    rgb_render_product = None
    overview_viewport = None
    sensor_viewport_window = None
    if args.wispy_fire_test:
        from omni.kit.viewport.utility import create_viewport_window, get_active_viewport

        overview_viewport = get_active_viewport()
        if overview_viewport is None:
            raise RuntimeError("No active viewport is available for the hospital overview")
        overview_pos, overview_quat = robot.get_world_pose()
        overview_rotation = quat_to_rot_matrix(overview_quat)
        overview_yaw = math.atan2(
            float(overview_rotation[1, 0]), float(overview_rotation[0, 0])
        )
        set_chase_camera(
            overview_pos,
            overview_yaw,
            viewport_api=overview_viewport,
            distance=5.5,
            side_offset=1.0,
        )
        sensor_viewport_window = create_viewport_window(
            "Go2 RGB Camera", width=cam_res[0], height=cam_res[1]
        )
        if sensor_viewport_window is None:
            raise RuntimeError("Could not open a separate Go2 RGB camera viewport")
        camera_viewport = sensor_viewport_window.viewport_api
        if camera_viewport is None:
            raise RuntimeError("Could not create the Go2 RGB camera viewport")
        camera_viewport.camera_path = camera.prim.GetPath()
        camera_viewport.resolution = cam_res
        for _ in range(12):
            simulation_app.update()
        rgb_render_product = camera_viewport.get_render_product_path()
        if not rgb_render_product:
            raise RuntimeError("Go2 Flow RGB viewport render product is unavailable")
        print(
            "[VIEW] Hospital overview and separate Go2 RGB camera view are open.",
            flush=True,
        )
    elif args.fire_test:
        from omni.kit.viewport.utility import get_active_viewport

        viewport = get_active_viewport()
        if viewport is None:
            raise RuntimeError("No active viewport is available for fire rendering")
        viewport.camera_path = camera.prim.GetPath()
        viewport.resolution = cam_res
        for _ in range(12):
            simulation_app.update()
        rgb_render_product = viewport.get_render_product_path()
        if not rgb_render_product:
            raise RuntimeError("Go2 Flow RGB viewport render product is unavailable")
    create_go2_ros2_graph(
        camera,
        lidar_render_product=lidar_rp_path,
        lidar_prim_path=lidar_prim_path,
        lidar_frame_id=lidar_frame_id,
        publish_rgb=not args.no_rgb,
        rgb_render_product=rgb_render_product,
    )
    create_support_go2_ros2_graph(
        support_camera,
        lidar_render_product=support_lidar_rp_path,
        publish_rgb=not args.no_rgb,
    )

    def create_control_state(actor: SingleArticulation, spawn_pos: np.ndarray) -> dict:
        dof_names = list(actor.dof_names)
        sim_to_model = np.array([dof_names.index(n) for n in MODEL_JOINT_NAMES], dtype=np.int64)
        model_to_sim = np.array([MODEL_JOINT_NAMES.index(n) for n in dof_names], dtype=np.int64)
        default_model = RUN_DEFAULT_POS if use_run_policy else MOE_DEFAULT_POS
        default_sim = default_model[model_to_sim]
        return {
            "robot": actor,
            "spawn_pos": spawn_pos,
            "sim_to_model": sim_to_model,
            "model_to_sim": model_to_sim,
            "default_sim": default_sim,
            "kp_sim": RUN_KP[model_to_sim],
            "kd_sim": RUN_KD[model_to_sim],
            "effort_limits_sim": MOE_EFFORT_LIMITS[model_to_sim],
            "last_action": np.zeros(12, dtype=np.float32),
            "target_pos_sim": default_sim.copy(),
            "cmd_vel": np.zeros(3, dtype=np.float32),
            "physics_step": 0,
            "first_step": True,
        }

    robot_states = [
        create_control_state(robot, SPAWN_POS),
        create_control_state(support_robot, SUPPORT_SPAWN_POS),
    ]

    run_policy = Go2RunActorPolicy(RUN_POLICY_PATH) if use_run_policy else None
    moe_policy = torch.jit.load(str(policy_file), map_location="cpu").eval() if not use_run_policy else None

    decimation = 4

    def reset_robot(state: dict) -> None:
        actor = state["robot"]
        ctrl = actor.get_articulation_controller()
        if use_run_policy:
            ctrl.set_gains(kps=state["kp_sim"], kds=state["kd_sim"])
        else:
            ctrl.set_gains(kps=np.zeros(12, dtype=np.float32), kds=np.zeros(12, dtype=np.float32))
            ctrl.set_max_efforts(state["effort_limits_sim"])
        actor.set_world_pose(position=state["spawn_pos"], orientation=SPAWN_QUAT)
        actor.set_linear_velocity(np.zeros(3, dtype=np.float32))
        actor.set_angular_velocity(np.zeros(3, dtype=np.float32))
        actor.set_joint_positions(state["default_sim"])
        actor.set_joint_velocities(np.zeros(12, dtype=np.float32))
        state["last_action"] = np.zeros(12, dtype=np.float32)
        state["target_pos_sim"] = state["default_sim"].copy()
        state["physics_step"] = 0

    def step_robot(state: dict) -> None:
        actor = state["robot"]
        if state["first_step"]:
            reset_robot(state)
            state["first_step"] = False

        q_sim = actor.get_joint_positions().astype(np.float32)
        qd_sim = actor.get_joint_velocities().astype(np.float32)

        if state["physics_step"] % decimation == 0:
            pos, quat = actor.get_world_pose()
            R_wb = quat_to_rot_matrix(quat)
            R_bw = R_wb.T
            proj_gravity = gravity_from_quat(quat)

            if float(proj_gravity[2]) > -0.25 or float(pos[2]) < 0.08:
                reset_robot(state)
                return

            # Hold clean tall stance while waiting for commands (no awkward shuffling at spawn)
            cmd_vel = state["cmd_vel"]
            if (
                abs(float(cmd_vel[0])) < 0.04
                and abs(float(cmd_vel[1])) < 0.04
                and abs(float(cmd_vel[2])) < 0.04
            ):
                state["last_action"] = np.zeros(12, dtype=np.float32)
                state["target_pos_sim"] = state["default_sim"].copy()
                if use_run_policy:
                    actor.apply_action(ArticulationAction(joint_positions=state["target_pos_sim"]))
                else:
                    tau_sim = moe_pd_kp * (state["target_pos_sim"] - q_sim) - moe_pd_kd * qd_sim
                    actor.apply_action(
                        ArticulationAction(
                            joint_efforts=np.clip(
                                tau_sim,
                                -state["effort_limits_sim"],
                                state["effort_limits_sim"],
                            )
                        )
                    )
                state["physics_step"] += 1
                return

            ang_vel_b = (R_bw @ actor.get_angular_velocity()).astype(np.float32)
            q_model = q_sim[state["sim_to_model"]]
            qd_model = qd_sim[state["sim_to_model"]]

            if use_run_policy:
                obs = np.concatenate(
                    [
                        ang_vel_b,
                        proj_gravity,
                        cmd_vel,
                        q_model - RUN_DEFAULT_POS,
                        qd_model,
                        state["last_action"],
                    ]
                ).astype(np.float32)
                state["last_action"] = run_policy.act(obs)
                state["target_pos_sim"] = (
                    RUN_DEFAULT_POS + state["last_action"] * RUN_ACTION_SCALE
                )[state["model_to_sim"]]
            else:
                obs = np.concatenate(
                    [
                        ang_vel_b * 0.25,
                        proj_gravity,
                        cmd_vel * moe_cmd_obs_scale,
                        q_model - MOE_DEFAULT_POS,
                        qd_model * 0.05,
                        state["last_action"],
                    ]
                ).astype(np.float32)
                with torch.no_grad():
                    state["last_action"] = (
                        moe_policy(torch.from_numpy(obs).unsqueeze(0))
                        .squeeze(0)
                        .numpy()
                        .astype(np.float32)
                    )
                state["last_action"] = np.clip(state["last_action"], -10.0, 10.0)
                state["target_pos_sim"] = (
                    MOE_DEFAULT_POS + state["last_action"] * 0.25
                )[state["model_to_sim"]]

        if use_run_policy:
            actor.apply_action(ArticulationAction(joint_positions=state["target_pos_sim"]))
        else:
            tau_sim = moe_pd_kp * (state["target_pos_sim"] - q_sim) - moe_pd_kd * qd_sim
            tau_sim = np.clip(tau_sim, -state["effort_limits_sim"], state["effort_limits_sim"])
            actor.apply_action(ArticulationAction(joint_efforts=tau_sim))
        state["physics_step"] += 1

    def on_physics_step(step_size: float) -> None:
        for state in robot_states:
            step_robot(state)

    world.add_physics_callback("go2_rl_mapping", on_physics_step)
    world.play()

    if use_run_policy:
        mode_label = "RUN 2.0m/s (model_500.pt)"
    elif use_mixed_74k:
        mode_label = "Mixed MoE-CTS v1.3.2resume 74k (kp=25, cmd_scale=[0.5,1,1])"
    else:
        mode_label = "RSS 2026 MoE-CTS (176k)"
    print(
        f"[Go2] Official Go2 USD + {mode_label} ready! "
        "Listening on /cmd_vel and publishing /scan (360 LiDAR), /go2/camera/*, "
        "/odom, /tf, /clock. Support Go2 is active on /robot2/*.",
        flush=True,
    )

    if wispy_fires:
        print("[WISPY] Warming up animated Flow fire...", flush=True)
        for _ in range(150):
            for fire in wispy_fires:
                fire.update(world.current_time)
            world.step(render=True)

    command_attributes = [
        (
            og.Controller.attribute("/ROS2_Go2/SubscribeTwist.outputs:linearVelocity"),
            og.Controller.attribute("/ROS2_Go2/SubscribeTwist.outputs:angularVelocity"),
        ),
        (
            og.Controller.attribute("/ROS2_Go2Support/SubscribeTwist.outputs:linearVelocity"),
            og.Controller.attribute("/ROS2_Go2Support/SubscribeTwist.outputs:angularVelocity"),
        ),
    ]
    last_log_time = world.current_time
    while simulation_app.is_running():
        if world.is_playing():
            for fire in wispy_fires:
                fire.update(world.current_time)
        world.step(render=True)
        if not world.is_playing():
            continue

        pos, quat = robot.get_world_pose()
        R_wb = quat_to_rot_matrix(quat)
        yaw = math.atan2(float(R_wb[1, 0]), float(R_wb[0, 0]))
        for state, (lin_attr, ang_attr) in zip(robot_states, command_attributes):
            lin_vec = og.Controller.get(lin_attr)
            ang_vec = og.Controller.get(ang_attr)
            raw_vx = float(lin_vec[0]) if lin_vec is not None and math.isfinite(float(lin_vec[0])) else 0.0
            raw_vy = float(lin_vec[1]) if lin_vec is not None and math.isfinite(float(lin_vec[1])) else 0.0
            raw_wz = float(ang_vec[2]) if ang_vec is not None and math.isfinite(float(ang_vec[2])) else 0.0
            target_vx = float(np.clip(raw_vx, -0.80, 2.00))
            target_vy = float(np.clip(raw_vy, -0.60, 0.60))
            target_wz = float(np.clip(raw_wz, -1.20, 1.20))
            # Smooth ROS commands independently so the scout and support gait remain isolated.
            cmd_vel = state["cmd_vel"]
            cmd_vel[0] = 0.65 * cmd_vel[0] + 0.35 * target_vx
            cmd_vel[1] = 0.65 * cmd_vel[1] + 0.35 * target_vy
            cmd_vel[2] = 0.65 * cmd_vel[2] + 0.35 * target_wz

        if not args.headless and args.wispy_fire_test:
            set_chase_camera(
                pos,
                yaw,
                viewport_api=overview_viewport,
                distance=5.5,
                side_offset=1.0,
            )
        elif not args.headless and not args.fire_test:
            set_chase_camera(pos, yaw)

        if world.current_time - last_log_time >= 2.0:
            vel_w = robot.get_linear_velocity()
            speed = math.hypot(float(vel_w[0]), float(vel_w[1]))
            support_pos, _ = support_robot.get_world_pose()
            support_vel = support_robot.get_linear_velocity()
            support_speed = math.hypot(float(support_vel[0]), float(support_vel[1]))
            print(
                f"[Go2] pos=({pos[0]:.2f}, {pos[1]:.2f}, {pos[2]:.2f}) "
                f"speed={speed:.2f}m/s yaw={math.degrees(yaw):.1f}deg "
                f"cmd=(vx={robot_states[0]['cmd_vel'][0]:.2f}, vy={robot_states[0]['cmd_vel'][1]:.2f}, "
                f"wz={robot_states[0]['cmd_vel'][2]:.2f}) | "
                f"[Support] pos=({support_pos[0]:.2f}, {support_pos[1]:.2f}, {support_pos[2]:.2f}) "
                f"speed={support_speed:.2f}m/s "
                f"cmd_vx={robot_states[1]['cmd_vel'][0]:.2f}",
                flush=True,
            )
            last_log_time = world.current_time

    world.stop()


if __name__ == "__main__":
    try:
        main()
    except Exception:
        traceback.print_exc()
        raise
    finally:
        simulation_app.close()
