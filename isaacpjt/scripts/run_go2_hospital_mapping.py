"""Run NVIDIA official Unitree Go2 USD with high-speed Running RL policy (model_500.pt, up to 2.0 m/s)
or RSS 2026 MoE-CTS RL policy (go2_moe_cts_176k_0.6984.pt) inside the lite Hospital Disaster scene,
publishing ROS 2 RGB+Depth camera, Odometry, TF, and /clock for RTAB-Map 2D mapping.

Usage:
  ~/isaacsim/python.sh /home/rokey/test1/isaacpjt/scripts/run_go2_hospital_mapping.py [--policy run|moe_cts]

ROS 2 topics:
  /go2/camera/image_raw        (rgb8, 30 Hz)
  /go2/camera/depth/image_raw  (32FC1, near clip 0.05m, 30 Hz)
  /go2/camera/camera_info
  /odom                        (world -> base)
  /tf                          (world -> Go2 -> base -> FrontCamera)
  /clock
  /cmd_vel                     (subscribed Twist -> RL policy [vx, vy, wz])
"""

import argparse
import math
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
args, _ = parser.parse_known_args()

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
from pxr import Gf, Usd, UsdGeom, UsdLux, UsdPhysics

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
# Verified open hospital floor locations (x, y, z, rot_z_deg) for YOLO survivor detection tests
HOSPITAL_PEOPLE_SPAWNS = (
    ("Person_1", 0.0, 0.80, 0.0, 90.0),    # Main lobby ~3.4m ahead of Go2 spawn -> quick verification!
    ("Person_2", 5.5, 3.20, 0.0, 180.0),   # East corridor / right side hall
    ("Person_3", -4.0, -0.50, 0.0, 90.0),  # West corridor / deeper hall
)


def spawn_hospital_people(stage, assets_root: str) -> int:
    """Spawn static NVIDIA character assets into open hospital spots for YOLO survivor mapping."""
    person_url = f"{assets_root.rstrip('/')}/{PERSON_ASSET_REL}"
    root_xform = UsdGeom.Xform.Define(stage, "/World/HospitalPeople")
    spawned = 0
    for name, px, py, pz, rot_z in HOSPITAL_PEOPLE_SPAWNS:
        mount_path = f"/World/HospitalPeople/{name}"
        mount = UsdGeom.Xform.Define(stage, mount_path)
        mount.AddTranslateOp().Set(Gf.Vec3d(px, py, pz))
        mount.AddRotateZOp().Set(float(rot_z))
        char_prim = stage.DefinePrim(f"{mount_path}/Character")
        if char_prim.GetReferences().AddReference(person_url):
            # Subtle overhead light so YOLO sees the survivor clearly in the dark fire-disaster hospital
            light = UsdLux.SphereLight.Define(stage, f"{mount_path}/SurvivorLight")
            light.CreateRadiusAttr(0.15)
            light.CreateIntensityAttr(4000.0)
            UsdGeom.Xformable(light.GetPrim()).AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, 2.2))
            spawned += 1
        else:
            print(f"[WARN] Could not reference person asset {person_url} for {name}", flush=True)
    return spawned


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
) -> None:
    render_product = camera.get_render_product_path()
    if not render_product:
        raise RuntimeError("Go2 front camera render product is unavailable")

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
                ("CameraImage.inputs:renderProductPath", render_product),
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


def set_chase_camera(pos: np.ndarray, yaw: float) -> None:
    fx, fy = math.cos(yaw), math.sin(yaw)
    eye = np.array([pos[0] - CHASE_DIST * fx, pos[1] - CHASE_DIST * fy, pos[2] + CHASE_HEIGHT])
    target = np.array([pos[0] + 0.8 * fx, pos[1] + 0.8 * fy, pos[2] + 0.25])
    set_camera_view(eye=eye, target=target)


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
    import carb.settings
    _flow_settings = carb.settings.get_settings()
    _flow_settings.set("/rtx/flow/enabled", True)
    _flow_settings.set("/rtx/flow/pathTracingEnabled", True)
    _flow_settings.set("/rtx/flow/rayTracedReflectionsEnabled", True)
    _flow_settings.set("/rtx/flow/rayTracedTranslucencyEnabled", True)
    _flow_settings.set("/rtx/flow/rayTracedShadowsEnabled", True)
    _flow_settings.set("/rtx/flow/maxBlocks", 8192)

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

    if not args.no_people:
        n_people = spawn_hospital_people(stage, assets_root)
        coords_str = ", ".join(f"{n}=({x:.1f},{y:.1f})" for n, x, y, _, _ in HOSPITAL_PEOPLE_SPAWNS)
        print(
            f"[PEOPLE] Spawned {n_people} hospital survivor asset(s) for YOLO detection: {coords_str}",
            flush=True,
        )

    # physics_dt = 0.005s (200 Hz), decimation = 4 -> 50 Hz RL control
    world = World(stage_units_in_meters=1.0, physics_dt=1.0 / 200.0, rendering_dt=1.0 / 50.0)

    # Use NVIDIA official factory Unitree Go2 USD (clean physics & inertias)
    go2_usd = assets_root + "/Isaac/Robots/Unitree/Go2/go2.usd"
    add_reference_to_stage(go2_usd, "/World/Go2")
    if not use_run_policy:
        for prim in stage.Traverse():
            if "/World/Go2" in str(prim.GetPath()) and prim.IsA(UsdPhysics.RevoluteJoint):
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
    headlight.CreateIntensityAttr(15000.0)

    # Mount lightweight 360 deg 2D RTX LiDAR (Slamtec RPLIDAR S2E) on Go2's back for full 360 wall/corridor view
    lidar_rp_path = None
    lidar_prim_path = None
    lidar_frame_id = None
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
        print(
            f"[LIDAR-360] Mounted Slamtec RPLIDAR S2E at {lidar_prim_path} (frame={lidar_frame_id}) -> /scan",
            flush=True,
        )

    world.reset()
    create_go2_ros2_graph(
        camera,
        lidar_render_product=lidar_rp_path,
        lidar_prim_path=lidar_prim_path,
        lidar_frame_id=lidar_frame_id,
        publish_rgb=not args.no_rgb,
    )

    dof_names = list(robot.dof_names)
    sim_to_model = np.array([dof_names.index(n) for n in MODEL_JOINT_NAMES], dtype=np.int64)
    model_to_sim = np.array([MODEL_JOINT_NAMES.index(n) for n in dof_names], dtype=np.int64)

    default_model = RUN_DEFAULT_POS if use_run_policy else MOE_DEFAULT_POS
    default_sim = default_model[model_to_sim]
    kp_sim = RUN_KP[model_to_sim]
    kd_sim = RUN_KD[model_to_sim]
    effort_limits_sim = MOE_EFFORT_LIMITS[model_to_sim]

    run_policy = Go2RunActorPolicy(RUN_POLICY_PATH) if use_run_policy else None
    moe_policy = torch.jit.load(str(policy_file), map_location="cpu").eval() if not use_run_policy else None

    lin_attr = og.Controller.attribute("/ROS2_Go2/SubscribeTwist.outputs:linearVelocity")
    ang_attr = og.Controller.attribute("/ROS2_Go2/SubscribeTwist.outputs:angularVelocity")

    last_action = np.zeros(12, dtype=np.float32)
    target_pos_sim = default_sim.copy()
    cmd_vel = np.zeros(3, dtype=np.float32)
    physics_step = 0
    decimation = 4
    first_step = True

    def reset_go2() -> None:
        nonlocal moe_policy, last_action, target_pos_sim, physics_step
        ctrl = robot.get_articulation_controller()
        if use_run_policy:
            ctrl.set_gains(kps=kp_sim, kds=kd_sim)
        else:
            ctrl.set_gains(kps=np.zeros(12, dtype=np.float32), kds=np.zeros(12, dtype=np.float32))
            ctrl.set_max_efforts(effort_limits_sim)
            moe_policy = torch.jit.load(str(policy_file), map_location="cpu").eval()
        robot.set_world_pose(position=SPAWN_POS, orientation=SPAWN_QUAT)
        robot.set_linear_velocity(np.zeros(3, dtype=np.float32))
        robot.set_angular_velocity(np.zeros(3, dtype=np.float32))
        robot.set_joint_positions(default_sim)
        robot.set_joint_velocities(np.zeros(12, dtype=np.float32))
        last_action = np.zeros(12, dtype=np.float32)
        target_pos_sim = default_sim.copy()
        physics_step = 0

    def on_physics_step(step_size: float) -> None:
        nonlocal first_step, physics_step, last_action, target_pos_sim
        if first_step:
            reset_go2()
            first_step = False

        q_sim = robot.get_joint_positions().astype(np.float32)
        qd_sim = robot.get_joint_velocities().astype(np.float32)

        if physics_step % decimation == 0:
            pos, quat = robot.get_world_pose()
            R_wb = quat_to_rot_matrix(quat)
            R_bw = R_wb.T
            proj_gravity = gravity_from_quat(quat)

            if float(proj_gravity[2]) > -0.25 or float(pos[2]) < 0.08:
                reset_go2()
                return

            # Hold clean tall stance while waiting for commands (no awkward shuffling at spawn)
            if (
                abs(float(cmd_vel[0])) < 0.04
                and abs(float(cmd_vel[1])) < 0.04
                and abs(float(cmd_vel[2])) < 0.04
            ):
                last_action = np.zeros(12, dtype=np.float32)
                target_pos_sim = default_sim.copy()
                if use_run_policy:
                    robot.apply_action(ArticulationAction(joint_positions=target_pos_sim))
                else:
                    tau_sim = moe_pd_kp * (target_pos_sim - q_sim) - moe_pd_kd * qd_sim
                    robot.apply_action(ArticulationAction(joint_efforts=np.clip(tau_sim, -effort_limits_sim, effort_limits_sim)))
                physics_step += 1
                return

            ang_vel_b = (R_bw @ robot.get_angular_velocity()).astype(np.float32)
            q_model = q_sim[sim_to_model]
            qd_model = qd_sim[sim_to_model]

            if use_run_policy:
                obs = np.concatenate(
                    [
                        ang_vel_b,
                        proj_gravity,
                        cmd_vel,
                        q_model - RUN_DEFAULT_POS,
                        qd_model,
                        last_action,
                    ]
                ).astype(np.float32)
                last_action = run_policy.act(obs)
                target_pos_sim = (RUN_DEFAULT_POS + last_action * RUN_ACTION_SCALE)[model_to_sim]
            else:
                obs = np.concatenate(
                    [
                        ang_vel_b * 0.25,
                        proj_gravity,
                        cmd_vel * moe_cmd_obs_scale,
                        q_model - MOE_DEFAULT_POS,
                        qd_model * 0.05,
                        last_action,
                    ]
                ).astype(np.float32)
                with torch.no_grad():
                    last_action = (
                        moe_policy(torch.from_numpy(obs).unsqueeze(0))
                        .squeeze(0)
                        .numpy()
                        .astype(np.float32)
                    )
                last_action = np.clip(last_action, -10.0, 10.0)
                target_pos_sim = (MOE_DEFAULT_POS + last_action * 0.25)[model_to_sim]

        if use_run_policy:
            robot.apply_action(ArticulationAction(joint_positions=target_pos_sim))
        else:
            tau_sim = moe_pd_kp * (target_pos_sim - q_sim) - moe_pd_kd * qd_sim
            tau_sim = np.clip(tau_sim, -effort_limits_sim, effort_limits_sim)
            robot.apply_action(ArticulationAction(joint_efforts=tau_sim))
        physics_step += 1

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
        "/odom, /tf, /clock.",
        flush=True,
    )

    last_log_time = world.current_time
    while simulation_app.is_running():
        world.step(render=True)
        if not world.is_playing():
            continue

        lin_vec = og.Controller.get(lin_attr)
        ang_vec = og.Controller.get(ang_attr)
        raw_vx = float(lin_vec[0]) if lin_vec is not None and math.isfinite(float(lin_vec[0])) else 0.0
        raw_vy = float(lin_vec[1]) if lin_vec is not None and math.isfinite(float(lin_vec[1])) else 0.0
        raw_wz = float(ang_vec[2]) if ang_vec is not None and math.isfinite(float(ang_vec[2])) else 0.0
        target_vx = float(np.clip(raw_vx, -0.80, 2.00))
        target_vy = float(np.clip(raw_vy, -0.60, 0.60))
        target_wz = float(np.clip(raw_wz, -1.20, 1.20))
        # Responsive command ramping (single-stage crispness while preserving RL gait stability)
        cmd_vel[0] = 0.65 * cmd_vel[0] + 0.35 * target_vx
        cmd_vel[1] = 0.65 * cmd_vel[1] + 0.35 * target_vy
        cmd_vel[2] = 0.65 * cmd_vel[2] + 0.35 * target_wz

        pos, quat = robot.get_world_pose()
        R_wb = quat_to_rot_matrix(quat)
        yaw = math.atan2(float(R_wb[1, 0]), float(R_wb[0, 0]))
        if not args.headless:
            set_chase_camera(pos, yaw)

        if world.current_time - last_log_time >= 2.0:
            vel_w = robot.get_linear_velocity()
            speed = math.hypot(float(vel_w[0]), float(vel_w[1]))
            print(
                f"[Go2] pos=({pos[0]:.2f}, {pos[1]:.2f}, {pos[2]:.2f}) "
                f"speed={speed:.2f}m/s yaw={math.degrees(yaw):.1f}deg "
                f"cmd=(vx={cmd_vel[0]:.2f}, vy={cmd_vel[1]:.2f}, wz={cmd_vel[2]:.2f})",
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
