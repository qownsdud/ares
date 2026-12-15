"""Isaac Sim Go2 <-> ROS 2 bridge: 웹에서 클릭하면 Isaac 의 Go2 가 걷는다 (fake_go2 대신).

run_go2_hospital_disaster.py (팀장 파일) 를 복사해 ROS 2 입출력을 붙인 것. 정책 · 관측 · 높이 스캔 ·
순찰 로직은 원본 그대로 두었다 (원본 파일은 수정하지 않음).

  --mode ros (기본)  /robot1/cmd_vel → base_command. WAYPOINTS 순찰 · 장애물 회피는 쓰지 않는다.
  --mode patrol      원래 동작 (WAYPOINTS 순찰 + compute_obstacle_avoid_command). odom 은 그대로 발행.

ROS 2 (Isaac 내부 Jazzy rclpy, namespace --ns 기본 robot1)
  구독 cmd_vel (geometry_msgs/Twist)  vx, vy, wz 각각 ±1.0 clamp (정책 학습 범위), 0.5 s 없으면 0
  발행 odom (nav_msgs/Odometry, 50 Hz) frame odom → base_link. pose = Isaac world 좌표 그대로
       (world = map = odom), twist = 몸체 좌표계 속도
       /tf  odom → base_link
  rclpy 는 메인 루프에서 spin_once(timeout_sec=0) (Isaac 루프를 막지 않게)

실행 (환경 변수 설정은 run_bridge.sh 가 한다. /opt/ros/jazzy 를 source 한 셸에서도 됨):
  isaacpjt/scripts/run_bridge.sh                                # GUI, 불, 시작 (-4.8, 4.0, 0)
  isaacpjt/scripts/run_bridge.sh --no-fire --spawn -4.8,4.0,0.0
  isaacpjt/scripts/run_bridge.sh --mode patrol

지나간 길: ~/ares_logs/bridge_trace_<시간>.csv (t, x, y, yaw, vx_cmd, wz_cmd)
  → src/ares_planning/tools/plot_trace.py 로 지도 위에 그려서 좌표가 맞는지 확인
"""

import argparse
import math
import os
import signal
import sys
import time
from pathlib import Path

SCRIPT_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRIPT_DIR))
from go2_bridge_core import CMD_LIMIT, CMD_TIMEOUT_S, CmdVelHolder, TraceWriter, default_trace_path, parse_spawn  # noqa: E402


def parse_args():
    ap = argparse.ArgumentParser(description="Isaac Sim Go2 ROS 2 bridge (cmd_vel -> RL policy -> odom/TF)")
    ap.add_argument("--mode", choices=("ros", "patrol"), default="ros",
                    help="ros: /robot1/cmd_vel 로 걷기 (기본). patrol: 원래 WAYPOINTS 순찰")
    ap.add_argument("--spawn", default="-4.8,4.0,0.0",
                    help="시작 위치 x,y,yaw [m, m, rad] (기본: 지도 중앙 복도, fake_go2 와 같음)")
    ap.add_argument("--no-fire", action="store_true",
                    help="NVIDIA Flow (omni.flowusd) 불 · 연기를 끄고 가볍게 실행")
    ap.add_argument("--headless", action="store_true", help="화면 없이 실행")
    ap.add_argument("--ns", default="robot1", help="ROS namespace (기본 robot1)")
    ap.add_argument("--cmd-timeout", type=float, default=CMD_TIMEOUT_S,
                    help="cmd_vel 이 이 시간 [s] 넘게 없으면 정지 (기본 0.5)")
    ap.add_argument("--reset-hold", type=float, default=1.0,
                    help="넘어져서 reset 된 뒤 cmd 를 0 으로 유지하는 시간 [s] (기본 1.0)")
    ap.add_argument("--no-realtime", action="store_true",
                    help="실시간 맞추기를 끈다 (기본: 시뮬레이션이 벽시계보다 빠르면 기다림)")
    ap.add_argument("--no-follow-cam", action="store_true", help="카메라가 Go2 를 따라가지 않게")
    ap.add_argument("--trace", default="", help="지나간 길 CSV 경로 (기본 ~/ares_logs/bridge_trace_<시간>.csv)")
    return ap.parse_args()


ARGS = parse_args()
SPAWN_X, SPAWN_Y, SPAWN_YAW_ARG = parse_spawn(ARGS.spawn)
sys.argv = sys.argv[:1]          # Kit 이 우리 인자를 해석하지 않게

from isaacsim import SimulationApp  # noqa: E402

simulation_app = SimulationApp({"headless": ARGS.headless})

import carb.settings  # noqa: E402
import numpy as np  # noqa: E402
import omni.physx  # noqa: E402
import omni.timeline  # noqa: E402
import omni.usd  # noqa: E402
import torch  # noqa: E402
from isaacsim.core.api import World  # noqa: E402
from isaacsim.core.prims import SingleArticulation  # noqa: E402
from isaacsim.core.utils.extensions import enable_extension  # noqa: E402
from isaacsim.core.utils.rotations import quat_to_rot_matrix  # noqa: E402
from isaacsim.core.utils.stage import add_reference_to_stage  # noqa: E402
from isaacsim.core.utils.types import ArticulationAction  # noqa: E402
from isaacsim.core.utils.viewports import set_camera_view  # noqa: E402
from pxr import UsdGeom, UsdLux, UsdPhysics  # noqa: E402

# ROS 2: 확장을 켜고 한 번 update 한 뒤에 rclpy 를 import 한다 (확장이 내부 jazzy/rclpy 를 sys.path 에 넣음)
enable_extension("isaacsim.ros2.bridge")
simulation_app.update()

import rclpy  # noqa: E402
from geometry_msgs.msg import TransformStamped, Twist  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from tf2_ros import TransformBroadcaster  # noqa: E402

ISAACPJT_DIR = Path(__file__).resolve().parent.parent
HOSPITAL_USD = str(ISAACPJT_DIR / "scenes" / "hospital_fire_disaster.usd")
GO2_URDF_USD = str(ISAACPJT_DIR / "assets" / "go2" / "go2_from_urdf.usd")
POLICY_PATH = ISAACPJT_DIR / "policies" / "go2" / "rough_2026" / "policy.pt"
SNAP_PATH = os.environ.get("GO2_HOSPITAL_SNAP", "")

# Isaac Lab standard Go2 joint order (breadth-first)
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
# 시작 위치: --spawn (원본은 로비 (2.4, 1.8), 148°). 높이 0.44 m 는 원본과 같다
SPAWN_POS = np.array([SPAWN_X, SPAWN_Y, 0.44], dtype=np.float32)
SPAWN_YAW = float(SPAWN_YAW_ARG)
SPAWN_QUAT = np.array([math.cos(SPAWN_YAW * 0.5), 0.0, 0.0, math.sin(SPAWN_YAW * 0.5)], dtype=np.float32)
# 처음 카메라: Go2 뒤 2.8 m, 높이 1.4 m 에서 진행 방향을 본다 (원본은 로비 고정 시점)
CAM_EYE0 = np.array([SPAWN_X - 2.8 * math.cos(SPAWN_YAW), SPAWN_Y - 2.8 * math.sin(SPAWN_YAW), 1.40])
CAM_TARGET0 = np.array([SPAWN_X + 1.5 * math.cos(SPAWN_YAW), SPAWN_Y + 1.5 * math.sin(SPAWN_YAW), 0.45])

# Patrol waypoints: Burning Lobby -> Reception Passage -> Central Corridor -> Exam Rooms & back
WAYPOINTS = [
    np.array([1.2, 2.8], dtype=np.float32),
    np.array([-2.8, 4.6], dtype=np.float32),
    np.array([-8.5, 5.0], dtype=np.float32),
    np.array([-15.0, 5.0], dtype=np.float32),
    np.array([-22.0, 5.1], dtype=np.float32),
    np.array([-15.0, 5.0], dtype=np.float32),
    np.array([-5.0, 4.8], dtype=np.float32),
    np.array([2.5, 2.2], dtype=np.float32),
]

GX = np.linspace(-0.8, 0.8, 17, dtype=np.float32)
GY = np.linspace(-0.5, 0.5, 11, dtype=np.float32)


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
    settings.set_float_array("/rtx/fog/fogColor", [0.070, 0.045, 0.032])
    settings.set("/rtx/fog/fogColorIntensity", 1.25)
    settings.set("/rtx/fog/fogStartDist", 1.8)
    settings.set("/rtx/fog/fogEndDist", 16.5)
    settings.set("/rtx/fog/fogDistanceDensity", 0.78)
    settings.set("/rtx/fog/fogStartHeight", 3.4)
    settings.set("/rtx/fog/fogHeightDensity", 0.35)
    settings.set("/rtx/fog/fogHeightFalloff", 0.40)


def raycast_height_scan(scene_query, pos: np.ndarray, yaw: float) -> np.ndarray:
    """17x11 (187-ray) PhysX downward height scan starting below low overhead slabs (pos.z + 0.24m)."""
    cy, sy = math.cos(yaw), math.sin(yaw)
    scan = np.empty(11 * 17, dtype=np.float32)
    idx = 0
    ray_dir = (0.0, 0.0, -1.0)
    # Start just above Go2's back so overhead collapsed beams (~0.75m+) don't occlude floor scan!
    start_z = float(pos[2]) + 0.24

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


def compute_obstacle_avoid_command(
    scene_query,
    pos: np.ndarray,
    yaw: float,
    goal_xy: np.ndarray,
    height_scan: np.ndarray,
    proj_gravity: np.ndarray,
    prev_vx: float,
) -> np.ndarray:
    """Waypoint tracking + horizontal front RayCast obstacle avoidance + terrain-adaptive speed."""
    to_goal = goal_xy - pos[:2]
    if float(np.linalg.norm(to_goal)) < 1e-3:
        return np.zeros(3, dtype=np.float32)

    target_yaw = math.atan2(float(to_goal[1]), float(to_goal[0]))
    yaw_err = math.atan2(math.sin(target_yaw - yaw), math.cos(target_yaw - yaw))

    # Horizontal 5-ray fan ahead of Go2 to steer around overturned beds, carts, and low walls
    ray_origin = (float(pos[0]), float(pos[1]), float(pos[2]) + 0.04)
    angles = [-0.65, -0.30, 0.0, 0.30, 0.65]
    dists = []
    for a in angles:
        ang = yaw + a
        d_vec = (math.cos(ang), math.sin(ang), 0.0)
        hit = scene_query.raycast_closest(ray_origin, d_vec, 2.2)
        if hit["hit"] and "/World/Go2" not in hit.get("collision", ""):
            dists.append(float(hit["distance"]))
        else:
            dists.append(2.2)

    left_clear = 0.5 * (dists[3] + dists[4])
    right_clear = 0.5 * (dists[0] + dists[1])
    center_clear = dists[2]

    avoid_wz = 0.0
    if center_clear < 1.25 or min(dists[1], dists[3]) < 0.95:
        avoid_wz = 1.05 if left_clear >= right_clear else -1.05

    wz = float(np.clip(1.15 * yaw_err + avoid_wz, -0.95, 0.95))

    # Terrain difficulty from front half of height_scan
    front_grid = height_scan.reshape(11, 17)[:, 9:]
    front_std = float(np.std(front_grid))
    tilt = float(np.linalg.norm(proj_gravity[:2]))
    difficulty = float(np.clip(front_std * 5.0 + tilt * 1.1, 0.0, 1.0))

    target_vx = (0.95 - 0.45 * difficulty) - 0.20 * abs(yaw_err)
    if center_clear < 0.65:
        target_vx = 0.25
    target_vx = float(np.clip(target_vx, 0.25, 1.05))
    vx = 0.85 * prev_vx + 0.15 * target_vx
    return np.array([vx, 0.0, wz], dtype=np.float32)


class RosIO:
    """cmd_vel 구독 · odom / TF 발행. Isaac 루프에서 spin() 을 불러 콜백을 처리한다."""

    def __init__(self, ns, mode, cmd_timeout):
        rclpy.init()
        self.node = rclpy.create_node("go2_ros_bridge", namespace=ns)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.holder = CmdVelHolder(limit=CMD_LIMIT, timeout=cmd_timeout)
        self.odom_pub = self.node.create_publisher(Odometry, "odom", 10)
        self.tf = TransformBroadcaster(self.node)
        if mode == "ros":
            self.node.create_subscription(Twist, "cmd_vel", self._on_cmd, 10)
        ns_txt = f"/{ns}" if ns else ""
        print(f"[ROS] node go2_ros_bridge ns={ns_txt or '/'} mode={mode} "
              f"ROS_DOMAIN_ID={os.environ.get('ROS_DOMAIN_ID', '0')} rclpy={rclpy.__file__}", flush=True)

    def _on_cmd(self, msg):
        self.holder.on_cmd(time.monotonic(), msg.linear.x, msg.linear.y, msg.angular.z)

    def spin(self, max_callbacks=5):
        # spin_once(timeout_sec=0): 기다리지 않는다. 한 번에 콜백 하나라 몇 번 부른다
        for _ in range(max_callbacks):
            self.executor.spin_once(timeout_sec=0)

    def publish(self, pos, quat_wxyz, lin_vel_b, ang_vel_b):
        stamp = self.node.get_clock().now().to_msg()
        w, x, y, z = (float(v) for v in quat_wxyz)
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_link"
        p = odom.pose.pose
        p.position.x, p.position.y, p.position.z = float(pos[0]), float(pos[1]), float(pos[2])
        p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = x, y, z, w
        tw = odom.twist.twist
        tw.linear.x, tw.linear.y, tw.linear.z = (float(v) for v in lin_vel_b)
        tw.angular.x, tw.angular.y, tw.angular.z = (float(v) for v in ang_vel_b)
        self.odom_pub.publish(odom)

        tf = TransformStamped()
        tf.header.stamp = stamp
        tf.header.frame_id = "odom"
        tf.child_frame_id = "base_link"
        tf.transform.translation.x, tf.transform.translation.y = float(pos[0]), float(pos[1])
        tf.transform.translation.z = float(pos[2])
        r = tf.transform.rotation
        r.x, r.y, r.z, r.w = x, y, z, w
        self.tf.sendTransform(tf)

    def close(self):
        try:
            self.executor.remove_node(self.node)
            self.node.destroy_node()
        finally:
            rclpy.try_shutdown()


def main():
    mode = ARGS.mode
    print(f"[Bridge] mode={mode} spawn=({SPAWN_X:.2f}, {SPAWN_Y:.2f}, {math.degrees(SPAWN_YAW):.0f}°) "
          f"fire={'off' if ARGS.no_fire else 'on'} realtime={'off' if ARGS.no_realtime else 'on'}", flush=True)

    # 1. NVIDIA Flow & RTX disaster settings BEFORE loading stage (--no-fire 면 Flow 를 켜지 않는다)
    if ARGS.no_fire:
        carb.settings.get_settings().set("/rtx/flow/enabled", False)
    else:
        enable_extension("omni.flowusd")
        simulation_app.update()
        apply_rtx_disaster_settings()

    # 2. Load the full-hospital mega-fire disaster stage
    ctx = omni.usd.get_context()
    ctx.open_stage(HOSPITAL_USD)
    for _ in range(5):
        simulation_app.update()
    if ARGS.no_fire:
        carb.settings.get_settings().set("/rtx/flow/enabled", False)
    else:
        apply_rtx_disaster_settings()

    stage = ctx.get_stage()

    # Dim original bright lights inside /World/Hospital & clear debris overlapping the spawn pad / camera view
    # (원본 로직, 기준만 --spawn 위치와 그 뒤 카메라 위치로)
    removed = []
    if stage:
        xf_cache = UsdGeom.XformCache()
        to_remove = []
        for prim in stage.Traverse():
            pstr = str(prim.GetPath())
            if pstr.startswith("/World/Hospital/"):
                if prim.IsA(UsdLux.LightAPI) or "Light" in prim.GetTypeName():
                    inten = prim.GetAttribute("inputs:intensity") or prim.GetAttribute("intensity")
                    if inten and inten.IsValid():
                        val = inten.Get()
                        if isinstance(val, (int, float)) and val > 25.0:
                            inten.Set(float(val) * 0.06)
            elif pstr.startswith("/World/Disaster/OverturnedProps/") or pstr.startswith("/World/Disaster/Collapse/"):
                if prim.GetParent().GetName() in ("OverturnedProps", "Collapse"):
                    t = xf_cache.GetLocalToWorldTransform(prim).ExtractTranslation()
                    d_spawn = math.hypot(float(t[0]) - float(SPAWN_POS[0]), float(t[1]) - float(SPAWN_POS[1]))
                    d_cam = math.hypot(float(t[0]) - float(CAM_EYE0[0]), float(t[1]) - float(CAM_EYE0[1]))
                    if d_spawn < 1.55 or d_cam < 1.35:
                        to_remove.append(prim.GetPath())
        for rp in to_remove:
            stage.RemovePrim(rp)
            removed.append(str(rp))
    print(f"[Bridge] spawn 주변 잔해 제거 {len(removed)}개: {removed}", flush=True)

    # 3. Create World on the loaded hospital stage (200Hz physics, 50Hz rendering -> decimation=4)
    rendering_dt = 1.0 / 50.0
    world = World(stage_units_in_meters=1.0, physics_dt=1.0 / 200.0, rendering_dt=rendering_dt)

    # 4. Spawn URDF-imported Unitree Go2 and switch URDF angular drives to "force" mode!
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

    # Map robot DOF names explicitly to Isaac Lab policy joint order!
    dof_names = list(robot.dof_names)
    print("URDF Go2 DOF order:", dof_names, flush=True)
    sim_to_pol = np.array([dof_names.index(n) for n in POLICY_JOINT_ORDER], dtype=np.int64)
    pol_to_sim = np.array([POLICY_JOINT_ORDER.index(n) for n in dof_names], dtype=np.int64)

    default_pos_pol = np.array([DEFAULT_POS_BY_NAME[n] for n in POLICY_JOINT_ORDER], dtype=np.float32)
    default_pos_sim = default_pos_pol[pol_to_sim]
    kps = np.full(12, 25.0, dtype=np.float32)
    kds = np.full(12, 0.5, dtype=np.float32)

    # 5. Load 2026 pretrained rough-terrain RL policy
    policy = torch.jit.load(str(POLICY_PATH), map_location="cpu")
    policy.eval()
    print("Loaded 2026 Go2 rough-terrain RL policy:", POLICY_PATH, flush=True)

    scene_query = omni.physx.get_physx_scene_query_interface()

    # Collect flickering fire & emergency lights
    fire_lights = []
    emergency_lights = []
    if stage:
        lights_root = stage.GetPrimAtPath("/World/Disaster/Lights")
        if lights_root and lights_root.IsValid():
            for idx, child in enumerate(lights_root.GetChildren()):
                light = UsdLux.SphereLight(child)
                inten_attr = light.GetIntensityAttr()
                if not inten_attr or not inten_attr.IsValid():
                    continue
                base_val = float(inten_attr.Get() or 36000.0)
                if child.GetName().startswith("FireLight_"):
                    fire_lights.append((inten_attr, base_val, idx * 1.37))
                elif child.GetName().startswith("EmergencyRed_"):
                    emergency_lights.append((inten_attr, base_val, idx * 0.9))

    if not ARGS.headless:
        set_camera_view(eye=CAM_EYE0, target=CAM_TARGET0)

    ros = RosIO(ARGS.ns, mode, ARGS.cmd_timeout)
    # 매 줄 flush: Isaac 이 강제 종료돼도 지나간 길은 남는다 (50 줄/s 라 부담 없음)
    trace = TraceWriter(ARGS.trace or default_trace_path(), flush_every=1)
    print(f"[Bridge] 지나간 길 기록: {trace.path}", flush=True)

    goal_idx = 0
    last_action_pol = np.zeros(12, dtype=np.float32)
    initial_cmd = np.array([0.65, 0.0, 0.0] if mode == "patrol" else [0.0, 0.0, 0.0], dtype=np.float32)
    base_command = initial_cmd.copy()
    physics_step = 0
    sim_time = 0.0
    decimation = 4
    first_step = True
    reset_needed = False
    falls = 0
    state = {"pos": SPAWN_POS.copy(), "yaw": SPAWN_YAW}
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
        base_command = initial_cmd.copy()
        physics_step = 0

    def on_physics_step(step_size: float):
        nonlocal first_step, physics_step, goal_idx, last_action_pol, base_command, sim_time, falls

        sim_time += step_size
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

            # Auto-recover if tipped over severely on steep debris
            if float(proj_gravity[2]) > -0.25 or float(pos[2]) < 0.05:
                falls += 1
                print(f"[Bridge] 넘어짐 #{falls}: t={sim_time:.1f}s pos=({float(pos[0]):.2f}, {float(pos[1]):.2f}, "
                      f"{float(pos[2]):.2f}) cmd=({float(base_command[0]):.2f}, {float(base_command[2]):.2f}) "
                      f"→ 시작 위치로 reset, cmd 0 ({ARGS.reset_hold:.1f}s 유지)", flush=True)
                ros.holder.hold_zero(time.monotonic(), ARGS.reset_hold)
                reset_robot_state()
                return

            height_scan = raycast_height_scan(scene_query, pos, yaw)

            if mode == "patrol":
                goal_xy = WAYPOINTS[goal_idx]
                if float(np.linalg.norm(goal_xy - pos[:2])) < 0.85:
                    goal_idx = (goal_idx + 1) % len(WAYPOINTS)
                    goal_xy = WAYPOINTS[goal_idx]

                base_command = compute_obstacle_avoid_command(
                    scene_query, pos, yaw, goal_xy, height_scan, proj_gravity, float(base_command[0])
                )
            else:
                base_command = np.array(ros.holder.get(time.monotonic()), dtype=np.float32)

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

            # ROS 출력 (정책 스텝마다 = 50 Hz) + 지나간 길
            ros.publish(pos, quat, lin_vel_b, ang_vel_b)
            trace.write(sim_time, float(pos[0]), float(pos[1]), yaw, float(base_command[0]), float(base_command[2]))
            state["pos"], state["yaw"] = pos, yaw

        physics_step += 1

    world.add_physics_callback("go2_ros_bridge", on_physics_step)
    world.play()

    render_frame = 0
    captured = False
    rt_base = time.monotonic()
    rt_frames = 0
    rate_t, rate_frames = time.monotonic(), 0
    cam_eye, cam_target = CAM_EYE0.copy(), CAM_TARGET0.copy()

    # Ctrl-C / kill: Kit 기본 처리는 finally 를 거치지 않고 끝내므로, 플래그만 세우고 루프를 빠져나간다
    stop = {"sig": None}

    def on_signal(signum, _frame):
        stop["sig"] = signum

    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)

    try:
        while simulation_app.is_running() and stop["sig"] is None:
            world.step(render=True)
            render_frame += 1
            ros.spin()

            if world.is_stopped():
                reset_needed = True
            elif world.is_playing():
                if reset_needed:
                    world.reset()
                    first_step = True
                    reset_needed = False

            # 실시간 맞추기: world.step 한 번 = 시뮬레이션 0.02 s. 벽시계보다 앞서면 기다린다
            # (ROS 쪽 path_follower · cmd_vel 타임아웃은 벽시계 기준이다)
            rt_frames += 1
            if not ARGS.no_realtime:
                ahead = rt_base + rt_frames * rendering_dt - time.monotonic()
                if ahead > 0:
                    time.sleep(ahead)
                elif ahead < -0.2:          # 많이 늦으면 기준을 다시 잡는다 (따라잡느라 몰아서 돌지 않게)
                    rt_base, rt_frames = time.monotonic(), 0

            # 카메라: Go2 뒤를 부드럽게 따라간다
            if not ARGS.headless and not ARGS.no_follow_cam and render_frame % 2 == 0:
                p, yw = state["pos"], state["yaw"]
                eye = np.array([p[0] - 2.8 * math.cos(yw), p[1] - 2.8 * math.sin(yw), 1.40])
                tgt = np.array([p[0] + 1.5 * math.cos(yw), p[1] + 1.5 * math.sin(yw), 0.45])
                cam_eye += 0.12 * (eye - cam_eye)
                cam_target += 0.12 * (tgt - cam_target)
                set_camera_view(eye=cam_eye, target=cam_target)

            # Live firelight flicker & emergency red beacon pulse
            if render_frame % 3 == 0:
                t = time.monotonic() - t0
                for attr, base, phase in fire_lights:
                    flicker = 1.0 + 0.22 * math.sin(7.0 * t + phase) + 0.12 * math.sin(14.3 * t + phase * 1.9)
                    attr.Set(base * flicker)
                for attr, base, phase in emergency_lights:
                    pulse = 0.20 + 0.80 * (0.5 + 0.5 * math.sin(4.0 * t + phase))
                    attr.Set(base * pulse)

            if render_frame % 100 == 0:
                now = time.monotonic()
                rtf = (render_frame - rate_frames) * rendering_dt / max(now - rate_t, 1e-6)
                rate_t, rate_frames = now, render_frame
                p, _ = robot.get_world_pose()
                print(
                    f"[Go2] frame={render_frame} pos=({p[0]:.2f}, {p[1]:.2f}, {p[2]:.2f}) "
                    f"cmd=({base_command[0]:.2f}, {base_command[1]:.2f}, {base_command[2]:.2f}) "
                    f"rtf={rtf:.2f} cmd_rx={ros.holder.count} falls={falls}"
                    + (f" wp={goal_idx}" if mode == "patrol" else ""),
                    flush=True,
                )

            if SNAP_PATH and not captured and render_frame == 120:
                try:
                    from omni.kit.viewport.utility import capture_viewport_to_file, get_active_viewport

                    vp = get_active_viewport()
                    if vp is not None:
                        capture_viewport_to_file(vp, SNAP_PATH)
                        print(f"[SNAPSHOT] Captured Go2 hospital view to {SNAP_PATH}", flush=True)
                except Exception as exc:
                    print(f"[SNAPSHOT] Failed: {exc}", flush=True)
                captured = True
    except KeyboardInterrupt:
        pass
    finally:
        if stop["sig"] is not None:
            print(f"[Bridge] 신호 {signal.Signals(stop['sig']).name} 받음: 종료합니다", flush=True)
        trace.close()
        print(f"[Bridge] 종료: 지나간 길 {trace.rows}줄 → {trace.path}, 넘어짐 {falls}회", flush=True)
        ros.close()
        simulation_app.close()


if __name__ == "__main__":
    main()
