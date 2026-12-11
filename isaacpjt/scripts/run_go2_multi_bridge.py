"""Isaac Sim Go2 N 대 <-> ROS 2 bridge (기본 2 대): 로봇마다 cmd_vel → RL 정책 → odom / TF.

run_go2_ros_bridge.py (한 대, 수정하지 않음) 를 바탕으로 만든 새 스크립트. 바뀐 점
  - 로봇 prim /World/Go2_1 ... /World/Go2_N, spawn 은 --spawns "x,y,yaw;x,y,yaw"
  - 정책은 한 번 로드, N 대 관측을 (N, 235) 로 묶어 한 번에 추론. last_action · 관절 순서 매핑은 로봇별
  - 높이 스캔 (187 레이) 은 로봇별. 레이가 자기 몸만 무시하고 다른 로봇은 장애물로 본다
    (go2_multi_core.is_own_body: '/World/Go2_1' 자신과 그 아래만. "/World/Go2" 접두사 비교는 쓰지 않음)
  - 넘어짐 감지 · reset 은 로봇별 (그 로봇만 자기 spawn 으로, 나머지는 계속 걷는다)
  - 성능 로그: --perf-period 초마다 RTF 와 구간별 시간 (ms) 을 출력하고 CSV 로 저장

ROS 2 (Isaac 내부 Jazzy rclpy, 노드 하나 /go2_multi_bridge)
  구독 /robotN/cmd_vel (geometry_msgs/Twist)  로봇별 ±1.0 clamp, 0.5 s 없으면 0
       /robotN/reset_pose (std_msgs/Empty)    그 로봇만 시작 위치 · 기본 자세로 되돌린다 (시험용)
  발행 /robotN/odom (nav_msgs/Odometry, 정책 스텝 50 Hz)  frame robotN/odom → robotN/base_link
       /tf  robotN/odom → robotN/base_link  (map → robotN/odom 은 launch 의 static TF, 항등)
       pose = Isaac world 좌표 그대로 (world = map = robotN/odom), twist = 몸체 좌표계 속도
  frame 이름은 --odom-frame / --base-frame 템플릿 ({ns} 가 robotN 으로 바뀜). 접두사 없이: --odom-frame odom

실행 (환경 변수는 run_multi_bridge.sh 가 설정, ROS_DOMAIN_ID 기본 102):
  isaacpjt/scripts/run_multi_bridge.sh --no-fire --headless
  isaacpjt/scripts/run_multi_bridge.sh --robots 2 --spawns "-3.0,10.0,0.0;-6.0,10.0,3.1416"
  isaacpjt/scripts/run_multi_bridge.sh --robots 1        # 같은 계측으로 한 대 기준선

성능 CSV (~/ares_logs/multi_perf_<시각>.csv), 열 = <구간>_mean_ms / _max_ms / _n
  step     world.step 한 번 (= 시뮬레이션 0.02 s: 물리 4 스텝 + 렌더 + Kit)
  physx    그 안의 PhysX 시뮬레이션 시간 (프레임당 4 스텝 합, 우리 콜백 시간은 뺌)
  cb       우리 물리 콜백 전체 (아래 state ~ pub 의 합 + 기타)
  other    step - physx - cb  (렌더 · Kit 업데이트 · 확장)
  state    N 대 자세 · 속도 · 관절 읽기
  scan_i   로봇 i 높이 스캔 (187 레이),  scan  N 대 합
  policy   (N, 235) 한 번 추론
  apply    N 대 관절 목표 쓰기
  act      (--actuator dcmotor) 물리 스텝마다 N 대 토크 계산 · 쓰기
  pub      odom · TF 발행 + trace 기록
  spin     rclpy spin_once x --spin-per-frame (cmd_vel 수신)
  loop     루프 한 바퀴 (실시간 맞추기 sleep 제외)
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
from go2_bridge_core import CMD_LIMIT, CMD_TIMEOUT_S, CmdVelHolder, TraceWriter  # noqa: E402
from go2_multi_core import (  # noqa: E402
    DEFAULT_BASE_FRAME, DEFAULT_ODOM_FRAME, DEFAULT_SPAWNS, PerfLog, default_perf_path, default_trace_dir,
    format_perf, frame_name, is_own_body, min_spawn_gap, parse_spawns, robot_ns, robot_prim,
    ORIGINAL_EFFORT, TRAIN_DAMPING, TRAIN_EFFORT_LIMIT, TRAIN_SATURATION_EFFORT, TRAIN_STIFFNESS, TRAIN_VELOCITY_LIMIT,
    dc_motor_effort, per_joint)


def parse_args():
    ap = argparse.ArgumentParser(description="Isaac Sim Go2 x N ROS 2 bridge (cmd_vel -> RL policy -> odom/TF)")
    ap.add_argument("--robots", type=int, default=2, help="로봇 대수 (기본 2)")
    ap.add_argument("--spawns", default=DEFAULT_SPAWNS,
                    help=f'시작 위치 "x,y,yaw;x,y,yaw" [m, m, rad] (기본 "{DEFAULT_SPAWNS}")')
    ap.add_argument("--mode", choices=("ros", "patrol"), default="ros",
                    help="ros: /robotN/cmd_vel 로 걷기 (기본). patrol: 원래 WAYPOINTS 순찰 (로봇별)")
    ap.add_argument("--no-fire", action="store_true", help="NVIDIA Flow (불 · 연기) 를 끄고 가볍게 실행")
    ap.add_argument("--headless", action="store_true", help="화면 없이 실행")
    ap.add_argument("--ns-prefix", default="robot", help="namespace 접두사 (기본 robot → robot1, robot2)")
    ap.add_argument("--odom-frame", default=DEFAULT_ODOM_FRAME, help="odom frame 템플릿 (기본 '{ns}/odom')")
    ap.add_argument("--base-frame", default=DEFAULT_BASE_FRAME, help="base frame 템플릿 (기본 '{ns}/base_link')")
    ap.add_argument("--cmd-timeout", type=float, default=CMD_TIMEOUT_S, help="cmd_vel 이 이 시간 [s] 넘게 없으면 정지")
    ap.add_argument("--reset-hold", type=float, default=1.0, help="넘어져서 reset 된 뒤 cmd 를 0 으로 두는 시간 [s]")
    ap.add_argument("--no-realtime", action="store_true",
                    help="실시간 맞추기를 끈다 (최대 속도로 돌려 여유를 잰다. RTF 가 1 을 넘을 수 있음)")
    ap.add_argument("--no-follow-cam", action="store_true", help="카메라가 로봇을 따라가지 않게")
    ap.add_argument("--cam-robot", type=int, default=1, help="카메라가 따라갈 로봇 번호 (기본 1)")
    ap.add_argument("--trace", default="", help="로봇별 지나간 길 CSV 디렉터리 (기본 ~/ares_logs/multi_trace_<시각>/)")
    ap.add_argument("--perf-period", type=float, default=10.0, help="성능 로그 주기 [s] (벽시계)")
    ap.add_argument("--perf-csv", default="", help="성능 CSV 경로 (기본 ~/ares_logs/multi_perf_<시각>.csv)")
    ap.add_argument("--spin-per-frame", type=int, default=0,
                    help="프레임당 rclpy spin_once 횟수 (0 = 자동 max(2, N): cmd_vel 20 Hz x N 대를 50 Hz 프레임에서 다 받는 최소)."
                         " 한 대 브리지는 5 를 쓴다. spin_once 한 번에 약 0.3 ms")
    ap.add_argument("--effort-limits", choices=("original", "train"), default="original",
                    help="original: 모든 관절 35 N·m (원래 스크립트 값, 기본). train: 학습 설정 hip·thigh 23.7, calf 45.43")
    ap.add_argument("--actuator", choices=("pd", "dcmotor"), default="dcmotor",
                    help="dcmotor (기본): Isaac Lab DCMotor 처럼 물리 스텝마다 토크를 직접 계산해 넣는다 (드라이브 kp·kd 0,"
                         " saturation · velocity limit 은 env.yaml 값. 학습과 같은 모델, 직진 추종이 가장 좋음)."
                         " pd: PhysX 관절 드라이브 (kp 25, kd 0.5, 원래 스크립트 방식)")
    ap.add_argument("--asset", choices=("urdf", "isaaclab"), default="urdf",
                    help="urdf: isaacpjt/assets/go2/go2_from_urdf.usd (기본). isaaclab: Isaac Sim 5.1 에셋 "
                         "Isaac/Robots/Unitree/Go2/go2.usd (Isaac Lab UNITREE_GO2_CFG 가 쓰는 것과 같은 로봇)")
    ap.add_argument("--torch-threads", type=int, default=2,
                    help="torch CPU 스레드 수 (기본 2, 0 = torch 기본값 = 코어 수). 입력이 (N, 235) 로 작아서 스레드가 많으면"
                         " Kit · Flow 와 CPU 를 다퉈 오히려 느려진다 (불 + 창: 24 스레드 10.9 ms → 2 스레드 0.3 ms)")
    return ap.parse_args()


def _join_negative_values(argv, opts=("--spawns",)):
    """'--spawns -3.0,10,0;...' 처럼 값이 '-' 로 시작하면 argparse 가 옵션으로 읽으므로 '--spawns=값' 으로 붙인다."""
    out, i = [], 0
    while i < len(argv):
        if argv[i] in opts and i + 1 < len(argv):
            out.append(f"{argv[i]}={argv[i + 1]}")
            i += 2
        else:
            out.append(argv[i])
            i += 1
    return out


sys.argv[1:] = _join_negative_values(sys.argv[1:])
ARGS = parse_args()
if ARGS.robots < 1:
    raise SystemExit("--robots 는 1 이상")
SPAWNS = parse_spawns(ARGS.spawns, ARGS.robots)
sys.argv = sys.argv[:1]          # Kit 이 우리 인자를 해석하지 않게

from isaacsim import SimulationApp  # noqa: E402

simulation_app = SimulationApp({"headless": ARGS.headless})

import carb.settings  # noqa: E402
import numpy as np  # noqa: E402
import omni.physx  # noqa: E402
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

enable_extension("isaacsim.ros2.bridge")
simulation_app.update()

import rclpy  # noqa: E402
from geometry_msgs.msg import TransformStamped, Twist  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from std_msgs.msg import Empty  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from tf2_ros import TransformBroadcaster  # noqa: E402

ISAACPJT_DIR = Path(__file__).resolve().parent.parent
HOSPITAL_USD = str(ISAACPJT_DIR / "scenes" / "hospital_fire_disaster.usd")
GO2_URDF_USD = str(ISAACPJT_DIR / "assets" / "go2" / "go2_from_urdf.usd")
POLICY_PATH = ISAACPJT_DIR / "policies" / "go2" / "rough_2026" / "policy.pt"

# 아래 상수 · 함수 본문은 run_go2_ros_bridge.py 와 같다 (자기 몸 판정만 로봇별로 바뀜)
POLICY_JOINT_ORDER = [
    "FL_hip_joint", "FR_hip_joint", "RL_hip_joint", "RR_hip_joint",
    "FL_thigh_joint", "FR_thigh_joint", "RL_thigh_joint", "RR_thigh_joint",
    "FL_calf_joint", "FR_calf_joint", "RL_calf_joint", "RR_calf_joint",
]
DEFAULT_POS_BY_NAME = {
    "FL_hip_joint": 0.1, "RL_hip_joint": 0.1, "FR_hip_joint": -0.1, "RR_hip_joint": -0.1,
    "FL_thigh_joint": 0.8, "FR_thigh_joint": 0.8, "RL_thigh_joint": 1.0, "RR_thigh_joint": 1.0,
    "FL_calf_joint": -1.5, "FR_calf_joint": -1.5, "RL_calf_joint": -1.5, "RR_calf_joint": -1.5,
}
ACTION_SCALE = 0.25
SPAWN_Z = 0.44
OBS_DIM = 235
WAYPOINTS = [np.array(p, dtype=np.float32) for p in
             ([1.2, 2.8], [-2.8, 4.6], [-8.5, 5.0], [-15.0, 5.0], [-22.0, 5.1], [-15.0, 5.0], [-5.0, 4.8], [2.5, 2.2])]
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


def raycast_height_scan(scene_query, pos, yaw, own_prim):
    """17x11 (187-ray) 아래 방향 높이 스캔 (원본과 같음). own_prim 의 collision 만 뚫고 지나간다."""
    cy, sy = math.cos(yaw), math.sin(yaw)
    scan = np.empty(11 * 17, dtype=np.float32)
    idx = 0
    ray_dir = (0.0, 0.0, -1.0)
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
                if is_own_body(hit.get("collision", ""), own_prim):
                    z_cur = float(hit["position"][2]) - 0.02
                    continue
                hit_z = float(hit["position"][2])
                break
            scan[idx] = float(np.clip(float(pos[2]) - hit_z - 0.5, -1.0, 1.0))
            idx += 1
    return scan


def compute_obstacle_avoid_command(scene_query, pos, yaw, goal_xy, height_scan, proj_gravity, prev_vx, own_prim):
    """원본 순찰 명령 (웨이포인트 + 앞쪽 5 레이 회피). 다른 로봇도 장애물."""
    to_goal = goal_xy - pos[:2]
    if float(np.linalg.norm(to_goal)) < 1e-3:
        return np.zeros(3, dtype=np.float32)
    target_yaw = math.atan2(float(to_goal[1]), float(to_goal[0]))
    yaw_err = math.atan2(math.sin(target_yaw - yaw), math.cos(target_yaw - yaw))
    ray_origin = (float(pos[0]), float(pos[1]), float(pos[2]) + 0.04)
    dists = []
    for a in (-0.65, -0.30, 0.0, 0.30, 0.65):
        ang = yaw + a
        hit = scene_query.raycast_closest(ray_origin, (math.cos(ang), math.sin(ang), 0.0), 2.2)
        if hit["hit"] and not is_own_body(hit.get("collision", ""), own_prim):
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
    front_grid = height_scan.reshape(11, 17)[:, 9:]
    difficulty = float(np.clip(float(np.std(front_grid)) * 5.0 + float(np.linalg.norm(proj_gravity[:2])) * 1.1, 0.0, 1.0))
    target_vx = (0.95 - 0.45 * difficulty) - 0.20 * abs(yaw_err)
    if center_clear < 0.65:
        target_vx = 0.25
    target_vx = float(np.clip(target_vx, 0.25, 1.05))
    return np.array([0.85 * prev_vx + 0.15 * target_vx, 0.0, wz], dtype=np.float32)


class Go2Unit:
    """로봇 한 대의 상태 (Isaac 핸들 · 관절 매핑 · 마지막 행동 · 명령 · 넘어짐 · trace)."""

    def __init__(self, idx, spawn, mode, cmd_timeout):
        self.idx = idx
        self.prim = robot_prim(idx)
        self.ns = robot_ns(idx, ARGS.ns_prefix)
        self.odom_frame = frame_name(ARGS.odom_frame, self.ns)
        self.base_frame = frame_name(ARGS.base_frame, self.ns)
        x, y, yaw = spawn
        self.spawn_pos = np.array([x, y, SPAWN_Z], dtype=np.float32)
        self.spawn_yaw = float(yaw)
        self.spawn_quat = np.array([math.cos(yaw * 0.5), 0.0, 0.0, math.sin(yaw * 0.5)], dtype=np.float32)
        self.holder = CmdVelHolder(limit=CMD_LIMIT, timeout=cmd_timeout)
        self.initial_cmd = np.array([0.65, 0.0, 0.0] if mode == "patrol" else [0.0, 0.0, 0.0], dtype=np.float32)
        self.base_command = self.initial_cmd.copy()
        self.last_action = np.zeros(12, dtype=np.float32)
        self.goal_idx = 0
        self.falls = 0
        self.reset_requested = False
        self.robot = None
        self.trace = None
        self.pos = self.spawn_pos.copy()
        self.yaw = self.spawn_yaw

    def bind(self, robot):
        self.robot = robot
        dof_names = list(robot.dof_names)
        self.sim_to_pol = np.array([dof_names.index(n) for n in POLICY_JOINT_ORDER], dtype=np.int64)
        self.pol_to_sim = np.array([POLICY_JOINT_ORDER.index(n) for n in dof_names], dtype=np.int64)
        self.default_pos_pol = np.array([DEFAULT_POS_BY_NAME[n] for n in POLICY_JOINT_ORDER], dtype=np.float32)
        self.default_pos_sim = self.default_pos_pol[self.pol_to_sim]
        # 관절별 한계 (시뮬레이션 관절 순서)
        self.train_effort_sim = np.array(per_joint(TRAIN_EFFORT_LIMIT, dof_names), dtype=np.float32)
        self.sat_sim = np.array(per_joint(TRAIN_SATURATION_EFFORT, dof_names), dtype=np.float64)
        self.vlim_sim = np.array(per_joint(TRAIN_VELOCITY_LIMIT, dof_names), dtype=np.float64)
        if ARGS.actuator == "dcmotor" or ARGS.effort_limits == "train":
            self.max_effort_sim = self.train_effort_sim
        else:
            self.max_effort_sim = np.full(12, ORIGINAL_EFFORT, dtype=np.float32)
        self.target_sim = self.default_pos_sim.copy()
        return dof_names

    def reset(self):
        ctrl = self.robot.get_articulation_controller()
        if ARGS.actuator == "dcmotor":
            # Isaac Lab 명시적 actuator: kp·kd 는 토크 계산에만 쓰고 PhysX 드라이브에는 0 을 넣는다
            # (actuator_base_cfg.py stiffness/damping 설명). PhysX 힘 상한은 USD 값 (= 학습 한계) 그대로.
            ctrl.set_gains(kps=np.zeros(12, dtype=np.float32), kds=np.zeros(12, dtype=np.float32))
        else:
            ctrl.set_gains(kps=np.full(12, TRAIN_STIFFNESS, dtype=np.float32),
                           kds=np.full(12, TRAIN_DAMPING, dtype=np.float32))
        ctrl.set_max_efforts(self.max_effort_sim)
        self.robot.set_world_pose(position=self.spawn_pos, orientation=self.spawn_quat)
        self.robot.set_linear_velocity(np.zeros(3, dtype=np.float32))
        self.robot.set_angular_velocity(np.zeros(3, dtype=np.float32))
        self.robot.set_joint_positions(self.default_pos_sim)
        self.robot.set_joint_velocities(np.zeros(12, dtype=np.float32))
        self.goal_idx = 0
        self.last_action = np.zeros(12, dtype=np.float32)
        self.base_command = self.initial_cmd.copy()
        self.target_sim = self.default_pos_sim.copy()

    def apply_dc_motor(self):
        """물리 스텝마다: 목표 관절 각도 → Isaac Lab DCMotor 토크 → set_joint_efforts."""
        q = self.robot.get_joint_positions()
        qd = self.robot.get_joint_velocities()
        tau = dc_motor_effort(self.target_sim, q, qd, TRAIN_STIFFNESS, TRAIN_DAMPING,
                              self.sat_sim, self.vlim_sim, self.train_effort_sim)
        self.robot.set_joint_efforts(tau.astype(np.float32))


class MultiRosIO:
    """노드 하나에 로봇별 cmd_vel 구독 · odom 발행, TF 는 한 broadcaster 로 묶어 보낸다."""

    def __init__(self, units, mode):
        rclpy.init()
        self.node = rclpy.create_node("go2_multi_bridge")
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.tf = TransformBroadcaster(self.node)
        self.odom_pubs = {}
        for u in units:
            self.odom_pubs[u.idx] = self.node.create_publisher(Odometry, f"/{u.ns}/odom", 10)
            if mode == "ros":
                self.node.create_subscription(Twist, f"/{u.ns}/cmd_vel", self._make_cb(u.holder), 10)
            self.node.create_subscription(Empty, f"/{u.ns}/reset_pose", self._make_reset_cb(u), 10)
            print(f"[ROS] {u.prim}: sub /{u.ns}/cmd_vel  pub /{u.ns}/odom  TF {u.odom_frame} → {u.base_frame}",
                  flush=True)
        print(f"[ROS] node /go2_multi_bridge mode={mode} ROS_DOMAIN_ID={os.environ.get('ROS_DOMAIN_ID', '0')} "
              f"rclpy={rclpy.__file__}", flush=True)

    @staticmethod
    def _make_reset_cb(unit):
        def cb(_msg):
            unit.reset_requested = True      # 물리 콜백에서 처리 (다음 정책 스텝)
        return cb

    @staticmethod
    def _make_cb(holder):
        def cb(msg):
            holder.on_cmd(time.monotonic(), msg.linear.x, msg.linear.y, msg.angular.z)
        return cb

    def spin(self, max_callbacks):
        for _ in range(max_callbacks):
            self.executor.spin_once(timeout_sec=0)

    def publish(self, items):
        """items: [(unit, pos, quat_wxyz, lin_vel_b, ang_vel_b)]"""
        stamp = self.node.get_clock().now().to_msg()
        tfs = []
        for u, pos, quat, lin_b, ang_b in items:
            w, x, y, z = (float(v) for v in quat)
            odom = Odometry()
            odom.header.stamp = stamp
            odom.header.frame_id = u.odom_frame
            odom.child_frame_id = u.base_frame
            p = odom.pose.pose
            p.position.x, p.position.y, p.position.z = float(pos[0]), float(pos[1]), float(pos[2])
            p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = x, y, z, w
            tw = odom.twist.twist
            tw.linear.x, tw.linear.y, tw.linear.z = (float(v) for v in lin_b)
            tw.angular.x, tw.angular.y, tw.angular.z = (float(v) for v in ang_b)
            self.odom_pubs[u.idx].publish(odom)
            tf = TransformStamped()
            tf.header.stamp = stamp
            tf.header.frame_id = u.odom_frame
            tf.child_frame_id = u.base_frame
            tf.transform.translation.x, tf.transform.translation.y = float(pos[0]), float(pos[1])
            tf.transform.translation.z = float(pos[2])
            r = tf.transform.rotation
            r.x, r.y, r.z, r.w = x, y, z, w
            tfs.append(tf)
        if tfs:
            self.tf.sendTransform(tfs)

    def close(self):
        try:
            self.executor.remove_node(self.node)
            self.node.destroy_node()
        finally:
            rclpy.try_shutdown()


def clear_spawn_debris(stage, spawn_xy, cam_xy):
    """원본처럼 밝은 조명은 줄이고, 모든 spawn (1.55 m) 과 처음 카메라 (1.35 m) 주변 잔해를 치운다."""
    removed = []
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
                tx, ty = float(t[0]), float(t[1])
                near_spawn = any(math.hypot(tx - sx, ty - sy) < 1.55 for sx, sy in spawn_xy)
                near_cam = cam_xy is not None and math.hypot(tx - cam_xy[0], ty - cam_xy[1]) < 1.35
                if near_spawn or near_cam:
                    to_remove.append(prim.GetPath())
    for rp in to_remove:
        stage.RemovePrim(rp)
        removed.append(str(rp))
    return removed


def cam_pose(pos, yaw):
    eye = np.array([pos[0] - 2.8 * math.cos(yaw), pos[1] - 2.8 * math.sin(yaw), 1.40])
    tgt = np.array([pos[0] + 1.5 * math.cos(yaw), pos[1] + 1.5 * math.sin(yaw), 0.45])
    return eye, tgt


def main():
    mode = ARGS.mode
    n = ARGS.robots
    units = [Go2Unit(i + 1, SPAWNS[i], mode, ARGS.cmd_timeout) for i in range(n)]
    gap = min_spawn_gap(SPAWNS)
    print(f"[Multi] robots={n} mode={mode} fire={'off' if ARGS.no_fire else 'on'} "
          f"headless={ARGS.headless} realtime={'off' if ARGS.no_realtime else 'on'} "
          f"spawns={[tuple(round(v, 2) for v in s) for s in SPAWNS]} min_gap={gap:.2f} m", flush=True)
    if gap < 1.0:
        print(f"[Multi] 경고: spawn 사이 거리 {gap:.2f} m < 1.0 m (Go2 길이 약 0.7 m)", flush=True)
    if ARGS.torch_threads > 0:
        torch.set_num_threads(ARGS.torch_threads)

    if ARGS.no_fire:
        carb.settings.get_settings().set("/rtx/flow/enabled", False)
    else:
        enable_extension("omni.flowusd")
        simulation_app.update()
        apply_rtx_disaster_settings()

    ctx = omni.usd.get_context()
    ctx.open_stage(HOSPITAL_USD)
    for _ in range(5):
        simulation_app.update()
    if ARGS.no_fire:
        carb.settings.get_settings().set("/rtx/flow/enabled", False)
    else:
        apply_rtx_disaster_settings()
    stage = ctx.get_stage()

    cam_i = min(max(ARGS.cam_robot, 1), n) - 1
    cam_eye0, cam_tgt0 = cam_pose(units[cam_i].spawn_pos, units[cam_i].spawn_yaw)
    removed = clear_spawn_debris(stage, [(s[0], s[1]) for s in SPAWNS],
                                 None if ARGS.headless else (float(cam_eye0[0]), float(cam_eye0[1])))
    print(f"[Multi] spawn 주변 잔해 제거 {len(removed)}개: {removed}", flush=True)

    rendering_dt = 1.0 / 50.0
    physics_dt = 1.0 / 200.0
    decimation = 4
    world = World(stage_units_in_meters=1.0, physics_dt=physics_dt, rendering_dt=rendering_dt)

    if ARGS.asset == "isaaclab":
        from isaacsim.storage.native import get_assets_root_path
        root = get_assets_root_path()
        if not root:
            raise SystemExit("Isaac Sim 에셋 서버 (get_assets_root_path) 를 찾지 못했습니다")
        go2_usd = f"{root}/Isaac/Robots/Unitree/Go2/go2.usd"
    else:
        go2_usd = GO2_URDF_USD
    print(f"[Multi] 걸음 설정: asset={ARGS.asset} ({go2_usd}) actuator={ARGS.actuator} "
          f"effort_limits={'train (DCMotor 는 항상 학습 한계)' if ARGS.actuator == 'dcmotor' else ARGS.effort_limits}",
          flush=True)
    for u in units:
        add_reference_to_stage(go2_usd, u.prim)
    for prim in stage.Traverse():
        if prim.IsA(UsdPhysics.RevoluteJoint) and any(is_own_body(str(prim.GetPath()), u.prim) for u in units):
            drv = UsdPhysics.DriveAPI.Get(prim, "angular")
            if drv:
                drv.CreateTypeAttr("force")
    for u in units:
        robot = SingleArticulation(prim_path=u.prim, name=f"go2_{u.idx}",
                                   position=u.spawn_pos, orientation=u.spawn_quat)
        world.scene.add(robot)
        u.robot = robot
    world.reset()
    for u in units:
        names = u.bind(u.robot)
        print(f"[Multi] {u.prim} DOF: {names}", flush=True)
        print(f"[Multi] {u.prim} 힘 상한(PhysX): {[round(float(v), 2) for v in u.max_effort_sim]}", flush=True)

    policy = torch.jit.load(str(POLICY_PATH), map_location="cpu")
    policy.eval()
    print(f"[Multi] 정책 1 개 로드 (N={n} 묶음 추론): {POLICY_PATH}  torch threads={torch.get_num_threads()}",
          flush=True)

    scene_query = omni.physx.get_physx_scene_query_interface()

    fire_lights, emergency_lights = [], []
    lights_root = stage.GetPrimAtPath("/World/Disaster/Lights")
    if lights_root and lights_root.IsValid():
        for idx, child in enumerate(lights_root.GetChildren()):
            inten_attr = UsdLux.SphereLight(child).GetIntensityAttr()
            if not inten_attr or not inten_attr.IsValid():
                continue
            base_val = float(inten_attr.Get() or 36000.0)
            if child.GetName().startswith("FireLight_"):
                fire_lights.append((inten_attr, base_val, idx * 1.37))
            elif child.GetName().startswith("EmergencyRed_"):
                emergency_lights.append((inten_attr, base_val, idx * 0.9))

    if not ARGS.headless:
        set_camera_view(eye=cam_eye0, target=cam_tgt0)

    ros = MultiRosIO(units, mode)
    spin_n = ARGS.spin_per_frame if ARGS.spin_per_frame > 0 else max(2, n)
    print(f"[Multi] 프레임당 spin_once {spin_n} 회", flush=True)
    trace_dir = ARGS.trace or default_trace_dir()
    for u in units:
        u.trace = TraceWriter(os.path.join(trace_dir, f"{u.ns}.csv"), flush_every=1)
    print(f"[Multi] 지나간 길 기록: {trace_dir}/robotN.csv", flush=True)

    perf_keys = ["loop", "step", "physx", "other", "cb", "state", "scan"] + \
                [f"scan_{u.idx}" for u in units] + ["policy", "apply", "act", "pub", "spin"]
    perf = PerfLog(ARGS.perf_csv or default_perf_path(), period=ARGS.perf_period, keys=perf_keys)
    print(f"[Multi] 성능 로그: {perf.path} ({ARGS.perf_period:.0f} s 마다)", flush=True)

    sim = {"time": 0.0, "physics_step": 0, "first": True}
    # PhysX 시간 측정: pre / post step 이벤트 사이 시간에서, 그 사이에 돈 우리 콜백 시간을 뺀다
    px = {"pre": None, "cb_in": 0.0, "frame_ms": 0.0, "substeps": 0}
    pc = time.perf_counter

    def on_pre(_dt):
        px["pre"], px["cb_in"] = pc(), 0.0

    def on_post(_dt):
        if px["pre"] is not None:
            px["frame_ms"] += (pc() - px["pre"] - px["cb_in"]) * 1000.0
            px["substeps"] += 1
            px["pre"] = None

    physx_iface = omni.physx.get_physx_interface()
    subs = [physx_iface.subscribe_physics_on_step_events(on_pre, True, 0),
            physx_iface.subscribe_physics_on_step_events(on_post, False, 0)]
    cb_frame = {"ms": 0.0}

    def on_physics_step(step_size):
        t_cb0 = pc()
        sim["time"] += step_size
        if sim["first"]:
            for u in units:
                u.reset()
            sim["first"] = False

        if sim["physics_step"] % decimation == 0:
            now = time.monotonic()
            # 1. 상태 읽기 (N 대)
            t = pc()
            live = []
            for u in units:
                if u.reset_requested:
                    u.reset_requested = False
                    print(f"[Multi] {u.ns} reset_pose 요청: 시작 위치로 (넘어짐으로 세지 않음)", flush=True)
                    u.holder.hold_zero(now, ARGS.reset_hold)
                    u.reset()
                    continue
                pos, quat = u.robot.get_world_pose()
                R_wb = quat_to_rot_matrix(quat)
                R_bw = R_wb.T
                lin_b = (R_bw @ u.robot.get_linear_velocity()).astype(np.float32)
                ang_b = (R_bw @ u.robot.get_angular_velocity()).astype(np.float32)
                grav = (R_bw @ np.array([0.0, 0.0, -1.0], dtype=np.float32)).astype(np.float32)
                yaw = math.atan2(float(R_wb[1, 0]), float(R_wb[0, 0]))
                if float(grav[2]) > -0.25 or float(pos[2]) < 0.05:
                    u.falls += 1
                    print(f"[Multi] {u.ns} 넘어짐 #{u.falls}: t={sim['time']:.1f}s pos=({float(pos[0]):.2f}, "
                          f"{float(pos[1]):.2f}, {float(pos[2]):.2f}) cmd=({float(u.base_command[0]):.2f}, "
                          f"{float(u.base_command[2]):.2f}) → {u.ns} 만 시작 위치로 reset, cmd 0 "
                          f"({ARGS.reset_hold:.1f}s)", flush=True)
                    u.holder.hold_zero(now, ARGS.reset_hold)
                    u.reset()
                    continue
                q = u.robot.get_joint_positions().astype(np.float32)[u.sim_to_pol]
                qd = u.robot.get_joint_velocities().astype(np.float32)[u.sim_to_pol]
                live.append((u, pos, quat, lin_b, ang_b, grav, yaw, q, qd))
            perf.add("state", (pc() - t) * 1000.0)

            if live:
                # 2. 로봇별 높이 스캔
                scans = []
                t_all = pc()
                for u, pos, _q, _l, _a, _g, yaw, _jq, _jqd in live:
                    t = pc()
                    scans.append(raycast_height_scan(scene_query, pos, yaw, u.prim))
                    perf.add(f"scan_{u.idx}", (pc() - t) * 1000.0)
                perf.add("scan", (pc() - t_all) * 1000.0)

                # 3. 명령 + 관측 (N, 235) → 한 번 추론
                obs = np.empty((len(live), OBS_DIM), dtype=np.float32)
                for k, ((u, pos, _q, lin_b, ang_b, grav, yaw, jq, jqd), scan) in enumerate(zip(live, scans)):
                    if mode == "patrol":
                        goal_xy = WAYPOINTS[u.goal_idx]
                        if float(np.linalg.norm(goal_xy - pos[:2])) < 0.85:
                            u.goal_idx = (u.goal_idx + 1) % len(WAYPOINTS)
                            goal_xy = WAYPOINTS[u.goal_idx]
                        u.base_command = compute_obstacle_avoid_command(
                            scene_query, pos, yaw, goal_xy, scan, grav, float(u.base_command[0]), u.prim)
                    else:
                        u.base_command = np.array(u.holder.get(now), dtype=np.float32)
                    obs[k] = np.concatenate([lin_b, ang_b, grav, u.base_command, jq - u.default_pos_pol, jqd,
                                             u.last_action, scan])
                t = pc()
                with torch.no_grad():
                    actions = policy(torch.from_numpy(obs)).numpy().astype(np.float32)
                perf.add("policy", (pc() - t) * 1000.0)

                # 4. 관절 목표 쓰기 (로봇별 순서 매핑)
                t = pc()
                for k, (u, *_rest) in enumerate(live):
                    a = np.clip(actions[k], -10.0, 10.0)
                    u.last_action = a
                    u.target_sim = (u.default_pos_pol + ACTION_SCALE * a)[u.pol_to_sim]
                    if ARGS.actuator == "pd":
                        u.robot.apply_action(ArticulationAction(joint_positions=u.target_sim))
                perf.add("apply", (pc() - t) * 1000.0)

                # 5. ROS 출력 + 지나간 길
                t = pc()
                ros.publish([(u, pos, quat, lin_b, ang_b) for (u, pos, quat, lin_b, ang_b, *_r) in live])
                for u, pos, _q, _l, _a, _g, yaw, _jq, _jqd in live:
                    u.trace.write(sim["time"], float(pos[0]), float(pos[1]), yaw,
                                  float(u.base_command[0]), float(u.base_command[2]))
                    u.pos, u.yaw = pos, yaw
                perf.add("pub", (pc() - t) * 1000.0)

        if ARGS.actuator == "dcmotor":
            t = pc()
            for u in units:
                u.apply_dc_motor()
            perf.add("act", (pc() - t) * 1000.0)

        sim["physics_step"] += 1
        dt_cb = pc() - t_cb0
        cb_frame["ms"] += dt_cb * 1000.0
        if px["pre"] is not None:
            px["cb_in"] += dt_cb

    world.add_physics_callback("go2_multi_bridge", on_physics_step)
    world.play()

    stop = {"sig": None}

    def on_signal(signum, _frame):
        stop["sig"] = signum

    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)

    render_frame = 0
    rt_base, rt_frames = time.monotonic(), 0
    cam_eye, cam_target = cam_eye0.copy(), cam_tgt0.copy()
    t0 = time.monotonic()
    reset_needed = False
    substep_warned = False
    try:
        while simulation_app.is_running() and stop["sig"] is None:
            t_loop = pc()
            px["frame_ms"], px["substeps"], cb_frame["ms"] = 0.0, 0, 0.0
            t = pc()
            world.step(render=True)
            step_ms = (pc() - t) * 1000.0
            perf.add("step", step_ms)
            perf.add("physx", px["frame_ms"])
            perf.add("cb", cb_frame["ms"])
            perf.add("other", step_ms - px["frame_ms"] - cb_frame["ms"])
            if px["substeps"] not in (0, decimation) and not substep_warned:
                print(f"[Multi] 참고: 이 프레임 물리 스텝 {px['substeps']} 회 (기대 {decimation})", flush=True)
                substep_warned = True
            render_frame += 1
            t = pc()
            ros.spin(spin_n)
            perf.add("spin", (pc() - t) * 1000.0)

            if world.is_stopped():
                reset_needed = True
            elif world.is_playing() and reset_needed:
                world.reset()
                sim["first"] = True
                reset_needed = False

            if not ARGS.headless and not ARGS.no_follow_cam and render_frame % 2 == 0:
                cu = units[cam_i]
                eye, tgt = cam_pose(cu.pos, cu.yaw)
                cam_eye += 0.12 * (eye - cam_eye)
                cam_target += 0.12 * (tgt - cam_target)
                set_camera_view(eye=cam_eye, target=cam_target)

            if render_frame % 3 == 0 and (fire_lights or emergency_lights):
                tl = time.monotonic() - t0
                for attr, base, phase in fire_lights:
                    attr.Set(base * (1.0 + 0.22 * math.sin(7.0 * tl + phase) + 0.12 * math.sin(14.3 * tl + phase * 1.9)))
                for attr, base, phase in emergency_lights:
                    attr.Set(base * (0.20 + 0.80 * (0.5 + 0.5 * math.sin(4.0 * tl + phase))))

            perf.add("loop", (pc() - t_loop) * 1000.0)
            extra = {"robots": n, "fire": int(not ARGS.no_fire), "headless": int(ARGS.headless),
                     "realtime": int(not ARGS.no_realtime)}
            for u in units:
                extra[f"falls_{u.idx}"] = u.falls
                extra[f"cmd_rx_{u.idx}"] = u.holder.count
            row = perf.maybe_flush(time.monotonic(), sim["time"], extra)
            if row is not None:
                where = " ".join(f"{u.ns}=({float(u.pos[0]):.2f},{float(u.pos[1]):.2f}) "
                                 f"cmd={float(u.base_command[0]):.2f}/{float(u.base_command[2]):.2f} "
                                 f"rx={u.holder.count} falls={u.falls}" for u in units)
                print(f"[Perf] {format_perf(row, perf_keys)}", flush=True)
                print(f"[Perf] {where}", flush=True)

            # 실시간 맞추기 (원본과 같음): world.step 한 번 = 0.02 s. 벽시계보다 앞서면 기다린다
            rt_frames += 1
            if not ARGS.no_realtime:
                ahead = rt_base + rt_frames * rendering_dt - time.monotonic()
                if ahead > 0:
                    time.sleep(ahead)
                elif ahead < -0.2:
                    rt_base, rt_frames = time.monotonic(), 0
    except KeyboardInterrupt:
        pass
    finally:
        if stop["sig"] is not None:
            print(f"[Multi] 신호 {signal.Signals(stop['sig']).name} 받음: 종료합니다", flush=True)
        perf.close()
        for u in units:
            u.trace.close()
            print(f"[Multi] 종료 {u.ns}: 지나간 길 {u.trace.rows}줄 → {u.trace.path}, 넘어짐 {u.falls}회", flush=True)
        print(f"[Multi] 성능 로그 {perf.rows}줄 → {perf.path}", flush=True)
        subs.clear()
        ros.close()
        simulation_app.close()


if __name__ == "__main__":
    main()
