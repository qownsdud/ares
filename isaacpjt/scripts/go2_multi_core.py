"""run_go2_multi_bridge.py 의 Isaac · ROS 없는 부분 (순수 파이썬, Python 3.11 / 3.12 모두).

- parse_spawns: "--spawns x,y,yaw;x,y,yaw" → [(x, y, yaw), ...]
- parse_names / robot_prim / frame_name: 로봇 이름 (scout, support) · prim 경로 · TF frame 이름
- 가상 2D 라이다: lidar_angles, LidarSchedule (로봇마다 다른 프레임에 나눠 쏘기), finish_range
- sim_stamp: 시뮬레이션 시간 [s] → (sec, nanosec)
- FollowCamSmoother: 추적 카메라 (몸 뒤 · 위) 를 위치 · yaw 지수 평활로 따라가기
- spawn_poses_yaml: 출발 pose 기록 (~/ares_logs/spawn_poses.yaml)
- is_own_body: 레이가 맞은 collision 경로가 "그 로봇 자신" 인지 (다른 로봇은 장애물)
- PerfLog: 구간별 시간 (ms) 을 모아 주기마다 평균 · 최대를 한 줄로 (CSV + 화면)
테스트: isaacpjt/scripts/tests/test_go2_multi_core.py (시스템 python3 -m pytest)
"""
import csv
import math
import os
import time

from go2_bridge_core import parse_spawn

DEFAULT_SPAWNS = "-4.8,4.0,0.0;-2.0,4.0,0.0"
DEFAULT_NAMES = "scout,support"      # 팀 아키텍처: 1번 = scout (정찰), 2번 = support (지원)
PRIM_ROOT = "/World/Go2_"
DEFAULT_ODOM_FRAME = "{ns}/odom"
DEFAULT_BASE_FRAME = "{ns}/base_link"


def parse_spawns(text, n):
    """세미콜론으로 나눈 spawn 목록에서 앞의 n 개. 모자라면 ValueError."""
    items = [s for s in (p.strip() for p in str(text).split(";")) if s]
    if len(items) < n:
        raise ValueError(f"--spawns 에 로봇 {n} 대 분량이 없습니다 ({len(items)}개): {text!r}")
    return [parse_spawn(s) for s in items[:n]]


def min_spawn_gap(spawns):
    """spawn 들 사이 최소 거리 [m] (1 대면 inf)."""
    best = math.inf
    for i in range(len(spawns)):
        for j in range(i + 1, len(spawns)):
            best = min(best, math.hypot(spawns[i][0] - spawns[j][0], spawns[i][1] - spawns[j][1]))
    return best


def parse_names(text, n=None):
    """"scout,support" → ['scout', 'support']. n 을 주면 앞의 n 개 (모자라면 ValueError).

    ROS namespace · USD prim 이름으로 그대로 쓰므로 영문 소문자로 시작, 소문자 · 숫자 · '_' 만, 중복 금지.
    """
    names = [p.strip() for p in str(text).split(",") if p.strip()]
    for nm in names:
        if not (nm[0].isalpha() and nm[0].islower() and all(c.islower() or c.isdigit() or c == "_" for c in nm)):
            raise ValueError(f"로봇 이름은 영문 소문자로 시작하고 소문자 · 숫자 · '_' 만: {nm!r}")
    if len(set(names)) != len(names):
        raise ValueError(f"로봇 이름이 겹칩니다: {text!r}")
    if n is not None:
        if len(names) < n:
            raise ValueError(f"--names 에 로봇 {n} 대 분량이 없습니다 ({len(names)}개): {text!r}")
        names = names[:n]
    return names


def robot_prim(name):
    """'scout' → '/World/Go2_scout'."""
    return f"{PRIM_ROOT}{name}"


def frame_name(template, ns):
    """'{ns}/odom' → 'scout/odom'. 접두사 없이 쓰려면 template 'odom'."""
    return str(template).format(ns=ns)


def is_own_body(collision_path, own_prim):
    """collision 경로가 own_prim 자신 또는 그 아래인가.

    "/World/Go2" 같은 접두사 비교는 /World/Go2_scout · /World/Go2_support 를 모두 무시하고,
    단순 startswith("/World/Go2_s") 같은 비교도 다른 로봇을 무시하므로 '/' 경계까지 비교한다.
    """
    p = str(collision_path or "")
    return p == own_prim or p.startswith(own_prim + "/")


def default_perf_path(log_dir="~/ares_logs", now=None):
    stamp = time.strftime("%Y%m%d_%H%M%S", time.localtime(now))
    return os.path.join(os.path.expanduser(log_dir), f"multi_perf_{stamp}.csv")


def default_trace_dir(log_dir="~/ares_logs", now=None):
    stamp = time.strftime("%Y%m%d_%H%M%S", time.localtime(now))
    return os.path.join(os.path.expanduser(log_dir), f"multi_trace_{stamp}")


class PerfLog:
    """구간별 시간을 모아 period 초 (벽시계) 마다 한 줄로 낸다.

    add(key, ms) 로 값을 쌓고, maybe_flush(now, sim_time, extra) 가 주기가 됐으면
    {key}_mean_ms / {key}_max_ms 와 rtf (시뮬레이션 시간 / 벽시계 시간) 를 CSV 에 쓰고 dict 를 돌려준다.
    열은 처음 flush 때의 key 로 정한다 (keys 를 주면 그 순서로 고정).
    """

    def __init__(self, path, period=10.0, keys=None):
        self.path = path
        self.period = float(period)
        self.keys = list(keys) if keys else None
        self._acc = {}
        self._t0 = None
        self._sim0 = 0.0
        self._f = None
        self._w = None
        self.rows = 0
        if path:
            os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)

    def add(self, key, ms):
        a = self._acc.get(key)
        if a is None:
            self._acc[key] = [ms, ms, 1]
        else:
            a[0] += ms
            a[1] = max(a[1], ms)
            a[2] += 1

    def start(self, now, sim_time):
        self._t0, self._sim0 = now, sim_time
        self._acc = {}

    def maybe_flush(self, now, sim_time, extra=None):
        if self._t0 is None:
            self.start(now, sim_time)
            return None
        wall = now - self._t0
        if wall < self.period:
            return None
        row = {"wall_s": round(wall, 2), "sim_s": round(sim_time - self._sim0, 3),
               "rtf": round((sim_time - self._sim0) / wall, 3) if wall > 0 else 0.0}
        if extra:
            row.update(extra)
        keys = self.keys or sorted(self._acc)
        for k in keys:
            s, mx, n = self._acc.get(k, (0.0, 0.0, 0))
            row[f"{k}_mean_ms"] = round(s / n, 3) if n else ""
            row[f"{k}_max_ms"] = round(mx, 3) if n else ""
            row[f"{k}_n"] = n
        self._write(row)
        self.start(now, sim_time)
        return row

    def _write(self, row):
        if not self.path:
            return
        if self._f is None:
            self._f = open(self.path, "w", newline="", encoding="utf-8")
            self._w = csv.DictWriter(self._f, fieldnames=list(row.keys()), extrasaction="ignore")
            self._w.writeheader()
        self._w.writerow(row)
        self._f.flush()
        self.rows += 1

    def close(self):
        if self._f is not None and not self._f.closed:
            self._f.close()


def format_perf(row, keys):
    """화면용 한 줄: rtf 와 각 구간 평균 (최대) ms."""
    parts = [f"rtf={row['rtf']:.2f}"]
    for k in keys:
        m = row.get(f"{k}_mean_ms")
        if m == "" or m is None:
            continue
        parts.append(f"{k}={m:.2f}({row[f'{k}_max_ms']:.1f})")
    return " ".join(parts)


# ---------------------------------------------------------------------------------------------
# 걸음 품질 비교용: 모터 한계 · DC 모터 토크 (rough_2026/env.yaml scene.robot.actuators.base_legs)
# ---------------------------------------------------------------------------------------------
# 학습 설정 (Isaac Lab UNITREE_GO2_CFG 와 같다): DCMotor, stiffness 25, damping 0.5
TRAIN_EFFORT_LIMIT = {"hip": 23.7, "thigh": 23.7, "calf": 45.43}       # actuator_effort_limit [N·m]
TRAIN_SATURATION_EFFORT = {"hip": 23.7, "thigh": 23.7, "calf": 45.43}  # saturation_effort (stall torque) [N·m]
TRAIN_VELOCITY_LIMIT = {"hip": 30.1, "thigh": 30.1, "calf": 15.7}      # actuator_velocity_limit [rad/s]
TRAIN_STIFFNESS = 25.0
TRAIN_DAMPING = 0.5
ORIGINAL_EFFORT = 35.0        # run_go2_hospital_disaster.py · 한 대 브리지가 쓰는 값 (모든 관절)


def joint_kind(name):
    """'FL_calf_joint' → 'calf'."""
    for k in ("hip", "thigh", "calf"):
        if f"_{k}_" in name or name.endswith(f"_{k}"):
            return k
    raise ValueError(f"Go2 관절 이름이 아닙니다: {name!r}")


def per_joint(table, names):
    """관절 이름 순서대로 표의 값 리스트."""
    return [float(table[joint_kind(n)]) for n in names]


def dc_motor_clip(effort, joint_vel, saturation_effort, velocity_limit, effort_limit):
    """Isaac Lab DCMotor 의 토크-속도 곡선 자르기 (numpy / 스칼라 모두).

    출처: isaac-sim/IsaacLab source/isaaclab/isaaclab/actuators/actuator_kernels.py dc_motor_clip
          (~/IsaacLab 커밋 0926c5c04, 2026-12-10) 와 actuator_pd.py DCMotor.__init__ 의 _vel_at_effort_lim.
        vel_at_effort_lim = velocity_limit * (1 + effort_limit / saturation_effort)
        vel        = clip(joint_vel, -vel_at_effort_lim, vel_at_effort_lim)
        max_effort = min(saturation_effort * ( 1 - vel / velocity_limit),  effort_limit)
        min_effort = max(saturation_effort * (-1 - vel / velocity_limit), -effort_limit)
        applied    = clip(effort, min_effort, max_effort)
    """
    import numpy as np
    sat = np.asarray(saturation_effort, dtype=np.float64)
    vlim = np.asarray(velocity_limit, dtype=np.float64)
    elim = np.asarray(effort_limit, dtype=np.float64)
    vel_at = vlim * (1.0 + elim / sat)
    vel = np.clip(np.asarray(joint_vel, dtype=np.float64), -vel_at, vel_at)
    max_e = np.minimum(sat * (1.0 - vel / vlim), elim)
    min_e = np.maximum(sat * (-1.0 - vel / vlim), -elim)
    return np.minimum(np.maximum(np.asarray(effort, dtype=np.float64), min_e), max_e)


def dc_motor_effort(q_target, q, qd, stiffness, damping, saturation_effort, velocity_limit, effort_limit):
    """Isaac Lab IdealPDActuator.compute (목표 속도 0, 피드포워드 0) + DCMotor 자르기.

    출처: IsaacLab actuator_pd.py IdealPDActuator.compute
        computed = stiffness * (q_des - q) + damping * (qd_des - qd) + tau_ff
    """
    import numpy as np
    computed = stiffness * (np.asarray(q_target) - np.asarray(q)) + damping * (0.0 - np.asarray(qd))
    return dc_motor_clip(computed, qd, saturation_effort, velocity_limit, effort_limit)


# ---------------------------------------------------------------------------------------------
# 가상 2D 라이다 (SLAM · 코스트맵용, sensor_msgs/LaserScan)
# ---------------------------------------------------------------------------------------------
LIDAR_SAMPLES = 360           # 360°, 1° 간격
LIDAR_RANGE_MIN = 0.1
LIDAR_RANGE_MAX = 12.0
LIDAR_RATE_HZ = 10.0
LIDAR_DEFAULT_HEIGHT = 0.30   # 바닥 기준 [m]
BASE_NOMINAL_HEIGHT = 0.32    # DCMotor 로 서 있을 때 몸통 (base_link) 높이 평균 (gait_check z_mean 0.27~0.35)


def lidar_angles(n=LIDAR_SAMPLES):
    """LaserScan 각도 [rad]: angle_min = -π, 증분 2π/n, n 개 (마지막 = π - 증분). (angles, min, max, inc)"""
    inc = 2.0 * math.pi / n
    angles = [-math.pi + i * inc for i in range(n)]
    return angles, angles[0], angles[-1], inc


def finish_range(dist, range_min=LIDAR_RANGE_MIN, range_max=LIDAR_RANGE_MAX):
    """레이 결과 → LaserScan 값 (REP 117): 맞지 않음 = +inf, range_min 보다 가까움 = -inf."""
    if dist is None or dist > range_max:
        return math.inf
    if dist < range_min:
        return -math.inf
    return float(dist)


class LidarSchedule:
    """정책 스텝 (50 Hz) 중 어느 스텝에 어느 로봇이 스캔할지. 10 Hz 면 5 스텝마다 한 번,
    로봇마다 다른 스텝에 쏴서 한 프레임에 레이캐스트가 몰리지 않게 한다 (scout 0, support 2, ...)."""

    def __init__(self, n_robots, step_hz=50.0, rate_hz=LIDAR_RATE_HZ):
        self.period = max(1, int(round(step_hz / rate_hz)))
        self.offsets = [(k * self.period) // max(1, n_robots) for k in range(n_robots)]

    def due(self, step, k):
        return step % self.period == self.offsets[k]


def sim_stamp(t):
    """시뮬레이션 시간 [s] → (sec, nanosec) (builtin_interfaces/Time)."""
    t = max(0.0, float(t))
    sec = int(math.floor(t))
    nsec = int(round((t - sec) * 1e9))
    if nsec >= 1_000_000_000:
        sec, nsec = sec + 1, nsec - 1_000_000_000
    return sec, nsec


# ---------------------------------------------------------------------------------------------
# 로봇별 3인칭 추적 카메라 (--follow-cams)
# ---------------------------------------------------------------------------------------------
def wrap_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


class FollowCamSmoother:
    """몸통에 붙이면 걸음 때문에 흔들리므로, 로봇 위치 (x, y) 와 yaw 만 지수 평활해서 따라간다.

    alpha = 1 - exp(-dt / tau). 카메라: 평활한 위치에서 yaw 반대쪽 back m, 바닥 위 up m, 로봇 (look_z) 을 본다.
    """

    def __init__(self, x, y, yaw, back=1.5, up=0.8, look_z=0.3, tau=0.35):
        self.x, self.y, self.yaw = float(x), float(y), float(yaw)
        self.back, self.up, self.look_z, self.tau = float(back), float(up), float(look_z), float(tau)

    def update(self, x, y, yaw, dt):
        a = 1.0 - math.exp(-max(0.0, dt) / self.tau) if self.tau > 0 else 1.0
        self.x += a * (float(x) - self.x)
        self.y += a * (float(y) - self.y)
        self.yaw = wrap_angle(self.yaw + a * wrap_angle(float(yaw) - self.yaw))
        return self.pose()

    def pose(self):
        """(eye, target) 각 (x, y, z)."""
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        eye = (self.x - self.back * c, self.y - self.back * s, self.up)
        return eye, (self.x, self.y, self.look_z)


def parse_res(text):
    """'640x360' → (640, 360)."""
    w, _, h = str(text).lower().partition("x")
    w, h = int(w), int(h)
    if w < 16 or h < 16:
        raise ValueError(f"해상도가 너무 작습니다: {text!r}")
    return w, h


def spawn_poses_yaml(robots, stamp_text=""):
    """robots: [{'name', 'x', 'y', 'yaw', 'prim', 'odom_frame', 'base_frame', 'lidar_frame'}] → YAML 문자열.
    좌표는 Isaac world (= map = <ns>/odom, localization:=static 의 항등 TF)."""
    lines = ["# run_go2_multi_bridge.py 가 실행할 때마다 쓴다. 좌표 = Isaac world = map (localization:=static)",
             f"# {stamp_text}".rstrip(), "frame_id: map", "robots:"]
    for r in robots:
        lines.append(f"  {r['name']}:")
        for k in ("x", "y", "yaw"):
            lines.append(f"    {k}: {float(r[k]):.4f}")
        lines.append(f"    yaw_deg: {math.degrees(float(r['yaw'])):.2f}")
        for k in ("prim", "odom_frame", "base_frame", "lidar_frame"):
            if k in r:
                lines.append(f"    {k}: {r[k]}")
    return "\n".join(lines) + "\n"


DEFAULT_FOOT_FRICTION = 1.0          # 마찰 옵션이 없을 때 발 마찰 (정지 = 운동)
TRAIN_FOOT_FRICTION = (0.8, 0.6)     # 학습: 로봇 0.8/0.6 x 지형 1.0 (multiply)


def resolve_friction(friction, match_train):
    """--friction / --match-train-friction → {'label', 'static', 'dynamic'} (static None = 적용 안 함).

    예전에는 --friction 기본값 1.0 이 항상 먼저 걸려 (if friction > 0 … elif match_train) --match-train-friction 이
    무시됐다. 이제 --friction 은 준 경우에만 값이 있고 (None = 안 줌), 둘을 같이 주면 오류.
    """
    if match_train:
        if friction is not None:
            raise ValueError("--friction 과 --match-train-friction 은 함께 쓸 수 없습니다")
        return {"label": "train", "static": TRAIN_FOOT_FRICTION[0], "dynamic": TRAIN_FOOT_FRICTION[1]}
    if friction is None:
        return {"label": "default", "static": DEFAULT_FOOT_FRICTION, "dynamic": DEFAULT_FOOT_FRICTION}
    if friction <= 0.0:
        return {"label": "scene", "static": None, "dynamic": None}
    return {"label": "custom", "static": float(friction), "dynamic": float(friction)}


def control_loop_due(physics_step, decimation=4):
    """물리 스텝 번호 (0 부터) 에서 정책을 부를 차례인지."""
    return physics_step % decimation == 0


class StandStillGate:
    """정지 명령(cmd=0)일 때 RL 정책 출력을 0으로 감쇠해 기본 직립 자세를 유지한다.

    - cmd가 들어오면 wake_s 동안 blend를 0 -> 1로 올려 부드럽게 보행을 시작한다.
    - cmd가 0이 되면 몸체 속도가 임계값 이하로 hold_delay_s 동안 유지되거나,
      최대 settle_timeout_s가 지나면 sleep_s 동안 blend를 1 -> 0으로 내려 기본 자세로 고정한다.
    - 초기 스폰 직후(cmd=0)는 blend=0으로 시작해 착지 직후부터 다리가 벌어지지 않게 한다.
    """

    def __init__(self, cmd_eps=0.02, vel_eps=0.12, yaw_vel_eps=0.25,
                 wake_s=0.15, sleep_s=0.30, hold_delay_s=0.15, settle_timeout_s=1.5):
        self.cmd_eps = float(cmd_eps)
        self.vel_eps = float(vel_eps)
        self.yaw_vel_eps = float(yaw_vel_eps)
        self.wake_s = float(wake_s)
        self.sleep_s = float(sleep_s)
        self.hold_delay_s = float(hold_delay_s)
        self.settle_timeout_s = float(settle_timeout_s)
        self.blend = 0.0
        self.zero_elapsed = 0.0
        self.still_elapsed = 0.0

    def reset(self):
        self.blend = 0.0
        self.zero_elapsed = 0.0
        self.still_elapsed = 0.0

    def update(self, cmd, lin_vel_b, ang_vel_b, dt):
        dt = max(0.0, float(dt))
        active = (abs(float(cmd[0])) > self.cmd_eps
                  or abs(float(cmd[1])) > self.cmd_eps
                  or abs(float(cmd[2])) > self.cmd_eps)
        if active:
            self.zero_elapsed = 0.0
            self.still_elapsed = 0.0
            step = (dt / self.wake_s) if self.wake_s > 0.0 else 1.0
            self.blend = min(1.0, self.blend + step)
            return self.blend

        self.zero_elapsed += dt
        speed = math.hypot(float(lin_vel_b[0]), float(lin_vel_b[1]))
        yaw_rate = abs(float(ang_vel_b[2]))
        if speed <= self.vel_eps and yaw_rate <= self.yaw_vel_eps:
            self.still_elapsed += dt
        else:
            self.still_elapsed = 0.0

        if self.still_elapsed >= self.hold_delay_s or self.zero_elapsed >= self.settle_timeout_s:
            step = (dt / self.sleep_s) if self.sleep_s > 0.0 else 1.0
            self.blend = max(0.0, self.blend - step)
        return self.blend


# ---------------------------------------------------------------------------------------------
# 넘어진 자리에서 다시 세우기 (--fall-reset inplace)
# ---------------------------------------------------------------------------------------------
INPLACE_STAND_Z = 0.40        # 발밑에서 가장 높은 바닥 + 이 높이에 몸통을 놓는다 (서 있는 높이 약 0.32~0.36 보다 조금 위)
INPLACE_MAX_STEP = 0.20       # 발밑 바닥 높이 차이가 이보다 크면 세울 수 없는 자리 [m]
INPLACE_TRAIL_STEP, INPLACE_TRAIL_LEN = 0.25, 12     # 되짚어 볼 지나온 자리: 0.25 m 간격, 최대 12 개 (약 3 m)


def pick_stand_pose(fall_xy_yaw, trail, probe):
    """다시 세울 자리: 넘어진 자리 → 최근 지나온 자리 (가까운 과거부터) 중 처음으로 비어 있는 곳.

    probe(x, y, yaw) → (발밑 바닥 최저, 최고, 몸 자리에 다른 물체가 있는가)
    반환: ((x, y, z, yaw), 몇 번째 후보) 또는 (None, -1) (모두 막힘 → 호출자가 시작 위치로)
    """
    for i, (x, y, yaw) in enumerate([tuple(fall_xy_yaw)] + [tuple(p) for p in reversed(list(trail))]):
        lo, hi, blocked = probe(x, y, yaw)
        if not blocked and hi - lo <= INPLACE_MAX_STEP:
            return (float(x), float(y), float(hi) + INPLACE_STAND_Z, float(yaw)), i
    return None, -1
