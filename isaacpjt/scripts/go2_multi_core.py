"""run_go2_multi_bridge.py 의 Isaac · ROS 없는 부분 (순수 파이썬, Python 3.11 / 3.12 모두).

- parse_spawns: "--spawns x,y,yaw;x,y,yaw" → [(x, y, yaw), ...]
- robot_prim / robot_ns / frame_name: 로봇 i (1부터) 의 prim 경로 · ROS namespace · TF frame 이름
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


def robot_prim(i):
    return f"{PRIM_ROOT}{i}"


def robot_ns(i, prefix="robot"):
    return f"{prefix}{i}"


def frame_name(template, ns):
    """'{ns}/odom' → 'robot1/odom'. 접두사 없이 쓰려면 template 'odom'."""
    return str(template).format(ns=ns)


def is_own_body(collision_path, own_prim):
    """collision 경로가 own_prim 자신 또는 그 아래인가.

    "/World/Go2" 같은 접두사 비교는 /World/Go2_1 · /World/Go2_2 를 모두 무시하고,
    단순 startswith("/World/Go2_1") 은 /World/Go2_10 까지 무시하므로 '/' 경계까지 비교한다.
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
