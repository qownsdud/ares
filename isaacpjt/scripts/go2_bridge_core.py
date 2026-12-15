"""run_go2_ros_bridge.py 의 Isaac · ROS 없는 부분 (순수 파이썬, Python 3.11 / 3.12 모두).

- CmdVelHolder: cmd_vel 을 ±limit 로 자르고, timeout 넘게 새 명령이 없으면 0. 넘어짐 뒤 잠시 0 유지.
- parse_spawn: "--spawn x,y,yaw" 파싱
- TraceWriter: (t, x, y, yaw, vx_cmd, wz_cmd) CSV 기록
테스트: isaacpjt/scripts/tests/test_go2_bridge_core.py (시스템 python3 -m pytest)
"""
import csv
import math
import os
import time

# 정책 학습 명령 범위 (rough_2026/env.yaml commands.base_velocity.ranges): vx, vy, wz 모두 ±1.0
CMD_LIMIT = 1.0
CMD_TIMEOUT_S = 0.5
TRACE_FIELDS = ("t", "x", "y", "yaw", "vx_cmd", "wz_cmd")


def clamp(v, lim):
    v = float(v)
    if not math.isfinite(v):
        return 0.0
    return max(-lim, min(lim, v))


class CmdVelHolder:
    """/cmd_vel 최신값. 시각은 호출자가 준다 (time.monotonic 등, 초)."""

    def __init__(self, limit=CMD_LIMIT, timeout=CMD_TIMEOUT_S):
        self.limit = float(limit)
        self.timeout = float(timeout)
        self.cmd = (0.0, 0.0, 0.0)
        self.last_rx = None
        self.hold_until = -math.inf      # 이 시각까지는 명령을 무시하고 0 (넘어짐 뒤 안정화)
        self.count = 0

    def on_cmd(self, now, vx, vy, wz):
        self.cmd = (clamp(vx, self.limit), clamp(vy, self.limit), clamp(wz, self.limit))
        self.last_rx = now
        self.count += 1

    def active(self, now):
        return self.last_rx is not None and now - self.last_rx <= self.timeout

    def hold_zero(self, now, seconds):
        """명령을 0 으로 만들고 seconds 동안 새 명령도 무시한다."""
        self.cmd = (0.0, 0.0, 0.0)
        self.last_rx = None
        self.hold_until = now + max(0.0, float(seconds))

    def get(self, now):
        """정책에 넣을 [vx, vy, wz]."""
        if now < self.hold_until or not self.active(now):
            return (0.0, 0.0, 0.0)
        return self.cmd


def parse_spawn(text):
    """"x,y,yaw" (yaw 는 rad) → (x, y, yaw). 공백 허용."""
    parts = [p.strip() for p in str(text).split(",")]
    if len(parts) != 3:
        raise ValueError(f"--spawn 은 x,y,yaw 세 값이어야 합니다: {text!r}")
    vals = tuple(float(p) for p in parts)
    if not all(math.isfinite(v) for v in vals):
        raise ValueError(f"--spawn 값이 숫자가 아닙니다: {text!r}")
    return vals


def default_trace_path(log_dir="~/ares_logs", now=None):
    stamp = time.strftime("%Y%m%d_%H%M%S", time.localtime(now))
    return os.path.join(os.path.expanduser(log_dir), f"bridge_trace_{stamp}.csv")


class TraceWriter:
    """로봇이 지나간 길 CSV. min_interval 초마다 한 줄 (기본 0.02 = 50 Hz 정책 스텝마다)."""

    def __init__(self, path, min_interval=0.0, flush_every=50):
        self.path = path
        os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
        self._f = open(path, "w", newline="", encoding="utf-8")
        self._w = csv.writer(self._f)
        self._w.writerow(TRACE_FIELDS)
        self.min_interval = float(min_interval)
        self.flush_every = int(flush_every)
        self._last_t = -math.inf
        self.rows = 0

    def write(self, t, x, y, yaw, vx_cmd, wz_cmd):
        if t - self._last_t < self.min_interval:
            return False
        self._last_t = t
        self._w.writerow([f"{t:.3f}", f"{x:.4f}", f"{y:.4f}", f"{yaw:.4f}", f"{vx_cmd:.3f}", f"{wz_cmd:.3f}"])
        self.rows += 1
        if self.rows % self.flush_every == 0:
            self._f.flush()
        return True

    def close(self):
        if not self._f.closed:
            self._f.flush()
            self._f.close()


def read_trace(path):
    """TraceWriter 가 쓴 CSV → dict(list) (plot_trace.py 와 테스트용)."""
    cols = {k: [] for k in TRACE_FIELDS}
    with open(path, newline="", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            for k in TRACE_FIELDS:
                cols[k].append(float(row[k]))
    return cols
