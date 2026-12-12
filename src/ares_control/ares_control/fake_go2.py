"""가짜 Go2 운동 모델 (ROS 없이 테스트 가능한 순수 파이썬).

tools/sim_follow.py 와 같은 모델: 명령 속도를 1차 지연(tau)으로 따라가는 unicycle.
    v_act += (v_cmd - v_act) * dt / tau
    x += (vx cos(yaw) - vy sin(yaw)) dt,  y += (vx sin(yaw) + vy cos(yaw)) dt,  yaw += wz dt
cmd_timeout 초 넘게 명령이 없으면 명령을 0 으로 본다 (지연을 거쳐 멈춘다).
"""
import math
from dataclasses import dataclass


def wrap_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


@dataclass
class FakeGo2Params:
    tau: float = 0.3            # 명령 속도를 따라가는 시간 상수 [s]
    cmd_timeout: float = 0.5    # 이 시간 넘게 cmd_vel 이 없으면 정지 [s]


class FakeGo2:
    def __init__(self, x=0.0, y=0.0, yaw=0.0, params=None):
        self.p = params or FakeGo2Params()
        self.x, self.y, self.yaw = float(x), float(y), wrap_angle(float(yaw))
        self.vx = self.vy = self.wz = 0.0           # 실제 속도 (몸 기준)
        self.cmd = (0.0, 0.0, 0.0)                  # 마지막 명령 (vx, vy, wz)
        self.last_cmd_t = None

    def set_cmd(self, t, vx, vy, wz):
        vals = (float(vx), float(vy), float(wz))
        self.cmd = vals if all(math.isfinite(v) for v in vals) else (0.0, 0.0, 0.0)
        self.last_cmd_t = t

    def cmd_active(self, t):
        return self.last_cmd_t is not None and t - self.last_cmd_t <= self.p.cmd_timeout

    def step(self, t, dt):
        """시각 t 에서 dt 만큼 진행. 반환: (x, y, yaw)."""
        if dt <= 0:
            return self.x, self.y, self.yaw
        tvx, tvy, twz = self.cmd if self.cmd_active(t) else (0.0, 0.0, 0.0)
        a = min(1.0, dt / self.p.tau) if self.p.tau > 0 else 1.0
        self.vx += (tvx - self.vx) * a
        self.vy += (tvy - self.vy) * a
        self.wz += (twz - self.wz) * a
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        self.x += (self.vx * c - self.vy * s) * dt
        self.y += (self.vx * s + self.vy * c) * dt
        self.yaw = wrap_angle(self.yaw + self.wz * dt)
        return self.x, self.y, self.yaw
