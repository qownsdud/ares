"""go2_bridge 안에서 쓰는 속도 명령 처리 (ROS 없이 테스트 가능).

ROS에서 받은 cmd_vel을 RL 정책의 '속도 명령 칸'에 넣기 전에
  1) 학습 범위로 제한하고
  2) 갑자기 바뀌지 않게 부드럽게 하고
  3) 명령이 끊기면 멈추게 한다.

Isaac 스크립트에서는 물리 스텝(또는 정책 스텝)마다 step()을 불러
나온 [vx, vy, wz]를 정책 관측값의 속도 명령 칸에 넣으면 된다.
"""
from dataclasses import dataclass, field


@dataclass
class CommandLimits:
    # 정책 학습 범위. 반드시 env.yaml의 commands 범위와 맞출 것 (확인 필요)
    vx: tuple = (-1.0, 1.0)
    vy: tuple = (-0.5, 0.5)
    wz: tuple = (-1.0, 1.0)
    max_lin_acc: float = 1.0        # 선속도 변화 제한 [m/s^2]
    max_ang_acc: float = 2.0        # 각속도 변화 제한 [rad/s^2]
    timeout: float = 0.5            # 이 시간 동안 명령 없으면 정지 [s]


def _clamp(v, lim):
    return max(lim[0], min(lim[1], v))


def _rate_limit(current, target, max_delta):
    return current + max(-max_delta, min(max_delta, target - current))


@dataclass
class CommandFilter:
    limits: CommandLimits = field(default_factory=CommandLimits)
    _target: list = field(default_factory=lambda: [0.0, 0.0, 0.0])
    _out: list = field(default_factory=lambda: [0.0, 0.0, 0.0])
    _last_msg_time: float | None = None

    def on_cmd_vel(self, now, vx, vy, wz):
        """ROS 콜백에서 호출: 새 명령 저장 (바로 쓰지 않고 step에서 반영)."""
        L = self.limits
        self._target = [_clamp(vx, L.vx), _clamp(vy, L.vy), _clamp(wz, L.wz)]
        self._last_msg_time = now

    def is_timed_out(self, now):
        return self._last_msg_time is None or (now - self._last_msg_time) > self.limits.timeout

    def step(self, now, dt):
        """정책 스텝마다 호출: 정책에 넣을 [vx, vy, wz]를 돌려준다."""
        L = self.limits
        target = [0.0, 0.0, 0.0] if self.is_timed_out(now) else self._target
        self._out = [
            _rate_limit(self._out[0], target[0], L.max_lin_acc * dt),
            _rate_limit(self._out[1], target[1], L.max_lin_acc * dt),
            _rate_limit(self._out[2], target[2], L.max_ang_acc * dt),
        ]
        return list(self._out)
