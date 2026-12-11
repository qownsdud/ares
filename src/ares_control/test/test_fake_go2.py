import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from ares_control.fake_go2 import FakeGo2, FakeGo2Params, wrap_angle
from ares_control.pure_pursuit import PurePursuit

DT = 0.02


def run(robot, seconds, cmd=None, t0=0.0, cmd_rate_every=1):
    """cmd 가 있으면 매 cmd_rate_every 스텝마다 명령을 보낸다. 반환: 끝난 시각."""
    t = t0
    for i in range(int(round(seconds / DT))):
        if cmd is not None and i % cmd_rate_every == 0:
            robot.set_cmd(t, *cmd)
        t += DT
        robot.step(t, DT)
    return t


def test_starts_at_given_pose():
    r = FakeGo2(-4.8, 4.0, 0.0)
    assert (r.x, r.y, r.yaw) == (-4.8, 4.0, 0.0)
    r.step(0.02, DT)                       # 명령 없음 → 그대로
    assert (r.x, r.y) == (-4.8, 4.0)


def test_first_order_lag_tau():
    r = FakeGo2()
    run(r, 0.3, cmd=(1.0, 0.0, 0.0))       # tau 만큼 지나면 약 63 %
    assert 0.6 < r.vx < 0.7
    run(r, 2.0, cmd=(1.0, 0.0, 0.0), t0=0.3)
    assert abs(r.vx - 1.0) < 1e-3


def test_straight_line_follows_heading():
    r = FakeGo2(0.0, 0.0, math.pi / 2)    # 위쪽(+y)을 보고 전진
    run(r, 5.0, cmd=(0.5, 0.0, 0.0))
    assert abs(r.x) < 1e-6
    assert 2.2 < r.y < 2.5                  # 0.5 m/s × 5 s - 지연 (≈ 0.15 m)


def test_turn_in_place():
    r = FakeGo2()
    run(r, 2.0, cmd=(0.0, 0.0, 1.0))
    assert math.hypot(r.x, r.y) < 1e-9
    assert abs(wrap_angle(r.yaw - (2.0 - 0.3 * (1 - math.exp(-2.0 / 0.3))))) < 0.05


def test_stops_after_cmd_timeout():
    r = FakeGo2(params=FakeGo2Params(cmd_timeout=0.5))
    t = run(r, 2.0, cmd=(0.8, 0.0, 0.0))  # 달리는 중
    x_before = r.x
    assert r.vx > 0.7
    t = run(r, 0.4, t0=t)                  # 0.4 s: 아직 명령 유효 → 계속 감
    assert r.cmd_active(t) and r.vx > 0.7
    t = run(r, 3.0, t0=t)                  # 명령 끊김 → 멈춤
    assert not r.cmd_active(t)
    assert abs(r.vx) < 1e-3
    x_stop = r.x
    run(r, 1.0, t0=t)
    assert x_stop > x_before and abs(r.x - x_stop) < 1e-3


def test_nan_command_is_ignored():
    r = FakeGo2()
    r.set_cmd(0.0, float("nan"), 0.0, 0.0)
    run(r, 1.0)
    assert math.isfinite(r.x) and r.x == 0.0


def test_pure_pursuit_reaches_goal_with_fake_go2():
    """ares_control Pure Pursuit 이 가짜 Go2 를 20 Hz 로 몰아 0.3 m 안에 도착한다."""
    follower = PurePursuit()
    path = [(x * 0.1, 0.0) for x in range(41)] + [(4.0, y * 0.1) for y in range(1, 31)]
    follower.set_path(path)
    r = FakeGo2(0.0, 0.0, 0.0)
    t = 0.0
    status = None
    dt = 0.01
    for i in range(int(40 / dt)):
        if i % 5 == 0:                    # 0.01 s × 5 = 0.05 s → 20 Hz 명령
            res = follower.compute(r.x, r.y, r.yaw)
            status = res.status
            if status == "ARRIVED":
                break
            r.set_cmd(t, res.vx, 0.0, res.wz)
        t += dt
        r.step(t, dt)
    assert status == "ARRIVED"
    assert math.hypot(r.x - 4.0, r.y - 3.0) < 0.3
