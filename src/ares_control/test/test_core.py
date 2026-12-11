import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from ares_control.command_filter import CommandFilter
from ares_control.pure_pursuit import PurePursuit, to_robot_frame


def test_robot_frame():
    # 로봇이 (1,1)에서 위쪽(90도)을 보고 있으면, 세상의 (1,2)는 로봇 바로 앞
    xr, yr = to_robot_frame(1, 2, 1, 1, math.pi / 2)
    assert abs(xr - 1) < 1e-9 and abs(yr) < 1e-9


def test_straight_ahead_no_turn():
    f = PurePursuit()
    f.set_path([(x * 0.1, 0.0) for x in range(50)])
    r = f.compute(0.0, 0.0, 0.0)
    assert r.status == "FOLLOWING" and r.vx > 0 and abs(r.wz) < 1e-6


def test_target_on_left_turns_left():
    f = PurePursuit()
    f.set_path([(x * 0.1, 0.5) for x in range(50)])     # 경로가 왼쪽 0.5 m
    r = f.compute(0.0, 0.0, 0.0)
    assert r.wz > 0


def test_behind_rotates_in_place():
    f = PurePursuit()
    f.set_path([(x * 0.1, 0.0) for x in range(50)])
    r = f.compute(0.0, 0.0, math.pi)                    # 경로 반대 방향을 봄
    assert r.status == "ROTATING" and r.vx == 0.0


def test_arrived():
    f = PurePursuit()
    f.set_path([(0.0, 0.0), (1.0, 0.0)])
    assert f.compute(0.9, 0.0, 0.0).status == "ARRIVED"


def test_filter_clamps_and_times_out():
    c = CommandFilter()
    for i in range(1, 100):                             # 2초 동안 계속 1.45 m/s 명령 (학습 범위 밖)
        c.on_cmd_vel(0.02 * i, 1.45, 0.0, 0.0)
        out = c.step(0.02 * i, 0.02)
    assert abs(out[0] - 1.0) < 1e-6                     # 1.0으로 제한
    for i in range(100, 200):                           # 이후 명령 없음 → 0.5초 뒤 정지
        out = c.step(0.02 * i, 0.02)
    assert abs(out[0]) < 1e-6


def test_filter_rate_limit():
    c = CommandFilter()
    c.on_cmd_vel(0.0, 1.0, 0.0, 0.0)
    out = c.step(0.0, 0.02)
    assert abs(out[0] - 0.02) < 1e-9                    # 한 스텝에 1.0 m/s^2 * 0.02 s 만큼만
