"""go2_multi_core 테스트 (Isaac 없이): python3 -m pytest isaacpjt/scripts/tests"""
import csv
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from go2_bridge_core import CmdVelHolder  # noqa: E402
from go2_multi_core import (  # noqa: E402
    DEFAULT_BASE_FRAME, DEFAULT_NAMES, DEFAULT_ODOM_FRAME, DEFAULT_SPAWNS, PerfLog, format_perf, frame_name, is_own_body,
    min_spawn_gap, parse_names, parse_spawns, robot_prim)


def test_parse_spawns_default_two():
    s = parse_spawns(DEFAULT_SPAWNS, 2)
    assert s == [(-4.8, 4.0, 0.0), (-2.0, 4.0, 0.0)]


def test_parse_spawns_takes_first_n_and_ignores_blanks():
    assert parse_spawns("1,2,0; ;3,4,1.5;", 1) == [(1.0, 2.0, 0.0)]
    assert parse_spawns(" 1, 2, 0 ; 3,4,1.5 ", 2)[1] == (3.0, 4.0, 1.5)


def test_parse_spawns_too_few_raises():
    with pytest.raises(ValueError):
        parse_spawns("1,2,0", 2)
    with pytest.raises(ValueError):
        parse_spawns("1,2;3,4,0", 2)


def test_min_spawn_gap():
    assert min_spawn_gap([(0, 0, 0)]) == math.inf
    assert min_spawn_gap(parse_spawns(DEFAULT_SPAWNS, 2)) == pytest.approx(2.8)


def test_names_and_frames():
    assert parse_names(DEFAULT_NAMES) == ["scout", "support"]
    assert parse_names("scout, support", 1) == ["scout"]
    assert robot_prim("scout") == "/World/Go2_scout"
    assert robot_prim("support") == "/World/Go2_support"
    assert frame_name(DEFAULT_ODOM_FRAME, "scout") == "scout/odom"
    assert frame_name(DEFAULT_BASE_FRAME, "support") == "support/base_link"
    assert frame_name("odom", "support") == "odom"          # 접두사 없이 쓰는 경우


@pytest.mark.parametrize("bad", ["Scout,support", "scout,scout", "1st", "sc-out", "scout/x"])
def test_parse_names_rejects(bad):
    with pytest.raises(ValueError):
        parse_names(bad)


def test_parse_names_too_few():
    with pytest.raises(ValueError):
        parse_names("scout", 2)


@pytest.mark.parametrize("path, own, expected", [
    ("/World/Go2_scout/base/collisions", "/World/Go2_scout", True),
    ("/World/Go2_scout", "/World/Go2_scout", True),
    ("/World/Go2_support/FL_calf/collisions", "/World/Go2_scout", False),   # 다른 로봇 = 장애물
    ("/World/Go2_scout2/base", "/World/Go2_scout", False),                  # 접두사만 같은 다른 로봇
    ("/World/Go2_1/base", "/World/Go2_1", True),
    ("/World/Go2_10/base", "/World/Go2_1", False),
    ("/World/Hospital/Floor", "/World/Go2_scout", False),
    ("", "/World/Go2_scout", False),
    (None, "/World/Go2_scout", False),
])
def test_is_own_body(path, own, expected):
    assert is_own_body(path, own) is expected


def test_old_prefix_rule_would_ignore_other_robot():
    # 한 대 브리지의 규칙 ("/World/Go2" in path) 은 두 로봇을 모두 자기 몸으로 본다 → 쓰면 안 되는 이유
    assert "/World/Go2" in "/World/Go2_support/base"
    assert not is_own_body("/World/Go2_support/base", "/World/Go2_scout")


def test_cmd_holders_are_independent():
    h1, h2 = CmdVelHolder(), CmdVelHolder()
    h1.on_cmd(10.0, 0.3, 0.0, 0.0)
    assert h1.get(10.1) == (0.3, 0.0, 0.0)
    assert h2.get(10.1) == (0.0, 0.0, 0.0)
    h2.hold_zero(10.1, 1.0)                      # support 넘어짐 → scout 명령은 그대로
    assert h1.get(10.2) == (0.3, 0.0, 0.0)
    assert h1.get(10.7) == (0.0, 0.0, 0.0)       # 0.5 s 타임아웃은 로봇별


def test_perf_log_flush_and_csv(tmp_path):
    path = tmp_path / "perf.csv"
    log = PerfLog(str(path), period=10.0, keys=["step", "policy"])
    assert log.maybe_flush(0.0, 0.0) is None                 # 시작 기준
    for ms in (10.0, 30.0):
        log.add("step", ms)
    log.add("policy", 1.0)
    assert log.maybe_flush(5.0, 5.0) is None                 # 아직 10 s 안 됨
    row = log.maybe_flush(10.0, 6.0, extra={"falls": 0})
    assert row["rtf"] == pytest.approx(0.6)
    assert row["step_mean_ms"] == pytest.approx(20.0)
    assert row["step_max_ms"] == pytest.approx(30.0)
    assert row["policy_n"] == 1
    assert "rtf=0.60" in format_perf(row, ["step", "policy"])
    log.add("step", 5.0)
    row2 = log.maybe_flush(20.0, 16.0)                       # 두 번째 구간은 새로 센다
    assert row2["rtf"] == pytest.approx(1.0)
    assert row2["policy_mean_ms"] == ""
    log.close()
    rows = list(csv.DictReader(open(path, encoding="utf-8")))
    assert len(rows) == 2 and rows[0]["falls"] == "0"


# --- 걸음 품질 비교: 모터 한계 · DC 모터 -------------------------------------------------------
import numpy as np  # noqa: E402

from go2_multi_core import (  # noqa: E402
    TRAIN_EFFORT_LIMIT, TRAIN_SATURATION_EFFORT, TRAIN_VELOCITY_LIMIT, dc_motor_clip, dc_motor_effort, joint_kind,
    per_joint)

NAMES = ["FL_hip_joint", "FR_hip_joint", "RL_hip_joint", "RR_hip_joint", "FL_thigh_joint", "FR_thigh_joint",
         "RL_thigh_joint", "RR_thigh_joint", "FL_calf_joint", "FR_calf_joint", "RL_calf_joint", "RR_calf_joint"]


def test_joint_kind_and_per_joint_train_limits():
    assert joint_kind("RR_calf_joint") == "calf"
    assert joint_kind("FL_hip_joint") == "hip"
    with pytest.raises(ValueError):
        joint_kind("base")
    lim = per_joint(TRAIN_EFFORT_LIMIT, NAMES)
    assert lim[:8] == [23.7] * 8 and lim[8:] == [45.43] * 4
    assert per_joint(TRAIN_VELOCITY_LIMIT, ["FR_calf_joint"]) == [15.7]


def _clip_ref(effort, vel, sat, vlim, elim):
    # Isaac Lab 문서의 식을 그대로 (스칼라)
    vel_at = vlim * (1 + elim / sat)
    v = min(max(vel, -vel_at), vel_at)
    hi = min(sat * (1 - v / vlim), elim)
    lo = max(sat * (-1 - v / vlim), -elim)
    return min(max(effort, lo), hi)


@pytest.mark.parametrize("effort, vel", [
    (100.0, 0.0), (-100.0, 0.0), (10.0, 0.0),        # 정지: ±한계 안쪽은 그대로
    (100.0, 15.0), (100.0, -15.0),                   # 같은 방향으로 빠르면 낼 수 있는 힘이 줄어든다
    (-100.0, 15.0), (5.0, 29.0), (5.0, 80.0), (-5.0, -80.0),
])
def test_dc_motor_clip_matches_isaaclab_formula(effort, vel):
    sat, vlim, elim = 23.7, 30.1, 23.7
    assert dc_motor_clip(effort, vel, sat, vlim, elim) == pytest.approx(_clip_ref(effort, vel, sat, vlim, elim))


def test_dc_motor_clip_values():
    # hip 23.7 N·m, 30.1 rad/s: 15 rad/s 로 돌면 같은 방향 최대 토크 23.7*(1-15/30.1) = 11.89
    assert dc_motor_clip(100.0, 15.0, 23.7, 30.1, 23.7) == pytest.approx(23.7 * (1 - 15 / 30.1))
    # 반대 방향 (제동) 은 effort_limit 까지
    assert dc_motor_clip(-100.0, 15.0, 23.7, 30.1, 23.7) == pytest.approx(-23.7)
    # 속도 한계를 넘으면 그 방향 토크는 음수 쪽으로 밀린다 (속도 clip 은 vel_at_effort_lim = 2 * vlim)
    assert dc_motor_clip(0.0, 40.0, 23.7, 30.1, 23.7) == pytest.approx(23.7 * (1 - 40 / 30.1))


def test_dc_motor_effort_vectorized_pd():
    sat = np.array(per_joint(TRAIN_SATURATION_EFFORT, NAMES))
    vlim = np.array(per_joint(TRAIN_VELOCITY_LIMIT, NAMES))
    elim = np.array(per_joint(TRAIN_EFFORT_LIMIT, NAMES))
    q = np.zeros(12)
    qd = np.zeros(12)
    tgt = np.full(12, 0.1)
    tau = dc_motor_effort(tgt, q, qd, 25.0, 0.5, sat, vlim, elim)
    assert tau == pytest.approx(np.full(12, 2.5))                # 25 * 0.1, 한계 안
    tau = dc_motor_effort(np.full(12, 5.0), q, qd, 25.0, 0.5, sat, vlim, elim)
    assert tau[:8] == pytest.approx([23.7] * 8) and tau[8:] == pytest.approx([45.43] * 4)
    tau = dc_motor_effort(q, q, np.full(12, 2.0), 25.0, 0.5, sat, vlim, elim)
    assert tau == pytest.approx(np.full(12, -1.0))               # 감쇠만


# ---- 라이다 · 시뮬레이션 시간 · 추적 카메라 · spawn 기록 ----------------------------------------
from go2_multi_core import (  # noqa: E402
    FollowCamSmoother, LidarSchedule, finish_range, lidar_angles, parse_res, sim_stamp, spawn_poses_yaml)


def test_lidar_angles_360_one_degree():
    a, amin, amax, inc = lidar_angles()
    assert len(a) == 360
    assert amin == pytest.approx(-math.pi)
    assert inc == pytest.approx(math.radians(1.0))
    assert amax == pytest.approx(math.pi - inc)
    assert (amax - amin) / inc + 1 == pytest.approx(360)      # LaserScan 점 개수 규칙


def test_finish_range_rep117():
    assert finish_range(None) == math.inf
    assert finish_range(12.5) == math.inf
    assert finish_range(0.05) == -math.inf
    assert finish_range(3.25) == 3.25


def test_lidar_schedule_10hz_spread():
    sch = LidarSchedule(2, step_hz=50, rate_hz=10)
    assert sch.period == 5
    fired = [[k for k in range(2) if sch.due(step, k)] for step in range(10)]
    assert sum(len(f) for f in fired) == 4                 # 0.2 s 에 로봇마다 2 번 = 10 Hz
    assert all(len(f) <= 1 for f in fired)                 # 같은 스텝에 몰리지 않음
    assert sch.due(0, 0) and sch.due(2, 1)


def test_sim_stamp():
    assert sim_stamp(0.0) == (0, 0)
    assert sim_stamp(12.02) == (12, 20_000_000)
    assert sim_stamp(1.9999999999) == (2, 0)
    assert sim_stamp(-1.0) == (0, 0)


def test_follow_cam_behind_and_above():
    c = FollowCamSmoother(1.0, 2.0, 0.0, back=1.5, up=0.8)
    eye, tgt = c.pose()
    assert eye == pytest.approx((-0.5, 2.0, 0.8))
    assert tgt[:2] == pytest.approx((1.0, 2.0))
    c2 = FollowCamSmoother(0.0, 0.0, math.pi / 2)
    assert c2.pose()[0][:2] == pytest.approx((0.0, -1.5), abs=1e-9)


def test_follow_cam_smooths_gait_wobble():
    c = FollowCamSmoother(0.0, 0.0, 0.0, tau=0.35)
    ys = []
    for k in range(100):                                   # 걸음 흔들림: y ±3 cm, 5 Hz
        c.update(0.0, 0.03 * math.sin(2 * math.pi * 5 * k * 0.02), 0.0, 0.02)
        ys.append(c.y)
    assert max(abs(v) for v in ys[50:]) < 0.006            # 1/5 이하로 줄어든다
    for _ in range(200):                                   # 실제 이동은 따라간다
        c.update(3.0, 0.0, 0.0, 0.02)
    assert c.x == pytest.approx(3.0, abs=1e-3)


def test_follow_cam_yaw_wraps():
    c = FollowCamSmoother(0.0, 0.0, math.radians(179.0), tau=0.1)
    c.update(0.0, 0.0, math.radians(-179.0), 0.02)
    assert abs(c.yaw) > math.radians(178.0)                # 0° 쪽으로 반 바퀴 돌지 않음


def test_parse_res():
    assert parse_res("640x360") == (640, 360)
    with pytest.raises(ValueError):
        parse_res("8x8")


def test_spawn_poses_yaml():
    text = spawn_poses_yaml([{"name": "scout", "x": -6.0, "y": 10.0, "yaw": math.pi, "prim": "/World/Go2_scout"},
                             {"name": "support", "x": -4.8, "y": 4.0, "yaw": 0.0}], "t")
    assert "robots:\n  scout:\n    x: -6.0000\n    y: 10.0000\n    yaw: 3.1416\n    yaw_deg: 180.00" in text
    assert "  support:\n" in text and "prim: /World/Go2_scout" in text
    try:
        import yaml
    except ImportError:
        return
    d = yaml.safe_load(text)
    assert d["robots"]["support"]["x"] == pytest.approx(-4.8)
    assert d["frame_id"] == "map"


def test_stand_still_gate():
    from go2_multi_core import StandStillGate
    g = StandStillGate(wake_s=0.10, sleep_s=0.20, hold_delay_s=0.10, settle_timeout_s=0.50)
    # 1. 초기 cmd=0 에서는 blend=0 유지
    for _ in range(10):
        assert g.update((0.0, 0.0, 0.0), (0.05, 0.0, 0.0), (0.0, 0.0, 0.0), 0.02) == 0.0
    # 2. cmd가 들어오면 wake_s(0.10 s = 5 스텝) 동안 1.0으로 램프업
    b = 0.0
    for _ in range(5):
        b = g.update((0.4, 0.0, 0.0), (0.2, 0.0, 0.0), (0.0, 0.0, 0.0), 0.02)
    assert b == pytest.approx(1.0)
    # 3. cmd=0이 되고 몸이 멈추면 hold_delay_s 후 sleep_s 동안 0.0으로 복귀
    for _ in range(5):  # hold_delay_s = 0.10
        b = g.update((0.0, 0.0, 0.0), (0.02, 0.0, 0.0), (0.0, 0.0, 0.0), 0.02)
    for _ in range(10):  # sleep_s = 0.20
        b = g.update((0.0, 0.0, 0.0), (0.01, 0.0, 0.0), (0.0, 0.0, 0.0), 0.02)
    assert b == pytest.approx(0.0)
    # 4. cmd=0인데 몸이 계속 미끄러져도 settle_timeout_s(0.50 s) 후에는 0으로 수렴
    g.update((0.5, 0.0, 0.0), (0.5, 0.0, 0.0), (0.0, 0.0, 0.0), 0.10)
    assert g.blend == pytest.approx(1.0)
    for _ in range(40):
        b = g.update((0.0, 0.0, 0.0), (0.5, 0.0, 0.0), (0.0, 0.0, 0.0), 0.02)
    assert b == pytest.approx(0.0)
    g.reset()
    assert g.blend == 0.0


def test_resolve_friction_options():
    from go2_multi_core import resolve_friction
    f = lambda *a: (lambda d: (d["label"], d["static"], d["dynamic"]))(resolve_friction(*a))  # noqa: E731
    assert f(None, False) == ("default", 1.0, 1.0)          # 옵션 없음 = 이전 기본값
    assert f(None, True) == ("train", 0.8, 0.6)             # 예전에는 무시되던 경우
    assert f(0.5, False) == ("custom", 0.5, 0.5)
    assert f(0.0, False) == ("scene", None, None)
    with pytest.raises(ValueError):
        resolve_friction(1.0, True)


def test_control_loop_due_every_four_steps():
    from go2_multi_core import control_loop_due
    assert [k for k in range(12) if control_loop_due(k)] == [0, 4, 8]


def test_pick_stand_pose_prefers_fall_spot_then_recent_trail():
    from go2_multi_core import INPLACE_STAND_Z, pick_stand_pose
    trail = [(0.0, 0.0, 0.1), (0.25, 0.0, 0.2), (0.5, 0.0, 0.3)]
    fall = (0.8, 0.0, 0.4)
    free = lambda x, y, yaw: (0.05, 0.08, False)  # noqa: E731
    assert pick_stand_pose(fall, trail, free) == ((0.8, 0.0, pytest.approx(0.08 + INPLACE_STAND_Z), 0.4), 0)
    pose, i = pick_stand_pose(fall, trail, lambda x, y, yaw: (0.0, 0.0, x > 0.3))     # 벽에 막힘 → 되짚기
    assert i == 2 and pose[0] == 0.25 and pose[3] == 0.2
    pose, i = pick_stand_pose(fall, trail, lambda x, y, yaw: (0.0, 0.5 if x > 0.6 else 0.0, False))   # 발밑이 덩어리 위
    assert i == 1 and pose[0] == 0.5
    assert pick_stand_pose(fall, trail, lambda x, y, yaw: (0, 0, True)) == (None, -1)


def test_fall_reset_default_is_start():
    src = open(os.path.join(os.path.dirname(__file__), "..", "run_go2_multi_bridge.py"), encoding="utf-8").read()
    assert 'choices=("start", "inplace"), default="start"' in src
