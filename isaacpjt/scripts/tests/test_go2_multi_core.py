"""go2_multi_core 테스트 (Isaac 없이): python3 -m pytest isaacpjt/scripts/tests"""
import csv
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from go2_bridge_core import CmdVelHolder  # noqa: E402
from go2_multi_core import (  # noqa: E402
    DEFAULT_BASE_FRAME, DEFAULT_ODOM_FRAME, DEFAULT_SPAWNS, PerfLog, format_perf, frame_name, is_own_body,
    min_spawn_gap, parse_spawns, robot_ns, robot_prim)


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
    assert robot_prim(1) == "/World/Go2_1"
    assert robot_ns(2) == "robot2"
    assert frame_name(DEFAULT_ODOM_FRAME, "robot1") == "robot1/odom"
    assert frame_name(DEFAULT_BASE_FRAME, "robot2") == "robot2/base_link"
    assert frame_name("odom", "robot2") == "odom"          # 접두사 없이 쓰는 경우


@pytest.mark.parametrize("path, own, expected", [
    ("/World/Go2_1/base/collisions", "/World/Go2_1", True),
    ("/World/Go2_1", "/World/Go2_1", True),
    ("/World/Go2_2/FL_calf/collisions", "/World/Go2_1", False),   # 다른 로봇 = 장애물
    ("/World/Go2_10/base", "/World/Go2_1", False),                # 접두사만 같은 다른 로봇
    ("/World/Hospital/Floor", "/World/Go2_1", False),
    ("", "/World/Go2_1", False),
    (None, "/World/Go2_1", False),
])
def test_is_own_body(path, own, expected):
    assert is_own_body(path, own) is expected


def test_old_prefix_rule_would_ignore_other_robot():
    # 한 대 브리지의 규칙 ("/World/Go2" in path) 은 두 로봇을 모두 자기 몸으로 본다 → 쓰면 안 되는 이유
    assert "/World/Go2" in "/World/Go2_2/base"
    assert not is_own_body("/World/Go2_2/base", "/World/Go2_1")


def test_cmd_holders_are_independent():
    h1, h2 = CmdVelHolder(), CmdVelHolder()
    h1.on_cmd(10.0, 0.3, 0.0, 0.0)
    assert h1.get(10.1) == (0.3, 0.0, 0.0)
    assert h2.get(10.1) == (0.0, 0.0, 0.0)
    h2.hold_zero(10.1, 1.0)                      # 2호기 넘어짐 → 1호기 명령은 그대로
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
