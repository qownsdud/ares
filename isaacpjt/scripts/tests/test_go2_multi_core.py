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
