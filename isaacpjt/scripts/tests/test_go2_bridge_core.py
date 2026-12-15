"""go2_bridge_core 테스트 (Isaac 없이): python3 -m pytest isaacpjt/scripts/tests"""
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from go2_bridge_core import CmdVelHolder, TraceWriter, clamp, default_trace_path, parse_spawn, read_trace  # noqa: E402


def test_clamp_to_policy_range():
    assert clamp(2.0, 1.0) == 1.0
    assert clamp(-3.0, 1.0) == -1.0
    assert clamp(0.3, 1.0) == 0.3
    assert clamp(float("nan"), 1.0) == 0.0
    assert clamp(float("inf"), 1.0) == 0.0


def test_cmd_clamped_each_axis():
    h = CmdVelHolder()
    h.on_cmd(0.0, 1.5, -2.0, 0.4)
    assert h.get(0.1) == (1.0, -1.0, 0.4)


def test_cmd_timeout_stops():
    h = CmdVelHolder(timeout=0.5)
    assert h.get(0.0) == (0.0, 0.0, 0.0)          # 아직 명령 없음
    h.on_cmd(10.0, 0.3, 0.0, 0.0)
    assert h.get(10.49) == (0.3, 0.0, 0.0)
    assert h.get(10.51) == (0.0, 0.0, 0.0)        # 0.5 s 넘게 새 명령 없음 → 정지
    h.on_cmd(11.0, 0.2, 0.0, 0.1)                 # 다시 오면 재개
    assert h.get(11.1) == (0.2, 0.0, 0.1)


def test_hold_zero_after_fall():
    h = CmdVelHolder()
    h.on_cmd(0.0, 0.5, 0.0, 0.0)
    h.hold_zero(0.1, 1.0)                          # 넘어짐 → 1 s 동안 0
    h.on_cmd(0.5, 0.5, 0.0, 0.0)                   # follower 가 계속 보내도
    assert h.get(0.6) == (0.0, 0.0, 0.0)
    h.on_cmd(1.2, 0.5, 0.0, 0.0)
    assert h.get(1.25) == (0.5, 0.0, 0.0)          # 유지 시간이 지나면 다시 따른다


def test_parse_spawn():
    assert parse_spawn("-4.8,4.0,0.0") == (-4.8, 4.0, 0.0)
    assert parse_spawn(" 1, -2 , 1.57") == (1.0, -2.0, 1.57)
    for bad in ("1,2", "a,b,c", "1,2,3,4", "nan,0,0"):
        with pytest.raises(ValueError):
            parse_spawn(bad)


def test_trace_roundtrip(tmp_path):
    path = str(tmp_path / "sub" / "trace.csv")
    tw = TraceWriter(path)
    for i in range(5):
        tw.write(i * 0.02, -4.8 - i * 0.01, 4.0, math.pi, 0.3, -0.1)
    tw.close()
    d = read_trace(path)
    assert len(d["t"]) == 5
    assert d["x"][-1] == pytest.approx(-4.84)
    assert d["yaw"][0] == pytest.approx(math.pi, abs=1e-4)
    assert d["vx_cmd"][0] == pytest.approx(0.3) and d["wz_cmd"][0] == pytest.approx(-0.1)


def test_trace_min_interval(tmp_path):
    tw = TraceWriter(str(tmp_path / "t.csv"), min_interval=0.1)
    written = [tw.write(i * 0.02, 0, 0, 0, 0, 0) for i in range(11)]
    tw.close()
    assert sum(written) == 3                        # t = 0, 0.1, 0.2


def test_default_trace_path():
    p = default_trace_path("~/ares_logs", now=0)
    assert p.startswith(os.path.expanduser("~/ares_logs/bridge_trace_")) and p.endswith(".csv")
