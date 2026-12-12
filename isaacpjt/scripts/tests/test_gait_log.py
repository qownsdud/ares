"""gait_log 테스트 (Isaac 없이)"""
import csv
import json
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from gait_log import FIELDS, SMOOTH, CmdShaper, GaitLog, fall_reasons, rpy_deg  # noqa: E402


def test_shaper_off_is_identity():
    s = CmdShaper()
    assert not s.enabled
    for c in [(1.0, -0.2, 0.9), (0.0, 0.0, 0.0), (0.15, 0.0, -1.0)]:
        assert s.update(c, 0.02) == c


def test_shaper_limits_and_rate():
    s = CmdShaper(max_vx=0.5, max_wz=0.6, acc_vx=0.5, acc_wz=1.0)
    assert s.update((1.0, 0, 1.0), 0.02) == pytest.approx((0.01, 0, 0.02))
    for _ in range(200):
        out = s.update((1.0, 0, 1.0), 0.02)
    assert out == pytest.approx((0.5, 0, 0.6))
    assert s.update((0, 0, 0), 0.02) == pytest.approx((0.49, 0, 0.58))
    s.reset()
    assert s.prev == (0, 0, 0)


@pytest.mark.parametrize("kw", [{"max_vx": -1}, {"turn_stop": -1}, {"max_vx": 0.2, "min_vx": 0.3}, {"acc_vx": math.nan}])
def test_shaper_rejects(kw):
    with pytest.raises(ValueError):
        CmdShaper(**kw)


def test_fall_reasons():
    assert fall_reasons(-1.0, 0.35, 0.0) == []
    assert "기울기" in fall_reasons(-0.2, 0.35, 0.0)[0]
    assert "높이" in fall_reasons(-1.0, 0.04, 0.0)[0]
    assert "계속" in fall_reasons(-1.0, 0.2, 2.0)[0]


def test_rpy():
    a = math.radians(30)
    R = [[math.cos(a), 0, math.sin(a)], [0, 1, 0], [-math.sin(a), 0, math.cos(a)]]
    assert rpy_deg(R) == pytest.approx((0, 30, 0))


def test_gait_log_fall_window(tmp_path):
    g = GaitLog(str(tmp_path), "robot1")
    for i in range(500):
        g.add({"t": i * 0.02, "cmd_vx": 0.45, "tau_sat": 1})
    p = g.fall(1, 9.98, ["기울기 80도"], {"falls": 1})
    rows = list(csv.DictReader(open(p, encoding="utf-8")))
    assert list(rows[0]) == FIELDS
    assert float(rows[-1]["t"]) - float(rows[0]["t"]) == pytest.approx(3.0, abs=0.021)
    assert json.load(open(p[:-4] + ".json", encoding="utf-8"))["reasons"] == ["기울기 80도"]
    assert not g.buf
    g.close()
    assert len(open(g.path, encoding="utf-8").readlines()) == 501


def run(s, cmd, n):
    return [s.update(cmd, 0.02) for _ in range(n)]


def test_smooth_start_cruise_stop_skips_slow_band():
    s = CmdShaper(**SMOOTH["full"])
    out = run(s, (0.45, 0, 0), 50)
    assert out[0][0] == pytest.approx(0.31) and out[-1][0] == pytest.approx(0.45)     # 0 → 0.3 부터 0.5 m/s²
    out = run(s, (0.15, 0, 0), 50)                                                  # 목표 앞 감속은 0.3 까지만
    assert out[0][0] == pytest.approx(0.44) and out[-1][0] == pytest.approx(0.3)
    assert s.update((0, 0, 0), 0.02)[0] == 0.0                                      # 도착 = 바로 0
    assert s.update((0.1, 0, 0), 0.02)[0] == 0.0
    assert s.update((-0.45, 0, 0), 0.02)[0] == pytest.approx(-0.31)


def test_smooth_turn_in_place():
    s = CmdShaper(**SMOOTH["full"])
    run(s, (0.45, 0, 0), 50)
    assert s.update((0.45, 0, 0.5), 0.02)[0] == 0.0
    assert run(s, (0.45, 0, 1.0), 50)[-1] == pytest.approx((0, 0, 0.6))
    assert s.update((0.45, 0, 0.39), 0.02)[0] == 0.0            # 출력 회전이 아직 0.58
    vx, _, wz = run(s, (0.45, 0, 0.39), 50)[-1]
    assert (vx, wz) == pytest.approx((0.45, 0.39))
    assert run(s, (0, 0, 0.05), 50)[-1] == (0, 0, 0)


def test_smooth_never_outputs_slow_band():
    import random
    rnd = random.Random(1)
    s = CmdShaper(**SMOOTH["full"])
    for _ in range(5000):
        vx, _, wz = s.update((rnd.uniform(-1, 1), 0, rnd.uniform(-1, 1)), 0.02)
        assert vx == 0 or 0.3 - 1e-9 <= abs(vx) <= 0.5
        assert vx == 0 or abs(wz) <= 0.4


def test_skip_only_changes_at_once():
    s = CmdShaper(**SMOOTH["skip-only"])
    for cmd, want in [((0.45, 0, 0.55), (0.45, 0, 0.55)), ((0.15, 0, -0.5), (0.3, 0, -0.5)), ((0.14, 0, 0), (0, 0, 0)),
                      ((0.0, 0, 0.03), (0, 0, 0.03)), ((0.9, 0, 1.0), (0.5, 0, 0.6)), ((0, 0, 0), (0, 0, 0)),
                      ((-0.2, 0, 0), (-0.3, 0, 0))]:
        assert s.update(cmd, 0.02) == pytest.approx(want)


def test_skip_arc_walks_while_turning():
    s = CmdShaper(**SMOOTH["skip-arc"])
    for cmd, want in [((0, 0, -0.55), (0.43, 0, -0.55)), ((0, 0, 1.0), (0.43, 0, 0.55)), ((0.3, 0, 0.5), (0.43, 0, 0.5)),
                      ((0.45, 0, 0.5), (0.45, 0, 0.5)), ((0.15, 0, 0.1), (0.3, 0, 0.1)), ((0, 0, 0), (0, 0, 0)),
                      ((0, 0, 0.05), (0, 0, 0.05)), ((-0.4, 0, 0.5), (-0.4, 0, 0.5))]:
        assert s.update(cmd, 0.02) == pytest.approx(want)
    with pytest.raises(ValueError):
        CmdShaper(arc_vx=0.4, turn_stop=0.4)


def test_presets_are_off_by_default():
    assert not CmdShaper().enabled
    assert set(SMOOTH) == {"full", "skip-only", "skip-arc"}
