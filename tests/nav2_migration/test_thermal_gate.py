"""YOLO + 열화상: 박스 안 사람 온도 화소 판정과 --thermal-gate 명령 (ROS 없이)"""
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "int4"))
import thermal_gate as G  # noqa: E402
import stack_cmds as SC  # noqa: E402


def frame():
    """팀 열화상 값: 배경 40, 사람 29.9 ~ 34, 불꽃 주변 표면 90. RGB 320x240 과 같은 크기"""
    T = np.full((240, 320), 40.0, np.float32); T[80:200, 120:170] = 31.0; T[60:80, 135:155] = 34.0; T[100:200, 230:300] = 90.0
    return T


def test_person_box_passes_hot_background_does_not():
    T = frame()
    r, tc = G.box_person_ratio(T, (110, 55, 180, 205), 320, 240)
    assert G.is_person(r) and 29 < tc < 35
    assert not G.is_person(G.box_person_ratio(T, (10, 10, 90, 90), 320, 240)[0])        # 배경 40 도만
    assert not G.is_person(G.box_person_ratio(T, (225, 95, 305, 205), 320, 240)[0])     # 불꽃 주변 90 도
    assert G.box_person_ratio(T, (400, 10, 420, 20), 320, 240) == (None, None) and not G.is_person(None)


def test_nearest_frame_by_stamp():
    assert G.nearest([(1.0, "a"), (1.3, "b")], 1.25) == "b" and G.nearest([(1.0, "a")], 2.0) is None


def test_thermal_gate_option_commands():
    cmd = lambda *a: SC.build_commands(SC.argument_parser().parse_args(["--log", "/tmp/x", *a]), ROOT, {})
    c = cmd("--thermal-gate", "--thermal-min", "29.5")
    assert "go2_thermal_ros.py" in c["thermal"] and "--thermal-gate 29.5 36.0 0.1 --imgsz" in c["people"]
    off = cmd()
    assert "--thermal-gate" not in off["people"] and "thermal" not in off
    with pytest.raises(SystemExit):
        cmd("--thermal-gate", "--thermal-camera", "--thermal-weights", "a", "--thermal-person-weights", "b")
