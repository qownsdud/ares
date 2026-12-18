"""YOLO + 열화상: 박스 안 사람 온도 화소 판정과 --thermal-gate 명령 (ROS 없이)"""
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "integration"))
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


def test_thermal_gate_default_on_and_off(tmp_path):
    def cmd(*a, root=ROOT):
        args = SC.argument_parser().parse_args(["--log", "/tmp/x", *a]); return args, SC.build_commands(args, root, {})
    off = cmd("--no-thermal-gate")[1]
    assert "--thermal-gate" not in off["people"] and "thermal" not in off
    fake = tmp_path / "repo"; (fake / "integration").mkdir(parents=True)
    a, c = cmd(root=fake)                                        # 열화상 자세 가중치가 없는 PC: 저절로 끄고 YOLO 만
    assert a.thermal_gate is False and "--thermal-gate" not in c["people"]
    (fake / "isaac_sim/runs/person_thermal").mkdir(parents=True); (fake / "isaac_sim/runs/person_thermal/yolo11n-pose.pt").touch(); (fake / "rl_locomotion/thermal_bridge").mkdir(parents=True)
    a, c = cmd("--thermal-min", "29.5", root=fake)               # 있으면 기본 켬: 팀 열화상 + people 거르기
    assert a.thermal_gate and "go2_thermal_ros.py" in c["thermal"] and "--thermal-gate 29.5 36.0 0.1 --imgsz" in c["people"]
    a, c = cmd("--thermal-camera", "--thermal-weights", "a", "--thermal-person-weights", "b", root=fake)   # 섭씨 배열 없는 열화상: 끈다
    assert a.thermal_gate is False and "--thermal-gate" not in c["people"]
