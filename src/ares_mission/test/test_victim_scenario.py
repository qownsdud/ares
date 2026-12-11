"""데모용 요구조자 랜덤 배치 · 방 단위 탐지."""
import math
import os
import random
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from ares_mission.victim_scenario import (  # noqa: E402
    Room, detected, place_victims, rooms_param, segment_blocked)

ROOMS = rooms_param([-15, 1.5, -5, 7.2,  5, 7.2, -5, 1.5,  0, -7.2, 15, -1.5])


def test_rooms_param_normalizes_corners_and_checks_length():
    assert ROOMS[1] == Room(-5, 1.5, 5, 7.2)
    with pytest.raises(ValueError):
        rooms_param([0, 0, 1])


def test_place_victims_one_per_distinct_room_inside_margin():
    for seed in range(50):
        vs = place_victims(ROOMS, 2, random.Random(seed), margin=1.0)
        homes = [next(i for i, r in enumerate(ROOMS) if r.contains(*v)) for v in vs]
        assert len(set(homes)) == 2
        for v, i in zip(vs, homes):
            r = ROOMS[i]
            assert r.x0 + 1 <= v[0] <= r.x1 - 1 and r.y0 + 1 <= v[1] <= r.y1 - 1


def test_place_victims_caps_at_room_count_and_seed_reproduces():
    assert len(place_victims(ROOMS, 10, random.Random(1))) == len(ROOMS)
    assert place_victims(ROOMS, 2, random.Random(7)) == place_victims(ROOMS, 2, random.Random(7))


def test_detected_only_inside_same_room():
    v = (-14, 6.5)                                    # 병실 A 구석
    assert detected(v, (-10, 4.5), ROOMS, 8.0)        # 같은 방 가운데
    assert not detected(v, (-14, 1.0), ROOMS, 8.0)    # 복도 (벽 바로 너머, 5.5 m) → 못 봄
    assert not detected(v, (-14.5, 1.3), ROOMS, 8.0)  # 문 앞 복도에서 가까이 있어도 못 봄
    assert not detected((-3, 6), (-6, 6), ROOMS, 8.0)   # 옆방 (병실 A 에서 병실 B 요구조자)
    assert not detected(v, (-6, 2.0), ROOMS, 3.0)     # 같은 방이라도 view_range 밖
    assert detected((0, 0), (1, 1), ROOMS, 3.0)       # 복도 요구조자는 거리로
    assert not detected(v, (-10, 1.8), ROOMS, 8.0, enter_depth=0.7)   # 문턱 (0.3 m 들어옴)
    assert detected(v, (-10, 2.3), ROOMS, 8.0, enter_depth=0.7)       # 0.8 m 들어옴


def test_detected_camera_fov_and_occlusion():
    v = (-12, 4.5)
    fov = math.radians(120)
    assert detected(v, (-10, 4.5), ROOMS, 8.0, robot_yaw=math.pi, fov=fov)     # 정면
    assert not detected(v, (-10, 4.5), ROOMS, 8.0, robot_yaw=0.0, fov=fov)    # 등 뒤
    wall = lambda x0, y0, x1, y1: True                                       # noqa: E731
    assert not detected(v, (-10, 4.5), ROOMS, 8.0, blocked=wall)             # 잔해에 가림


def test_segment_blocked_on_grid():
    # 10x10 칸 (0.1 m), 가운데 세로 벽 (col 5). row 0 = 맨 위
    cells = [[1 if c == 5 else 0 for c in range(10)] for _ in range(10)]
    origin = (0.0, 0.0, 0.0)
    assert segment_blocked(cells, 0.1, origin, 0.1, 0.5, 0.9, 0.5, end_margin=0.05)
    assert not segment_blocked(cells, 0.1, origin, 0.1, 0.2, 0.4, 0.8, end_margin=0.05)
