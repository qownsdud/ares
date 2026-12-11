"""가짜 LiDAR 광선 계산."""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from ares_mission.lidar_sim import OCCUPIED, scan  # noqa: E402

RES = 0.1


def room():
    """10 m × 10 m, 원점 (0, 0). 오른쪽 x = 7 m 에 벽 한 줄."""
    cells = np.zeros((100, 100), dtype=np.int8)
    cells[:, 70] = OCCUPIED
    return cells


def test_beam_hits_wall_at_right_distance():
    angles, ranges = scan(room(), RES, (0.0, 0.0, 0.0), 2.0, 5.0, 0.0, num_beams=4, range_max=8.0)
    i = int(np.argmin(np.abs(angles)))                 # 정면 (0 rad)
    assert abs(ranges[i] - 5.0) <= RES                 # x 2 → 7 m 벽
    j = int(np.argmin(np.abs(angles - math.pi / 2)))   # 왼쪽: 벽 없음
    assert math.isinf(ranges[j])


def test_robot_yaw_rotates_beams():
    angles, ranges = scan(room(), RES, (0.0, 0.0, 0.0), 2.0, 5.0, math.pi / 2, num_beams=4)
    i = int(np.argmin(np.abs(angles + math.pi / 2)))   # 로봇 기준 오른쪽 = 세상 +x
    assert abs(ranges[i] - 5.0) <= RES


def test_out_of_range_and_off_map_is_inf():
    _, ranges = scan(room(), RES, (0.0, 0.0, 0.0), 2.0, 5.0, 0.0, num_beams=8, range_max=3.0)
    assert np.isinf(ranges).all()


def test_ray_circle_sees_other_robot():
    from ares_mission.lidar_sim import ray_circle
    angles = np.array([0.0, math.pi / 2, math.pi])
    r = ray_circle(0.0, 0.0, 0.0, angles, 2.0, 0.0, 0.3)      # 앞 2 m 에 다른 로봇
    assert r[0] == np.float64(1.7) or abs(r[0] - 1.7) < 1e-9
    assert np.isinf(r[1]) and np.isinf(r[2])                    # 옆 · 뒤는 안 맞음
