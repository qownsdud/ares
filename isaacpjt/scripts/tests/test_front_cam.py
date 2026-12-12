"""앞쪽 카메라: 픽셀 방향과 깊이 → 장애물 스캔, 광학 프레임 TF"""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from front_cam import PITCH, PixelRays, depth_to_scan, static_transforms  # noqa: E402

W, H, CAM_Z = 320, 240, 0.41
RAYS = PixelRays(W, H)


def project(x, y, z):
    """카메라 기준 점 (몸 축, z 는 바닥 위 높이) → (행, 열, 광축 깊이)"""
    z -= CAM_Z
    c, s = math.cos(PITCH), math.sin(PITCH)
    fwd, down = c * x - s * z, -s * x - c * z
    return int(down / fwd * RAYS.f + H / 2), int(-y / fwd * RAYS.f + W / 2), fwd


def depth_of(points):
    d = np.full((H, W), np.inf, np.float32)
    for p in points:
        v, u, f = project(*p)
        assert 0 <= v < H and 0 <= u < W
        d[v, u] = f
    return d


def scan(d, rot=np.eye(3)):
    return depth_to_scan(d, RAYS, rot, CAM_Z, 0.10, 0.50, 5.0)


def at(r, deg):
    i = int((math.radians(deg) + RAYS.half) / (2 * RAYS.half) * RAYS.bins)
    return float(np.min(r[max(0, i - 3):i + 4]))


def floor(rot=np.eye(3)):
    down = rot[2, 0] * RAYS.x + rot[2, 1] * RAYS.y + rot[2, 2] * RAYS.z
    d = np.full(W * H, np.inf, np.float32)
    d[RAYS.order] = np.where(down < -0.02, -CAM_Z / np.minimum(down, -1e-6), np.inf)
    return d.reshape(H, W)


def test_sees_heights_the_lidar_misses_and_left_is_positive():
    r = scan(depth_of([(2, 0, 0.45), (1.5, 0.8, 0.15), (1.5, -0.8, 0.30)]))
    assert abs(at(r, 0) - 2) < 0.03
    a = math.degrees(math.atan2(0.8, 1.5))
    assert abs(at(r, a) - 1.7) < 0.03 and abs(at(r, -a) - 1.7) < 0.03 and math.isinf(at(r, 15))


def test_floor_and_overhead_are_not_obstacles():
    assert np.isinf(scan(floor())).all()
    assert np.isinf(scan(depth_of([(2, 0, 0.60)]))).all()


def test_floor_stays_clear_when_body_tilts():
    a = math.radians(8)
    rot = np.array([[math.cos(a), 0, math.sin(a)], [0, 1, 0], [-math.sin(a), 0, math.cos(a)]])
    assert np.isinf(scan(floor(rot), rot)).all() and np.isfinite(scan(floor(rot))).any()


def test_near_floor_is_in_view():
    v, _, _ = project(0.45, 0, 0.0)
    assert v < H


def test_optical_frame_looks_forward_and_down():
    x, y, z, w = static_transforms("r", "r/base_link")[1][3]
    fwd = np.array([2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)])      # 광학 z 축
    right = np.array([1 - 2 * (y * y + z * z), 2 * (x * y + w * z), 2 * (x * z - w * y)])    # 광학 x 축
    assert np.allclose(fwd, [math.cos(PITCH), 0, -math.sin(PITCH)]) and np.allclose(right, [0, -1, 0])
