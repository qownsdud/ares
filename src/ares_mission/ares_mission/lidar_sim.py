"""2D LiDAR 흉내 (ROS 없음): 격자 지도 위에서 광선을 쏴 벽까지 거리를 잰다. fake_lidar 가 쓴다.

지도는 ares_planning.grid_map.GridMap 과 같은 규약 (row 0 = 이미지 위쪽, origin 회전 지원).
'장애물'(OCCUPIED)에 닿으면 멈추고, 모름·빈칸은 통과한다. 못 맞히면 inf.
"""
import math

import numpy as np

OCCUPIED = 1


def scan(cells, resolution, origin, x, y, yaw, num_beams=360, range_max=8.0,
         angle_min=-math.pi, angle_max=None):
    """로봇 (x, y, yaw) 에서 num_beams 개 광선. 반환: (angles(로봇 기준), ranges) numpy 배열."""
    if angle_max is None:
        angle_max = angle_min + 2 * math.pi * (num_beams - 1) / num_beams
    angles = np.linspace(angle_min, angle_max, num_beams)
    step = resolution * 0.5
    dists = np.arange(step, range_max + 1e-9, step)                 # (S,)
    world_ang = yaw + angles                                         # (B,)
    px = x + np.outer(np.cos(world_ang), dists)                      # (B, S)
    py = y + np.outer(np.sin(world_ang), dists)

    ox, oy, oyaw = origin
    c, s = math.cos(oyaw), math.sin(oyaw)
    dx, dy = px - ox, py - oy
    gx = (c * dx + s * dy) / resolution
    gy = (-s * dx + c * dy) / resolution
    h, w = cells.shape
    col = np.floor(gx).astype(np.int64)
    row = h - 1 - np.floor(gy).astype(np.int64)
    inside = (row >= 0) & (row < h) & (col >= 0) & (col < w)
    hit = np.zeros(px.shape, dtype=bool)
    hit[inside] = cells[row[inside], col[inside]] == OCCUPIED

    any_hit = hit.any(axis=1)
    first = hit.argmax(axis=1)
    ranges = np.full(num_beams, np.inf)
    ranges[any_hit] = dists[first[any_hit]]
    return angles, ranges


def ray_circle(x, y, yaw, angles, cx, cy, radius):
    """(x, y, yaw) 에서 angles(로봇 기준) 방향 광선이 원(cx, cy, radius)에 닿는 거리. 안 닿으면 inf."""
    a = yaw + np.asarray(angles)
    dx, dy = np.cos(a), np.sin(a)
    ox, oy = x - cx, y - cy
    b = ox * dx + oy * dy
    c = ox * ox + oy * oy - radius * radius
    disc = b * b - c
    t = -b - np.sqrt(np.maximum(disc, 0.0))
    return np.where((disc >= 0) & (t > 0), t, np.inf)
