"""Numerical sensor/grid adapters, deliberately independent of ROS imports."""
from __future__ import annotations

import math
import numpy as np


def rotation_matrix(quaternion) -> np.ndarray:
    x, y, z, w = map(float, quaternion)
    norm = math.sqrt(x*x + y*y + z*z + w*w)
    if not math.isfinite(norm) or norm < 1e-9:
        raise ValueError("invalid quaternion")
    x, y, z, w = x/norm, y/norm, z/norm, w/norm
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
        [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)],
    ], dtype=np.float64)


def decode_depth(data, height: int, width: int, step: int,
                 encoding: str, bigendian: bool) -> np.ndarray:
    types = {"32FC1": ("f4", 4, 1.0), "16UC1": ("u2", 2, 0.001)}
    if encoding not in types:
        raise ValueError(f"unsupported depth encoding: {encoding}")
    kind, itemsize, scale = types[encoding]
    if height <= 0 or width <= 0 or step < width*itemsize or step % itemsize:
        raise ValueError("invalid image dimensions/step")
    if len(data) < height*step:
        raise ValueError("truncated image buffer")
    a = np.ndarray((height, width), dtype=np.dtype((">" if bigendian else "<")+kind),
                   buffer=bytes(data), strides=(step, itemsize))
    return a.astype(np.float32) * scale


def project_depth(depth, intrinsics, stride=4, min_range=0.22, max_range=2.8):
    fx, fy, cx, cy = map(float, intrinsics)
    if not all(map(math.isfinite, (fx, fy, cx, cy))) or fx <= 0 or fy <= 0:
        raise ValueError("invalid camera intrinsics")
    if stride < 1 or not 0 < min_range < max_range:
        raise ValueError("invalid depth projection limits")
    v, u = np.mgrid[0:depth.shape[0]:stride, 0:depth.shape[1]:stride]
    z = depth[::stride, ::stride]
    valid = np.isfinite(z) & (z >= min_range) & (z <= max_range)
    z = z[valid]
    return np.column_stack(((u[valid]-cx)*z/fx, (v[valid]-cy)*z/fy, z)).astype(np.float32)


def obstacle_mask(points_camera, camera_translation, camera_rotation,
                  base_translation, base_rotation,
                  min_height=0.14, max_height=1.50, max_forward=2.6):
    """Preserve version1's *implemented* 0.14m cutoff (not its 0.24m comment).

    Return camera-point mask, low-debris flag and posture validity. The masks are
    evaluated in map/level-yaw coordinates, not the pitching body frame.
    """
    rc, rb = rotation_matrix(camera_rotation), rotation_matrix(base_rotation)
    if rb[2, 2] < 0.97:
        return np.zeros(len(points_camera), dtype=bool), False, False
    world = points_camera @ rc.T + np.asarray(camera_translation)
    delta = world - np.asarray(base_translation)
    yaw = math.atan2(rb[1, 0], rb[0, 0])
    c, s = math.cos(yaw), math.sin(yaw)
    x = c*delta[:, 0] + s*delta[:, 1]
    y = -s*delta[:, 0] + c*delta[:, 1]
    z = world[:, 2]
    not_self = (x > 0.28) | (np.abs(y) > 0.28)
    obstacles = (not_self & (z >= min_height) & (z <= max_height)
                 & (x > 0.22) & (x < max_forward))
    rough = (not_self & (z >= 0.07) & (z < min_height)
             & (x > 0.25) & (x < 1.35) & (np.abs(y) <= 0.32))
    return obstacles, bool(np.count_nonzero(rough) >= 8), True


def grid_centers(width, height, resolution, origin):
    """Map-frame coordinates for cell centers; origin is (x, y, yaw)."""
    if width <= 0 or height <= 0 or not math.isfinite(resolution) or resolution <= 0:
        raise ValueError("invalid grid geometry")
    y, x = np.mgrid[:height, :width]
    x, y = (x+0.5)*resolution, (y+0.5)*resolution
    ox, oy, yaw = origin
    c, s = math.cos(yaw), math.sin(yaw)
    return ox + c*x-s*y, oy+s*x+c*y


def sample_costmap(costmap, cost_resolution, cost_origin, x, y):
    """Nearest-cell sampling; outside cells are unknown, never clipped to an edge."""
    if cost_resolution <= 0:
        raise ValueError("invalid costmap resolution")
    ox, oy, yaw = cost_origin
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = x-ox, y-oy
    gx = np.floor((c*dx+s*dy)/cost_resolution).astype(np.int64)
    gy = np.floor((-s*dx+c*dy)/cost_resolution).astype(np.int64)
    h, w = costmap.shape
    valid = (gx >= 0) & (gx < w) & (gy >= 0) & (gy < h)
    result = np.full(x.shape, -1, np.int16)
    result[valid] = costmap[gy[valid], gx[valid]]
    return result


def keepout_mask(width, height, resolution, origin, bounds, margin=0.45):
    xmin, xmax, ymin, ymax = map(float, bounds)
    if (not all(map(math.isfinite, (*bounds, margin))) or margin < 0
            or xmin+margin >= xmax-margin or ymin+margin >= ymax-margin):
        raise ValueError("invalid exploration bounds/margin")
    x, y = grid_centers(width, height, resolution, origin)
    safe = (x >= xmin+margin) & (x <= xmax-margin) & (y >= ymin+margin) & (y <= ymax-margin)
    return np.where(safe, 0, 100).astype(np.int8)


def info_origin(info):
    p, q = info.origin.position, info.origin.orientation
    r = rotation_matrix((q.x, q.y, q.z, q.w))
    return float(p.x), float(p.y), math.atan2(r[1, 0], r[0, 0])
