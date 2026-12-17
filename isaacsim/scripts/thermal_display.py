"""Synthetic Celsius values from masks, with geometry shading for display only."""

from typing import NamedTuple

import cv2
import numpy as np
from flame_field import field
from pose_thermal import surface_values

# Synthetic display bands. Keep the hottest clothing cooler than the room,
# and the warmest nearby surface cooler than the dimmest flame edge.
ROOM_C = 40.0
NEAR_MAX_C = 140.0
FLAME_MIN_C = 180.0
FLAME_MAX_C = 1000.0
SPREAD_RADIUS_M = 2.0


class FireProjection(NamedTuple):
    mask: np.ndarray
    strength: np.ndarray | None
    proximity: np.ndarray | None = None


def surface_coordinates(depth, intrinsics):
    """Back-project DistanceToImagePlane (metres) in the camera optical frame."""
    fx, fy, cx, cy = intrinsics
    h, w = depth.shape
    z = np.where(np.isfinite(depth) & (depth > 0), depth, 0).astype(np.float32)
    x = z * ((np.arange(w, dtype=np.float32) - cx) / fx)
    y = z * ((np.arange(h, dtype=np.float32)[:, None] - cy) / fy)
    return x, y, z


def spread(surfaces, center):
    """Smooth finite falloff with zero slope at the source and the boundary."""
    x, y, z = surfaces
    dx, dy, dz = center
    d2 = (x - dx) ** 2 + (y - dy) ** 2 + (z - dz) ** 2
    gain = np.maximum(1 - d2 / (SPREAD_RADIUS_M**2), 0) ** 2
    gain[z <= 0] = 0
    return gain


def backdrop(depth, shape):
    """Preserve room contours within a palette band above all human pixels."""
    h, w = shape
    if depth is None:
        return np.full(shape, 84, np.uint8)
    small = cv2.resize(depth, (160, 120), interpolation=cv2.INTER_NEAREST)
    valid = np.isfinite(small) & (small > 0)
    small[~valid] = 15
    inverse = 1 / (1 + 0.31 * small)
    detail = inverse - cv2.GaussianBlur(inverse, (9, 9), 2)
    shade = np.clip(61 + 41 * inverse + 120 * detail, 62, 102).astype(np.uint8)
    return cv2.resize(shade, (w, h), interpolation=cv2.INTER_LINEAR)


def compose(shape, depth, fires, people):
    """Map RGB-independent temperatures and use ordered Inferno colour bands."""
    indices = backdrop(depth, shape)
    gain = np.zeros(shape, np.float32)
    foreground = np.zeros(shape, bool)
    for fire in fires:
        if not fire.mask.any():
            continue
        foreground |= fire.mask
        if fire.proximity is None:
            # Standalone segmentation mode has no 3D Flow positions.
            distance = cv2.distanceTransform(
                (~fire.mask).astype(np.uint8), cv2.DIST_L2, 3
            )
            radius = min(shape) * 0.24
            proximity = np.maximum(1 - (distance / radius) ** 2, 0) ** 2
        else:
            proximity = fire.proximity
        np.maximum(gain, proximity, out=gain)

    temp = ROOM_C + (NEAR_MAX_C - ROOM_C) * gain
    near = temp > ROOM_C
    indices[near] = 103 + 80 * np.sqrt(gain[near])
    for mask, strength, _ in fires:
        if not mask.any():
            continue
        x, y, w, h = cv2.boundingRect(mask.astype(np.uint8))
        roi = np.s_[y : y + h, x : x + w]
        local = mask[roi]
        profile = (field(local, smooth_edges=True)[local] - 22) / 978
        if strength is not None:
            profile = 0.42 * profile + 0.58 * np.clip(strength[mask] / 1.5, 0, 1)
        values = FLAME_MIN_C + (FLAME_MAX_C - FLAME_MIN_C) * np.clip(profile, 0, 1)
        temp[roi][local] = np.maximum(temp[roi][local], values)
    indices[foreground] = np.interp(
        temp[foreground], [FLAME_MIN_C, 450, 750, FLAME_MAX_C], [193, 215, 237, 255]
    )
    human = np.zeros(shape, bool)
    for mask, k, score in people:
        # Standalone pose estimates can mistake a flame for a person.
        if score is not None and (mask & foreground).sum() > 0.20 * mask.sum():
            continue
        mask = mask & ~foreground
        if not mask.any():
            continue
        values = surface_values(mask, k)
        temp[mask] = values
        indices[mask] = np.clip(13 + (values - 29.9) * 9, 13, 50)
        human |= mask
    heat = cv2.applyColorMap(indices, cv2.COLORMAP_INFERNO)
    return heat, temp, human, foreground


def pair(rgb, heat, person, fire, has_depth):
    h, w = rgb.shape[:2]
    result = cv2.copyMakeBorder(
        np.hstack((rgb, heat)), 26, 28, 0, 0, cv2.BORDER_CONSTANT, value=(37, 24, 13)
    )
    for text, x, y, colour in [
        ("GO2  /  FRONT RGB", 10, 18, (240, 225, 210)),
        ("SYNTHETIC THERMAL", w + 10, 18, (240, 225, 210)),
        (
            f"ROOM {ROOM_C:.0f} C  /  " + ("DEPTH" if has_depth else "NO DEPTH"),
            10,
            h + 45,
            (220, 202, 190),
        ),
        ("PERSON " + ("ON" if person else "--"), w + 10, h + 45, (178, 126, 255)),
        ("FIRE " + ("ON" if fire else "--"), w + 155, h + 45, (80, 207, 255)),
    ]:
        cv2.putText(
            result, text, (x, y), cv2.FONT_HERSHEY_SIMPLEX, 0.47, colour, 1, cv2.LINE_AA
        )
    return result


def project_fire(cloud, intrinsics, depth):
    """Splat visible Flow strand samples, keeping the emitter layers separate."""
    if cloud is None or intrinsics is None or depth is None:
        return []
    h, w = depth.shape
    fx, fy, cx, cy = intrinsics
    fires = []
    surfaces = None
    for row in cloud:
        pts = row[(row[:, 2] > 0.08) & np.isfinite(row).all(axis=1)]
        if not len(pts):
            continue
        u, v, z, power = pts.T
        x = np.rint(cx + fx * u / z).astype(int)
        y = np.rint(cy + fy * v / z).astype(int)
        inside = (x >= 0) & (x < w) & (y >= 0) & (y < h)
        x, y, z, power = x[inside], y[inside], z[inside], power[inside]
        visible = depth[y, x] + 0.06 >= z
        if not visible.any():
            continue
        x, y, z, power = x[visible], y[visible], z[visible], power[visible]
        strength = np.zeros((h, w), np.float32)
        np.maximum.at(strength, (y, x), power)
        radius = int(np.clip(round(fx * 0.045 / np.median(z)), 1, 10))
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * radius + 1,) * 2)
        strength = cv2.GaussianBlur(
            cv2.dilate(strength, kernel), (0, 0), max(0.65, radius * 0.6)
        )
        mask = (strength > 0.08) & (depth + 0.06 >= z.min())
        if mask.sum() >= 8:
            if surfaces is None:
                surfaces = surface_coordinates(depth, intrinsics)
            # Anchor the gradient to the whole asset, even when partially cropped.
            center = pts[:, :3].mean(axis=0)
            fires.append(FireProjection(mask, strength, spread(surfaces, center)))
    return fires


def project_people(cloud, intrinsics, depth):
    if cloud is None or intrinsics is None or depth is None:
        return None
    h, w = depth.shape
    fx, fy, cx, cy = intrinsics
    out = np.zeros((h, w), np.uint8)
    pts = cloud[0]
    pts = pts[pts[:, 2] > 0.08]
    for label in np.unique(pts[:, 3]):
        u, v, z, _ = pts[pts[:, 3] == label].T
        x = np.rint(cx + fx * u / z).astype(int)
        y = np.rint(cy + fy * v / z).astype(int)
        valid = (x >= 0) & (x < w) & (y >= 0) & (y < h)
        if not valid.any():
            continue
        x, y, z = x[valid], y[valid], z[valid]
        radius = int(np.clip(round(fx * 0.045 / np.median(z)), 2, 12))
        low = np.full((h, w), np.inf, np.float32)
        high = np.zeros((h, w), np.float32)
        np.minimum.at(low, (y, x), z)
        np.maximum.at(high, (y, x), z)
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * radius + 1,) * 2)
        lo = cv2.erode(low, kernel)
        hi = cv2.dilate(high, kernel)
        mask = (hi > 0) & (depth >= lo - 0.065) & (depth <= hi + 0.065)
        if mask.sum() >= 14:
            out[mask] = int(label)
    return out
