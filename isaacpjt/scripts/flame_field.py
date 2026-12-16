"""Synthetic apparent temperatures within the visible YOLO silhouette."""

import numpy as np


def field(mask, bgr=None, *, smooth_edges=False):
    temp = np.full(mask.shape, np.nan, np.float32)
    y, x = np.nonzero(mask)
    if not y.size:
        return temp
    left = mask.argmax(axis=1)[y]
    right = mask.shape[1] - 1 - mask[:, ::-1].argmax(axis=1)[y]
    if smooth_edges:
        # A split tongue entering a scanline should not shift both hot bands abruptly.
        import cv2

        edges = np.column_stack(
            (mask.argmax(axis=1), mask.shape[1] - 1 - mask[:, ::-1].argmax(axis=1))
        )
        valid = mask.any(axis=1).astype(np.float32)[:, None]

        def blur(values):
            return cv2.GaussianBlur(values, (1, 49), 8)

        left, right = (blur(edges * valid)[y] / blur(valid)[y]).T
    r = np.minimum(1, abs(2 * x - left - right) / np.maximum(right - left, 1))
    h = (y.max() - y) / max(1, np.ptp(y))
    gain = np.exp(-0.5 * ((h - 0.35) / 0.30) ** 2) * (
        0.45 + 0.55 * np.exp(-0.5 * ((r - 0.6) / 0.25) ** 2)
    )
    if bgr is None:
        temp[y, x] = 22 + 978 * gain
        return temp
    # Soft modulation by visible flame color, not a radiometric calibration.
    b, g, red = bgr[y, x].astype("f").T
    strength = np.clip((red - b) / 100, 0, 1) * np.clip(g / 210, 0, 1)
    temp[y, x] = 22 + 978 * gain * (0.45 + 0.55 * strength)
    return temp
