"""Single-person, RGB-driven synthetic surface temperatures for the Go2 demo."""

import cv2
import numpy as np

GAMMA = np.uint8(255 * (np.arange(256) / 255) ** 0.45)
CLOTHING, CHEST, FACE = 29.9, 30.8, 34.0


def locate(image, pose, segment):
    corrected = cv2.LUT(image, GAMMA)
    # Retry both possible head directions only if the native view fails.
    for turn in (0, -1, 1):
        view = np.ascontiguousarray(np.rot90(corrected, turn))
        result = pose(view, conf=0.35, verbose=False)[0]
        if not len(result):
            continue
        masks = segment(view, classes=[0], conf=0.10, retina_masks=True, verbose=False)[
            0
        ]
        if masks.masks is None:
            continue
        for k, score in zip(
            result.keypoints.data.cpu().numpy(), result.boxes.conf.tolist()
        ):
            valid = k[:, 2] > 0.45
            if valid.sum() < 6 or valid[[5, 6, 11, 12]].sum() < 3:
                continue
            x, y = np.rint(k[valid, :2]).astype(int).T
            x = x.clip(0, view.shape[1] - 1)
            y = y.clip(0, view.shape[0] - 1)
            for raw in masks.masks.data.cpu().numpy():
                _, labels = cv2.connectedComponents(raw.astype("uint8"))
                votes = np.bincount(labels[y, x])
                if len(votes) < 2 or max(votes[1:]) < 0.65 * len(x):
                    continue
                mask = np.rot90(labels == 1 + votes[1:].argmax(), -turn)
                if turn == -1:
                    k[:, :2] = np.column_stack((k[:, 1], image.shape[0] - 1 - k[:, 0]))
                if turn == 1:
                    k[:, :2] = np.column_stack((image.shape[1] - 1 - k[:, 1], k[:, 0]))
                return mask, k, score
    return np.zeros(image.shape[:2], bool), None, 0.0


def paint(mask, k, temp, heat, overlay):
    if k is None:
        return
    y, x = np.where(mask)
    valid = k[:, 2] > 0.45

    def center(ids):
        pts = k[ids]
        return pts[pts[:, 2] > 0.45, :2].mean(0)

    shoulder = center([5, 6])
    hip = center([11, 12])
    scale = max(6, np.linalg.norm(shoulder - hip))

    def bump(point, width):
        return np.exp(
            -0.5 * ((x - point[0]) ** 2 + (y - point[1]) ** 2) / (scale * width) ** 2
        )

    values = CLOTHING + (CHEST - CLOTHING) * bump(0.65 * shoulder + 0.35 * hip, 0.36)
    # No inferred facial hotspot if eyes and nose are occluded.
    if k[0, 2] >= 0.60 and valid[1:3].any():
        values = np.maximum(
            values, CLOTHING + (FACE - CLOTHING) * bump(center([0, 1, 2]), 0.135)
        )
    temp[mask] = values
    colors = cv2.applyColorMap(
        np.clip((values - 22) * 255 / 16, 0, 255).astype("uint8"), cv2.COLORMAP_OCEAN
    )
    heat[mask] = colors.reshape(-1, 3)
    for a, b in [
        (5, 6),
        (5, 7),
        (6, 8),
        (7, 9),
        (8, 10),
        (5, 11),
        (6, 12),
        (11, 12),
        (11, 13),
        (12, 14),
        (13, 15),
        (14, 16),
    ]:
        if valid[a] and valid[b]:
            cv2.line(
                overlay,
                tuple(k[a, :2].astype(int)),
                tuple(k[b, :2].astype(int)),
                (255, 205, 40),
                1,
                cv2.LINE_AA,
            )
    for p in k[valid]:
        cv2.circle(overlay, tuple(p[:2].astype(int)), 3, (40, 240, 255), -1)
