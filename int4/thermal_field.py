"""Synthetic class-specific temperature maps for segmented people and flames."""

import cv2
import numpy as np


def accepted_instance_indices(
    masks, confidences, confidence_threshold, max_area_fraction
):
    masks = np.asarray(masks)
    confidences = np.asarray(confidences)
    if masks.ndim != 3:
        raise ValueError("instance masks must have shape (N, height, width)")
    if confidences.ndim != 1 or confidences.shape[0] != masks.shape[0]:
        raise ValueError("each instance mask must have exactly one confidence score")
    if not 0 <= confidence_threshold <= 1:
        raise ValueError("confidence_threshold must be between 0 and 1")
    if not 0 < max_area_fraction <= 1:
        raise ValueError("max_area_fraction must be in (0, 1]")

    frame_area = masks.shape[1] * masks.shape[2]
    accepted = []
    for index, (mask, confidence) in enumerate(zip(masks, confidences)):
        instance = mask > 0.5
        area_fraction = np.count_nonzero(instance) / frame_area
        if (
            confidence >= confidence_threshold
            and 0 < area_fraction <= max_area_fraction
        ):
            accepted.append(index)
    return accepted


def accepted_instance_mask(masks, confidences, confidence_threshold, max_area_fraction):
    masks = np.asarray(masks)
    indices = accepted_instance_indices(
        masks, confidences, confidence_threshold, max_area_fraction
    )
    if not indices:
        return np.zeros(masks.shape[1:], dtype=bool)
    return np.any(masks[indices] > 0.5, axis=0)


def fire_thermal_rgb(mask):
    temp = np.full(mask.shape, np.nan, np.float32)
    y, x = np.nonzero(mask)
    if y.size:
        left = mask.argmax(axis=1)[y]
        right = mask.shape[1] - 1 - mask[:, ::-1].argmax(axis=1)[y]
        relative_x = np.minimum(
            1, abs(2 * x - left - right) / np.maximum(right - left, 1)
        )
        relative_y = (y.max() - y) / max(1, np.ptp(y))
        gain = np.exp(-0.5 * ((relative_y - 0.35) / 0.30) ** 2) * (
            0.45
            + 0.55 * np.exp(-0.5 * ((relative_x - 0.6) / 0.25) ** 2)
        )
        temp[y, x] = 22 + 978 * gain
    scale = np.nan_to_num((temp - 22) / 978)
    heat = cv2.applyColorMap((255 * scale).astype("uint8"), cv2.COLORMAP_INFERNO)
    heat[~mask] = 0
    return cv2.cvtColor(heat, cv2.COLOR_BGR2RGB)


def person_temperature(mask):
    """Assign illustrative 29.5-35.6 C gradients independently to each person."""
    temp = np.full(mask.shape, np.nan, np.float32)
    count, labels, _, _ = cv2.connectedComponentsWithStats(
        mask.astype("uint8"), connectivity=8
    )
    for label in range(1, count):
        y, x = np.where(labels == label)
        if not y.size:
            continue
        vertical = (y - y.min()) / max(1, np.ptp(y))
        temp[y, x] = (
            29.5
            + 5.0 * np.exp(-0.5 * ((vertical - 0.08) / 0.064) ** 2)
            + 1.1 * np.exp(-0.5 * ((vertical - 0.33) / 0.16) ** 2)
        )
    return temp


def person_thermal_rgb(mask):
    temp = person_temperature(mask)
    scale = np.nan_to_num(np.clip((temp - 22) / 16, 0, 1))
    heat = cv2.applyColorMap((255 * scale).astype("uint8"), cv2.COLORMAP_OCEAN)
    heat[~mask] = 0
    return cv2.cvtColor(heat, cv2.COLOR_BGR2RGB)


def combined_thermal_rgb(fire_mask, person_mask):
    """Render separate person/fire palettes; fire takes priority where masks overlap."""
    person_mask = person_mask & ~fire_mask
    heat = fire_thermal_rgb(fire_mask)
    person_heat = person_thermal_rgb(person_mask)
    heat[person_mask] = person_heat[person_mask]
    return heat
