"""Pure helpers for selecting mattress fire locations."""

import math
import random


def choose_bed_paths(paths, count, seed=None):
    candidates = sorted(set(paths))
    if count < 0:
        raise ValueError("bed fire count must be non-negative")
    if count == 0 or not candidates:
        return []
    rng = random.Random(seed)
    return sorted(rng.sample(candidates, min(count, len(candidates))))


def parse_fire_positions(value):
    positions = []
    for entry in value.split(";"):
        if not entry.strip():
            continue
        parts = entry.split(",")
        if len(parts) != 3:
            raise ValueError("fire positions must use x,y,z coordinates")
        try:
            position = tuple(float(part.strip()) for part in parts)
        except ValueError as exc:
            raise ValueError(f"invalid fire position: {entry!r}") from exc
        if not all(math.isfinite(coordinate) for coordinate in position):
            raise ValueError(f"fire position must be finite: {entry!r}")
        positions.append(position)
    return positions
