"""Reproducible randomized WispyFire sites for the hospital main corridor."""

import math
import random

ZONES = {
    "dark": (-19.5, -17.5),
    "medium": (-9.8, -7.2),
    "bright": (-5.4, -3.3),
}
Y_RANGE = (1.45, 2.45)
FIRE_Z = 0.33
MIN_SEPARATION = 1.2
EXISTING_FIRE_SITES = (
    (0.7, 1.65),
    (-2.6, 1.40),
    (-6.4, 2.35),
    (-10.8, 1.55),
    (-15.5, 2.25),
)


def corridor_fire_layout(
    seed: int,
) -> list[tuple[str, str, tuple[float, float, float]]]:
    rng = random.Random(seed)
    chosen: list[tuple[float, float]] = []
    layout: list[tuple[str, str, tuple[float, float, float]]] = []

    for difficulty, (x_min, x_max) in ZONES.items():
        for index in range(1, 3):
            for _ in range(1000):
                x = rng.uniform(x_min, x_max)
                y = rng.uniform(*Y_RANGE)
                if all(
                    math.dist((x, y), point) >= MIN_SEPARATION
                    for point in (*EXISTING_FIRE_SITES, *chosen)
                ):
                    chosen.append((x, y))
                    layout.append(
                        (f"{difficulty}_{index}", difficulty, (x, y, FIRE_Z))
                    )
                    break
            else:
                raise RuntimeError(
                    f"Could not place both WispyFire assets in the {difficulty} zone"
                )
    return layout
