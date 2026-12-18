import sys
import unittest
from math import dist
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "isaac_sim" / "scripts"))
from wispy_fire_layout import (
    EXISTING_FIRE_SITES,
    FIRE_Z,
    MIN_SEPARATION,
    ZONES,
    corridor_fire_layout,
)


class CorridorFireLayoutTests(unittest.TestCase):
    def test_places_two_separated_fires_in_each_zone(self):
        layout = corridor_fire_layout(42)

        self.assertEqual(len(layout), 6)
        for difficulty, (x_min, x_max) in ZONES.items():
            fires = [item for item in layout if item[1] == difficulty]
            self.assertEqual(len(fires), 2)
            for _, _, (x, y, z) in fires:
                self.assertGreaterEqual(x, x_min)
                self.assertLessEqual(x, x_max)
                self.assertGreaterEqual(y, 1.45)
                self.assertLessEqual(y, 2.45)
                self.assertEqual(z, FIRE_Z)
                self.assertTrue(
                    all(
                        dist((x, y), existing) >= MIN_SEPARATION
                        for existing in EXISTING_FIRE_SITES
                    )
                )

        positions = [item[2][:2] for item in layout]
        for index, position in enumerate(positions):
            self.assertTrue(
                all(
                    dist(position, other) >= MIN_SEPARATION
                    for other in positions[index + 1 :]
                )
            )

    def test_seed_reproduces_layout(self):
        self.assertEqual(corridor_fire_layout(42), corridor_fire_layout(42))
        self.assertNotEqual(corridor_fire_layout(42), corridor_fire_layout(43))


if __name__ == "__main__":
    unittest.main()
