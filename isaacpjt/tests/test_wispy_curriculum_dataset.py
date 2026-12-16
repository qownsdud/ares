import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import generate_wispy_curriculum_dataset as dataset


class FireLabelTests(unittest.TestCase):
    def test_extracts_polygons_from_visible_orange_and_blue_fire(self):
        rgb = np.zeros((480, 640, 3), dtype=np.uint8)
        rgb[170:320, 245:395] = (245, 100, 8)
        rgb[285:310, 285:355] = (20, 70, 220)

        labels, mask, stats = dataset.fire_rgb_labels(rgb)

        self.assertTrue(labels.startswith("0 "))
        self.assertGreater(stats["orange_pixels"], 0)
        self.assertGreater(stats["blue_pixels"], 0)
        self.assertGreater(int(mask.sum()), 60)
        for value in map(float, labels.split()[1:]):
            self.assertGreaterEqual(value, 0.0)
            self.assertLessEqual(value, 1.0)

    def test_rejects_empty_negative_frame_as_positive(self):
        rgb = np.zeros((480, 640, 3), dtype=np.uint8)

        with self.assertRaises(dataset.FireLabelError):
            dataset.fire_rgb_labels(rgb)

    def test_curriculum_moves_from_easy_to_hard(self):
        self.assertEqual(dataset.difficulty_for_view(0, 10).name, "easy")
        self.assertEqual(dataset.difficulty_for_view(5, 10).name, "medium")
        self.assertEqual(dataset.difficulty_for_view(9, 10).name, "hard")


if __name__ == "__main__":
    unittest.main()
