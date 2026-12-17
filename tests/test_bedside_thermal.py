import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "integration"))
from bedside_fire_utils import choose_bed_paths, parse_fire_positions
from thermal_field import (
    accepted_instance_indices,
    accepted_instance_mask,
    combined_thermal_rgb,
    fire_thermal_rgb,
    person_temperature,
)


class BedsideFireSelectionTests(unittest.TestCase):
    def test_seed_selects_a_repeatable_unique_subset(self):
        paths = ["/bed/c", "/bed/a", "/bed/b", "/bed/a"]

        first = choose_bed_paths(paths, 2, seed=17)
        second = choose_bed_paths(paths, 2, seed=17)

        self.assertEqual(first, second)
        self.assertEqual(len(first), 2)
        self.assertEqual(len(set(first)), 2)

    def test_count_is_capped_by_available_beds(self):
        self.assertEqual(
            choose_bed_paths(["/bed/one"], 5, seed=1), ["/bed/one"]
        )
        self.assertEqual(choose_bed_paths(["/bed/one"], 0), [])
        with self.assertRaises(ValueError):
            choose_bed_paths(["/bed/one"], -1)

    def test_world_fire_positions_parse_surface_coordinates(self):
        self.assertEqual(
            parse_fire_positions("1.2, 0.8, 0.0; -2,3,0.7"),
            [(1.2, 0.8, 0.0), (-2.0, 3.0, 0.7)],
        )
        self.assertEqual(parse_fire_positions(""), [])

    def test_invalid_world_fire_positions_are_rejected(self):
        for value in ("1,2", "1,2,nan", "x,0,1"):
            with self.subTest(value=value), self.assertRaises(ValueError):
                parse_fire_positions(value)


class ThermalFieldTests(unittest.TestCase):
    def test_detection_indices_match_the_masks_used_for_thermal_rendering(self):
        masks = np.zeros((2, 10, 10), dtype=np.float32)
        masks[0, 1:4, 1:4] = 1
        masks[1, 4:9, 4:9] = 1

        indices = accepted_instance_indices(
            masks,
            np.array([0.75, 0.95]),
            confidence_threshold=0.60,
            max_area_fraction=0.20,
        )

        self.assertEqual(indices, [0])

    def test_only_confident_reasonably_sized_instance_masks_are_accepted(self):
        masks = np.zeros((3, 20, 20), dtype=np.float32)
        masks[0, 2:6, 2:6] = 1
        masks[1, 8:12, 8:12] = 1
        masks[2, :12, :12] = 1

        accepted = accepted_instance_mask(
            masks,
            np.array([0.75, 0.50, 0.95]),
            confidence_threshold=0.60,
            max_area_fraction=0.20,
        )

        expected = np.zeros((20, 20), dtype=bool)
        expected[2:6, 2:6] = True
        np.testing.assert_array_equal(accepted, expected)

    def test_invalid_detection_metadata_fails_explicitly(self):
        with self.assertRaises(ValueError):
            accepted_instance_mask(
                np.zeros((1, 4, 4)),
                np.array([]),
                confidence_threshold=0.6,
                max_area_fraction=0.2,
            )

    def test_fire_heatmap_uses_only_detected_instance_mask(self):
        mask = np.zeros((3, 4), dtype=bool)
        mask[1, 1] = True

        heat = fire_thermal_rgb(mask)

        self.assertEqual(heat.shape, (3, 4, 3))
        self.assertTrue(np.any(heat[1, 1]))
        self.assertFalse(np.any(heat[~mask]))

    def test_no_detected_objects_produce_a_black_thermal_frame(self):
        empty = np.zeros((8, 8), dtype=bool)

        heat = combined_thermal_rgb(empty, empty)

        self.assertFalse(np.any(heat))

    def test_person_has_visible_class_specific_temperature_gradient(self):
        mask = np.ones((30, 8), dtype=bool)

        temp = person_temperature(mask)
        heat = combined_thermal_rgb(
            np.zeros_like(mask),
            mask,
        )

        self.assertGreater(float(np.nanmax(temp) - np.nanmin(temp)), 2.0)
        self.assertGreater(np.unique(heat.reshape(-1, 3), axis=0).shape[0], 2)
        self.assertTrue(np.all((temp[mask] >= 29.5) & (temp[mask] <= 35.6)))

    def test_flame_palette_wins_where_person_and_fire_masks_overlap(self):
        bgr = np.zeros((3, 3, 3), dtype=np.uint8)
        fire = np.zeros((3, 3), dtype=bool)
        person = np.zeros((3, 3), dtype=bool)
        fire[1, 1] = True
        person[1, 1] = True

        combined = combined_thermal_rgb(fire, person)
        fire_only = fire_thermal_rgb(fire)

        np.testing.assert_array_equal(combined[1, 1], fire_only[1, 1])


if __name__ == "__main__":
    unittest.main()
