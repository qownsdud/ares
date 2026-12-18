"""Check synthetic temperatures and geometry without ROS or a GPU."""

import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "isaac_sim" / "scripts"))
from thermal_display import FireProjection, compose, pair, project_fire, project_people


class ThermalTests(unittest.TestCase):
    def setUp(self):
        self.depth = np.full((240, 320), 4, np.float32)
        self.cloud = np.array([[[0, 0, 1, 1], [0.04, 0.04, 1, 0.8]]], np.float32)
        self.k = (168, 168, 160, 120)

    def test_background_shading_does_not_change_celsius(self):
        self.depth[:100] = np.inf
        self.depth[30, 20] = np.nan
        heat, temp, person, fire = compose(self.depth.shape, self.depth, [], [])
        self.assertFalse(person.any() or fire.any())
        self.assertTrue((temp == 40).all())
        self.assertFalse(np.array_equal(heat[10], heat[160]))
        rgb = np.full_like(heat, [0, 140, 255])
        view = pair(rgb, heat, False, False, True)
        np.testing.assert_array_equal(view[26:-28, 320:], heat)

    def test_occlusion(self):
        self.assertFalse(project_fire(self.cloud, self.k, self.depth * 0.1))
        self.assertFalse(project_fire(-self.cloud, self.k, self.depth))
        self.assertFalse(project_fire(None, self.k, self.depth))
        self.assertFalse(project_fire(self.cloud, self.k, None))

    def test_masks_and_overlap(self):
        fires = project_fire(self.cloud, self.k, self.depth)
        person = np.zeros_like(self.depth, bool)
        person[64:112, 160:163] = True
        k = np.ones((17, 3))
        k[:, :2] = [161, 82]
        k[11:13, 1] = 104
        heat, temp, human, fire = compose(
            self.depth.shape, self.depth, fires, [(person, k, 0.99)]
        )
        self.assertEqual(temp.dtype, np.float32)
        self.assertTrue(np.isfinite(temp).all())
        self.assertTrue(fire.any() and human.any())
        self.assertFalse((fire & human).any())
        self.assertTrue((temp[~fire & ~human] == 40).all())
        self.assertTrue(np.all((temp[human] >= 29.9) & (temp[human] <= 34)))
        self.assertTrue(180 <= temp[fire].min() <= temp[fire].max() <= 1000)

    def test_fire_not_misclassified_as_person(self):
        fires = project_fire(self.cloud, self.k, self.depth)
        fake = [(fires[0][0], np.ones((17, 3)), 0.81)]
        _, _, human, fire = compose(self.depth.shape, self.depth, fires, fake)
        self.assertTrue(fire.any())
        self.assertFalse(human.any())

    def test_actor_keeps_clothing_when_pose_is_missing(self):
        mask = np.zeros_like(self.depth, bool)
        mask[80:170, 95:114] = True
        _, temp, person, _ = compose(
            self.depth.shape, self.depth, [], [(mask, None, None)]
        )
        np.testing.assert_array_equal(person, mask)
        self.assertTrue(((temp[person] >= 29.9) & (temp[person] <= 30.8)).all())
        self.assertGreater(float(np.ptp(temp[person])), 0.5)

    def test_actor_depth_match(self):
        actor = self.cloud.copy()
        actor[0, :, 3] = 2
        depth = np.ones_like(self.depth)
        depth[:, :160] = 0.45
        depth[125:, :] = 3
        masks = project_people(actor, self.k, depth)
        self.assertEqual(masks[120, 160], 2)
        self.assertFalse(masks[:, :160].any())
        self.assertFalse(masks[125:, :].any())
        self.assertFalse(project_people(actor, self.k, self.depth).any())

    def test_hot_surfaces_and_people_have_ordered_bands(self):
        # Back-projected pixels on the same wall are 4/168 m apart.
        cloud = np.array([[[0, 0, 4, 0.9]]], np.float32)
        depth = self.depth.copy()
        depth[120, 150:153] = [9, np.inf, np.nan]
        fires = project_fire(cloud, self.k, depth)
        person = np.zeros_like(depth, bool)
        person[115:125, 174:180] = True
        heat, temp, human, fire = compose(
            depth.shape, depth, fires, [(person, None, None)]
        )
        self.assertTrue(np.all(temp[human] <= 34))
        self.assertTrue(np.all(temp[fire] >= 180))
        self.assertTrue(np.all(temp[120, 150:153] == 40))
        self.assertTrue(140 >= temp[120, 171] > temp[120, 200] > temp[120, 240] > 40)
        self.assertEqual(temp[120, 244], 40)
        self.assertEqual(temp[120, 250], 40)
        brightness = heat @ np.array([0.114, 0.587, 0.299])
        groups = (human, temp == 40, (temp > 40) & ~fire, fire)
        for cooler, hotter in zip(groups, groups[1:]):
            self.assertLess(brightness[cooler].max(), brightness[hotter].min())
        repeated = compose(depth.shape, depth, fires + fires, [(person, None, None)])
        np.testing.assert_equal(temp, repeated[1])

    def test_standalone_falloff_and_empty_scene(self):
        mask = np.zeros_like(self.depth, bool)
        mask[100:140, 150:170] = True
        _, temp, _, fire = compose(mask.shape, None, [FireProjection(mask, None)], [])
        self.assertTrue(temp[120, 160] > temp[120, 180] > temp[120, 200] > 40)
        self.assertEqual(temp[120, 260], 40)
        self.assertTrue(np.all(temp[fire] >= 180))
        empty = compose(mask.shape, None, [], [])[1]
        self.assertTrue(np.all(empty == 40))
