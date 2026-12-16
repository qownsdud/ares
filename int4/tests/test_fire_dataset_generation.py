import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "isaacpjt" / "scripts"))
from generate_bedside_fire_dataset import (
    NoVisibleFireError,
    _copy_hard_negative_images,
    collect_hard_negative_images,
    collect_source_split,
    fire_rgb_labels,
    flip_segmentation_labels,
    split_hard_negative_images,
    validate_segmentation_labels,
)


class FireDatasetGenerationTests(unittest.TestCase):
    def test_source_split_separates_positive_and_empty_labels(self):
        with tempfile.TemporaryDirectory() as temporary_dir:
            root = Path(temporary_dir)
            for directory in ("images/train", "labels/train"):
                (root / directory).mkdir(parents=True)
            (root / "images/train/fire.png").touch()
            (root / "images/train/empty.png").touch()
            (root / "labels/train/fire.txt").write_text(
                "0 0.1 0.2 0.4 0.2 0.4 0.5\n",
                encoding="utf-8",
            )
            (root / "labels/train/empty.txt").write_text("", encoding="utf-8")

            positives, empty_labels = collect_source_split(root, "train")

        self.assertEqual([sample.image.stem for sample in positives], ["fire"])
        self.assertEqual([sample.image.stem for sample in empty_labels], ["empty"])

    def test_horizontal_flip_mirrors_polygon_x_coordinates(self):
        labels = "0 0.1 0.2 0.4 0.2 0.4 0.5"

        flipped = flip_segmentation_labels(labels)

        self.assertEqual(flipped, "0 0.900000 0.200000 0.600000 0.200000 0.600000 0.500000")

    def test_invalid_segmentation_coordinates_are_rejected(self):
        with self.assertRaises(ValueError):
            validate_segmentation_labels("0 1.2 0.2 0.4 0.2 0.4 0.5")

    def test_simulated_blue_and_orange_flames_get_segmentation_polygons(self):
        import numpy as np

        image = np.zeros((480, 640, 3), dtype=np.uint8)
        image[180:230, 220:260] = (220, 110, 10)
        image[210:245, 330:360] = (8, 70, 220)

        labels, labeled_pixels = fire_rgb_labels(image)

        validate_segmentation_labels(labels)
        self.assertEqual(len(labels.splitlines()), 2)
        self.assertGreater(labeled_pixels, 0)

    def test_simulated_positive_without_fire_colors_is_rejected(self):
        import numpy as np

        with self.assertRaises(NoVisibleFireError):
            fire_rgb_labels(np.zeros((480, 640, 3), dtype=np.uint8))

    def test_orange_only_scene_is_not_mislabeled_as_blue_base_fire(self):
        import numpy as np

        image = np.zeros((480, 640, 3), dtype=np.uint8)
        image[180:230, 220:260] = (220, 110, 10)

        with self.assertRaises(NoVisibleFireError):
            fire_rgb_labels(image)

    def test_hard_negative_images_split_deterministically_without_overlap(self):
        with tempfile.TemporaryDirectory() as temporary_dir:
            root = Path(temporary_dir)
            images = []
            for name in ("a.png", "b.jpg", "c.jpeg", "ignored.txt"):
                path = root / name
                path.touch()
                if path.suffix != ".txt":
                    images.append(path)

            collected = collect_hard_negative_images(root)
            first = split_hard_negative_images(collected, 0.2, seed=42)
            second = split_hard_negative_images(collected, 0.2, seed=42)

        self.assertEqual(first, second)
        self.assertEqual(set(first["train"]) | set(first["val"]), set(images))
        self.assertFalse(set(first["train"]) & set(first["val"]))
        self.assertEqual(len(first["val"]), 1)

    def test_hard_negative_capture_requires_train_and_validation_examples(self):
        with tempfile.TemporaryDirectory() as temporary_dir:
            root = Path(temporary_dir)
            (root / "single.png").touch()

            with self.assertRaises(RuntimeError):
                collect_hard_negative_images(root)

    def test_captured_hard_negatives_are_copied_with_empty_labels(self):
        from PIL import Image

        with tempfile.TemporaryDirectory() as temporary_dir:
            root = Path(temporary_dir)
            source = root / "source"
            destination = root / "dataset"
            source.mkdir()
            image_path = source / "vending.png"
            Image.new("RGB", (4, 3), color=(100, 120, 140)).save(image_path)

            _copy_hard_negative_images(destination, "train", [image_path])

            copied = destination / "images/train/captured_negative_0000.png"
            label = destination / "labels/train/captured_negative_0000.txt"
            self.assertTrue(copied.is_file())
            self.assertEqual(label.read_text(encoding="utf-8"), "")


if __name__ == "__main__":
    unittest.main()
