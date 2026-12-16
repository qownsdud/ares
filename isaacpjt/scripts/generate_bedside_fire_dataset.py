#!/usr/bin/env python3
"""Build a fire segmentation dataset from existing positives and rendered hard negatives."""

import argparse
from dataclasses import dataclass
from datetime import datetime
import json
import math
from pathlib import Path
import random
import shutil
import sys

import numpy as np

SCRIPT_DIR = Path(__file__).resolve().parent
PROJECT_ROOT = SCRIPT_DIR.parents[1]
SCENE_PATH = PROJECT_ROOT / "isaacpjt" / "scenes" / "hospital_fire_disaster.usd"
POSITIVE_SOURCE = (
    Path.home() / "ares" / "isaacpjt" / "runs" / "bed_thermal" / "labels_wispy"
)
IMAGE_SIZE = (640, 480)


@dataclass(frozen=True)
class SourceSample:
    image: Path
    label: Path
    label_text: str


class NoVisibleFireError(RuntimeError):
    pass


def validate_segmentation_labels(label_text):
    """Validate normalized, single-class YOLO segmentation rows."""
    for line_number, line in enumerate(label_text.splitlines(), start=1):
        values = line.split()
        if not values:
            continue
        if values[0] != "0" or len(values) < 7 or len(values[1:]) % 2:
            raise ValueError(f"Invalid fire segmentation label at line {line_number}")
        coordinates = [float(value) for value in values[1:]]
        if not all(math.isfinite(value) and 0 <= value <= 1 for value in coordinates):
            raise ValueError(f"Out-of-range polygon coordinate at line {line_number}")


def collect_source_split(source_root, split):
    image_dir = source_root / "images" / split
    label_dir = source_root / "labels" / split
    if not image_dir.is_dir() or not label_dir.is_dir():
        raise FileNotFoundError(f"Missing source {split} images or labels under {source_root}")

    positives = []
    empty_labels = []
    image_paths = sorted(
        path
        for path in image_dir.iterdir()
        if path.is_file() and path.suffix.lower() in {".png", ".jpg", ".jpeg"}
    )
    for image_path in image_paths:
        label_path = label_dir / f"{image_path.stem}.txt"
        if not label_path.is_file():
            raise FileNotFoundError(f"Missing segmentation label for {image_path}")
        label_text = label_path.read_text(encoding="utf-8")
        sample = SourceSample(image_path, label_path, label_text)
        if label_text.strip():
            validate_segmentation_labels(label_text)
            positives.append(sample)
        else:
            empty_labels.append(sample)
    if not positives:
        raise RuntimeError(f"No fire-positive images found in source split {split}")
    return positives, empty_labels


def collect_hard_negative_images(source_root):
    if not source_root.is_dir():
        raise FileNotFoundError(f"Hard-negative image directory not found: {source_root}")
    images = sorted(
        path
        for path in source_root.iterdir()
        if path.is_file() and path.suffix.lower() in {".png", ".jpg", ".jpeg"}
    )
    if len(images) < 2:
        raise RuntimeError(
            f"Need at least two hard-negative RGB images for train/validation: {source_root}"
        )
    return images


def split_hard_negative_images(images, val_fraction, seed):
    if len(images) < 2:
        raise ValueError("At least two hard-negative images are required")
    shuffled = list(images)
    random.Random(seed).shuffle(shuffled)
    val_count = min(len(shuffled) - 1, max(1, round(len(shuffled) * val_fraction)))
    return {"train": shuffled[val_count:], "val": shuffled[:val_count]}


def flip_segmentation_labels(label_text):
    flipped = []
    for line in label_text.splitlines():
        values = line.split()
        if not values:
            continue
        coordinates = [float(value) for value in values[1:]]
        coordinates[::2] = [1.0 - x for x in coordinates[::2]]
        flipped.append(
            values[0] + " " + " ".join(f"{value:.6f}" for value in coordinates)
        )
    return "\n".join(flipped)


def augment_positive(image, label_text, rng):
    from PIL import ImageEnhance, ImageOps

    if rng.random() < 0.5:
        image = ImageOps.mirror(image)
        label_text = flip_segmentation_labels(label_text)
    image = ImageEnhance.Brightness(image).enhance(rng.uniform(0.78, 1.25))
    image = ImageEnhance.Contrast(image).enhance(rng.uniform(0.82, 1.20))
    image = ImageEnhance.Color(image).enhance(rng.uniform(0.82, 1.18))
    return image, label_text


def _write_sample(dataset_root, split, name, image, label_text):
    from PIL import Image

    image_dir = dataset_root / "images" / split
    label_dir = dataset_root / "labels" / split
    image_dir.mkdir(parents=True, exist_ok=True)
    label_dir.mkdir(parents=True, exist_ok=True)
    if isinstance(image, Image.Image):
        image.save(image_dir / f"{name}.png")
    else:
        Image.fromarray(image).save(image_dir / f"{name}.png")
    (label_dir / f"{name}.txt").write_text(
        label_text.strip() + "\n" if label_text.strip() else "",
        encoding="utf-8",
    )


def _read_rgb(annotator):
    frame = np.asarray(annotator.get_data())
    if frame.ndim != 3 or frame.shape[:2] != (IMAGE_SIZE[1], IMAGE_SIZE[0]):
        raise RuntimeError(f"Unexpected Replicator RGB shape: {frame.shape}")
    return frame[:, :, :3].astype(np.uint8, copy=True)


def fire_rgb_labels(rgb):
    """Create YOLO polygons from the visible blue and orange WispyFire pixels."""
    import cv2

    if rgb.shape != (IMAGE_SIZE[1], IMAGE_SIZE[0], 3):
        raise ValueError(f"Unexpected RGB shape for fire labels: {rgb.shape}")
    red, green, blue = (rgb[:, :, channel].astype(np.int16) for channel in range(3))
    orange = (red > 168) & (red - blue > 95) & (green > 40)
    blue_flame = (blue > 80) & (blue - red > 35) & (blue - green > 15)
    region = np.zeros((IMAGE_SIZE[1], IMAGE_SIZE[0]), dtype=bool)
    region[48:-48, 64:-64] = True
    orange &= region
    blue_flame &= region
    orange_count = int(np.count_nonzero(orange))
    blue_count = int(np.count_nonzero(blue_flame))
    if orange_count < 20 or blue_count < 20:
        raise NoVisibleFireError(
            "Expected both orange and blue WispyFire pixels in the central camera "
            f"region (orange={orange_count}, blue={blue_count})"
        )
    mask = (orange | blue_flame).astype(np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
    contours = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]
    labels = []
    for contour in contours:
        if cv2.contourArea(contour) < 20:
            continue
        points = cv2.approxPolyDP(contour, 1.2, True).reshape(-1, 2)
        if len(points) < 3:
            continue
        points = points / [IMAGE_SIZE[0], IMAGE_SIZE[1]]
        labels.append("0 " + " ".join(map(str, points.flatten())))
    if not labels:
        raise NoVisibleFireError("No blue/orange fire pixels found in the central camera region")
    label_text = "\n".join(labels)
    validate_segmentation_labels(label_text)
    return label_text, int(mask.sum())


def _imageable(prim, UsdGeom):
    return UsdGeom.Imageable(prim) if prim.IsA(UsdGeom.Imageable) else None


def _make_warning_lamps(stage, Gf, Sdf, UsdGeom, UsdLux, UsdShade, count=6):
    root = UsdGeom.Xform.Define(stage, "/World/FireDataset/WarningLamps")
    lamps = []
    colors = (
        (1.0, 0.24, 0.015),
        (1.0, 0.48, 0.025),
        (1.0, 0.12, 0.01),
        (1.0, 0.68, 0.08),
    )
    for index in range(count):
        lamp_path = f"{root.GetPath()}/Lamp_{index:02d}"
        lamp_root = UsdGeom.Xform.Define(stage, lamp_path)
        lamp_xform = UsdGeom.Xformable(lamp_root.GetPrim())
        translate = lamp_xform.AddTranslateOp()

        bulb = UsdGeom.Sphere.Define(stage, f"{lamp_path}/Bulb")
        bulb.CreateRadiusAttr(0.075)
        material = UsdShade.Material.Define(stage, f"{lamp_path}/Material")
        shader = UsdShade.Shader.Define(stage, f"{lamp_path}/Material/Surface")
        shader.CreateIdAttr("UsdPreviewSurface")
        shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(
            Gf.Vec3f(*colors[index % len(colors)])
        )
        shader.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).Set(
            Gf.Vec3f(*(component * 4.0 for component in colors[index % len(colors)]))
        )
        shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.35)
        shader.CreateOutput("surface", Sdf.ValueTypeNames.Token)
        UsdShade.MaterialBindingAPI.Apply(bulb.GetPrim()).Bind(material)

        light = UsdLux.SphereLight.Define(stage, f"{lamp_path}/Glow")
        light.CreateRadiusAttr(0.12)
        light.CreateColorAttr(Gf.Vec3f(*colors[index % len(colors)]))
        intensity = light.CreateIntensityAttr(0.0)
        UsdGeom.Xformable(light.GetPrim()).AddTranslateOp()

        imageable = UsdGeom.Imageable(lamp_root.GetPrim())
        imageable.MakeInvisible()
        lamps.append((imageable, translate, intensity, colors[index % len(colors)]))
    return lamps


def _randomize_lamps(lamps, eye, target, rng, Gf):
    forward = target - eye
    forward /= np.linalg.norm(forward)
    right = np.cross(forward, np.array([0.0, 0.0, 1.0]))
    if np.linalg.norm(right) < 1e-6:
        right = np.cross(forward, np.array([0.0, 1.0, 0.0]))
    right /= np.linalg.norm(right)
    up = np.cross(right, forward)
    up /= np.linalg.norm(up)

    visible = rng.sample(range(len(lamps)), rng.randint(1, min(4, len(lamps))))
    for index, (imageable, translate, intensity, color) in enumerate(lamps):
        if index not in visible:
            imageable.MakeInvisible()
            intensity.Set(0.0)
            continue
        imageable.MakeVisible()
        distance = rng.uniform(1.2, 2.2)
        if index == visible[0]:
            horizontal = vertical = 0.0
        else:
            horizontal = rng.uniform(-0.22, 0.22) * distance
            vertical = rng.uniform(-0.14, 0.14) * distance
        position = eye + forward * distance + right * horizontal + up * vertical
        translate.Set(Gf.Vec3d(*map(float, position)))
        intensity.Set(rng.uniform(500.0, 3500.0))


def _orange_pixel_count(rgb):
    red, green, blue = (rgb[:, :, channel].astype(np.int16) for channel in range(3))
    return int(((red > 70) & (red > green + 12) & (green > blue + 8)).sum())


def _bed_centers(stage, bed_paths, Usd, UsdGeom):
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])
    centers = []
    for path in bed_paths:
        prim = stage.GetPrimAtPath(path)
        bounds = cache.ComputeWorldBound(prim).ComputeAlignedRange()
        if bounds.IsEmpty():
            continue
        low, high = bounds.GetMin(), bounds.GetMax()
        centers.append(
            (path, np.array([(low[i] + high[i]) * 0.5 for i in range(3)], np.float64))
        )
    if not centers:
        raise RuntimeError("Could not compute world-space centers for hospital beds")
    return centers


def _copy_source_samples(dataset_root, split, samples, rng, augmentations):
    from PIL import Image

    for index, sample in enumerate(samples):
        with Image.open(sample.image) as source_image:
            image = source_image.convert("RGB")
        name = f"asset_{split}_{index:04d}"
        _write_sample(dataset_root, split, name, image, sample.label_text)
        if split != "train":
            continue
        for augment_index in range(augmentations):
            augmented, labels = augment_positive(image.copy(), sample.label_text, rng)
            _write_sample(
                dataset_root,
                split,
                f"asset_aug_{index:04d}_{augment_index:02d}",
                augmented,
                labels,
            )


def _copy_source_negatives(dataset_root, split, samples):
    from PIL import Image

    for index, sample in enumerate(samples):
        with Image.open(sample.image) as source_image:
            image = source_image.convert("RGB")
        _write_sample(dataset_root, split, f"source_negative_{index:04d}", image, "")


def _copy_hard_negative_images(dataset_root, split, images):
    from PIL import Image

    for index, image_path in enumerate(images):
        with Image.open(image_path) as source_image:
            image = source_image.convert("RGB")
        _write_sample(dataset_root, split, f"captured_negative_{index:04d}", image, "")


def _render_wispy_positives(app, args, dataset_root):
    import omni.replicator.core as rep
    import omni.usd
    from isaacsim.core.api import World
    from isaacsim.core.utils.extensions import enable_extension
    from isaacsim.core.utils.viewports import set_camera_view
    from omni.kit.viewport.utility import get_active_viewport
    from pxr import Usd, UsdGeom
    sys.path.insert(0, str(SCRIPT_DIR))
    sys.path.insert(0, str(PROJECT_ROOT / "int4"))
    from bedside_fire import BedsideWispyFire, discover_bed_paths
    from hospital_fire_module import (
        apply_flow_rtx_settings,
        apply_level3_fire,
        load_fire_config,
    )

    config = load_fire_config()
    enable_extension("omni.flowusd")
    apply_flow_rtx_settings(config)
    app.update()

    context = omni.usd.get_context()
    context.open_stage(str(args.scene_usd))
    for _ in range(80):
        app.update()
        stage = context.get_stage()
        if stage is not None and context.get_stage_loading_status()[2] == 0:
            break
    stage = context.get_stage()
    if stage is None:
        raise RuntimeError(f"Could not open hospital stage: {args.scene_usd}")
    stage.SetEditTarget(stage.GetSessionLayer())
    apply_level3_fire(
        stage,
        config=config,
        force_enabled=False,
        preserve_base_flow=True,
    )
    config["enabled"] = True
    apply_flow_rtx_settings(config)
    app.update()

    flow_root = stage.GetPrimAtPath("/World/Disaster/FlowFire")
    if not flow_root or not flow_root.IsValid():
        raise RuntimeError("The hospital USD has no original NVIDIA Flow pipeline")
    flow_root.SetActive(True)
    for prim in stage.Traverse():
        path = str(prim.GetPath())
        if not path.startswith("/World/Disaster/FlowFire/"):
            continue
        if not prim.GetTypeName().startswith("FlowEmitter"):
            continue
        enabled = prim.GetAttribute("enabled")
        if enabled and enabled.IsValid():
            enabled.Set(False)

    rng = random.Random(args.seed + 2)
    if args.fire_surface == "bed":
        bed_paths = discover_bed_paths(stage)
        if not bed_paths:
            raise RuntimeError("No hospital beds were found for bed-surface fire rendering")
        bed_path, bed_center = rng.choice(
            _bed_centers(stage, bed_paths, Usd, UsdGeom)
        )
        fire = BedsideWispyFire(stage, [bed_path], seed=args.seed)
        fire_target = bed_center + np.array([0.0, 0.0, 0.20])
    else:
        fire = BedsideWispyFire(
            stage,
            [],
            seed=args.seed,
            world_positions=[args.fire_position],
        )
        fire_target = np.asarray(args.fire_position, dtype=np.float64)
    world = World(stage_units_in_meters=1.0, physics_dt=1 / 60, rendering_dt=1 / 30)
    world.reset()
    world.play()
    viewport = get_active_viewport()
    if viewport is None:
        raise RuntimeError("No active viewport is available for Replicator fire rendering")
    viewport.resolution = IMAGE_SIZE
    render_product = rep.create.render_product(str(viewport.camera_path), IMAGE_SIZE)
    annotator = rep.AnnotatorRegistry.get_annotator("rgb")
    annotator.attach(render_product)
    try:
        for _ in range(args.fire_warmup_frames):
            fire.update(world.current_time)
            world.step(render=True)

        val_count = max(1, round(args.synthetic_positive_count * args.val_fraction))
        for index in range(args.synthetic_positive_count):
            split = "val" if index < val_count else "train"
            last_frame = None
            last_visibility_error = None
            for attempt in range(12):
                angle = rng.uniform(-math.pi, math.pi)
                distance = rng.uniform(1.8, 4.0)
                target = fire_target + np.array(
                    [rng.uniform(-0.12, 0.12), rng.uniform(-0.12, 0.12),
                     rng.uniform(0.35, 0.80)]
                )
                eye = target + np.array(
                    [
                        distance * math.cos(angle),
                        distance * math.sin(angle),
                        rng.uniform(0.20, 1.10),
                    ]
                )
                set_camera_view(eye=eye, target=target)
                for _ in range(8):
                    fire.update(world.current_time)
                    world.step(render=True)
                frame = _read_rgb(annotator)
                try:
                    labels, labeled_pixels = fire_rgb_labels(frame)
                except NoVisibleFireError as error:
                    last_frame = frame
                    last_visibility_error = error
                    continue
                break
            else:
                if last_frame is not None:
                    from PIL import Image

                    Image.fromarray(last_frame).save(
                        dataset_root / "wispy_visibility_failure.png"
                    )
                raise RuntimeError(
                    f"Could not capture visible WispyFire for positive {index}; "
                    f"last capture: {last_visibility_error}"
                )

            name = f"sim_positive_{index:05d}"
            _write_sample(dataset_root, split, name, frame, labels)
            if index == 0:
                from PIL import Image

                Image.fromarray(frame).save(dataset_root / "wispy_positive_preview.png")
            print(
                f"[DATASET] WispyFire {index + 1}/{args.synthetic_positive_count} "
                f"({split}, labeled_pixels={labeled_pixels})",
                flush=True,
            )
    finally:
        annotator.detach()
        render_product.destroy()
        world.stop()


def _render_hard_negatives(app, args, dataset_root):
    import omni.replicator.core as rep
    import omni.timeline
    import omni.usd
    from isaacsim.core.utils.viewports import set_camera_view
    from omni.kit.viewport.utility import get_active_viewport
    from PIL import Image
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdShade

    sys.path.insert(0, str(SCRIPT_DIR))
    sys.path.insert(0, str(PROJECT_ROOT / "int4"))
    from bedside_fire import discover_bed_paths
    from hospital_fire_module import apply_level3_fire, load_fire_config

    context = omni.usd.get_context()
    context.open_stage(str(args.scene_usd))
    for _ in range(80):
        app.update()
        stage = context.get_stage()
        if stage is not None and context.get_stage_loading_status()[2] == 0:
            break
    stage = context.get_stage()
    if stage is None:
        raise RuntimeError(f"Could not open hospital stage: {args.scene_usd}")
    stage.SetEditTarget(stage.GetSessionLayer())
    apply_level3_fire(stage, config=load_fire_config(), force_enabled=False)

    bed_paths = discover_bed_paths(stage)
    centers = _bed_centers(stage, bed_paths, Usd, UsdGeom)
    viewport = get_active_viewport()
    viewport.resolution = IMAGE_SIZE
    render_product = rep.create.render_product(str(viewport.camera_path), IMAGE_SIZE)
    annotator = rep.AnnotatorRegistry.get_annotator("rgb")
    annotator.attach(render_product)
    timeline = omni.timeline.get_timeline_interface()
    timeline.play()
    lamps = _make_warning_lamps(stage, Gf, Sdf, UsdGeom, UsdLux, UsdShade)
    rng = random.Random(args.seed + 1)

    try:
        for _ in range(args.warmup_frames):
            app.update()
        val_count = max(1, round(args.negative_count * args.val_fraction))
        for index in range(args.negative_count):
            split = "val" if index < val_count else "train"
            for attempt in range(8):
                _, bed_center = rng.choice(centers)
                target = bed_center + np.array(
                    [rng.uniform(-0.16, 0.16), rng.uniform(-0.16, 0.16), 0.55]
                )
                angle = rng.uniform(-math.pi, math.pi)
                distance = rng.uniform(2.0, 4.0)
                eye = target + np.array(
                    [
                        distance * math.cos(angle),
                        distance * math.sin(angle),
                        rng.uniform(0.15, 1.0),
                    ]
                )
                set_camera_view(eye=eye, target=target)
                _randomize_lamps(lamps, eye, target, rng, Gf)
                for _ in range(8):
                    app.update()
                frame = _read_rgb(annotator)
                if _orange_pixel_count(frame) >= 8:
                    break
            else:
                raise RuntimeError(
                    f"Could not render visible orange warning lamps for negative {index}"
                )

            name = f"hard_negative_{index:05d}"
            _write_sample(dataset_root, split, name, frame, "")
            if index == 0:
                Image.fromarray(frame).save(dataset_root / "hard_negative_preview.png")
            print(
                f"[DATASET] Negative {index + 1}/{args.negative_count} "
                f"({split}, orange_pixels={_orange_pixel_count(frame)})",
                flush=True,
            )
    finally:
        annotator.detach()
        render_product.destroy()


def _generate(app, args, dataset_root, source_samples, hard_negative_images):
    dataset_root.mkdir(parents=True, exist_ok=False)
    rng = random.Random(args.seed)
    for split in ("train", "val"):
        positives, empty_labels = source_samples[split]
        _copy_source_samples(
            dataset_root,
            split,
            positives,
            rng,
            args.augmentations,
        )
        _copy_source_negatives(dataset_root, split, empty_labels)
        if hard_negative_images:
            _copy_hard_negative_images(
                dataset_root, split, hard_negative_images[split]
            )
    if args.synthetic_positive_count:
        _render_wispy_positives(app, args, dataset_root)
    _render_hard_negatives(app, args, dataset_root)

    data_yaml = dataset_root / "data.yaml"
    data_yaml.write_text(
        f"path: {dataset_root.as_posix()}\n"
        "train: images/train\n"
        "val: images/val\n"
        "names:\n  0: fire\n",
        encoding="utf-8",
    )
    counts = {}
    for split in ("train", "val"):
        image_dir = dataset_root / "images" / split
        label_dir = dataset_root / "labels" / split
        counts[split] = {
            "images": len(list(image_dir.glob("*.png"))),
            "positive_labels": sum(
                1 for path in label_dir.glob("*.txt") if path.read_text().strip()
            ),
            "empty_labels": sum(
                1 for path in label_dir.glob("*.txt") if not path.read_text().strip()
            ),
        }
    (dataset_root / "generation.json").write_text(
        json.dumps(
            {
                "scene": str(args.scene_usd),
                "positive_source": str(args.positive_source),
                "positive_asset": "existing Level3FlowFire training samples",
                "positive_augmentation": {
                    "train_copies_per_source": args.augmentations,
                    "validation_augmented": False,
                },
                "simulated_positive_count": args.synthetic_positive_count,
                "simulated_positive_asset": (
                    "blue-base WispyFire using the hospital layer-0 Flow pipeline"
                ),
                "simulated_positive_label_method": (
                    "central-region blue/orange RGB contours from Replicator captures"
                ),
                "simulated_positive_fire_position": list(args.fire_position),
                "simulated_positive_fire_surface": args.fire_surface,
                "rendered_hard_negatives": args.negative_count,
                "hard_negative_content": "orange and amber emissive warning lamps in a fire-disabled hospital",
                "captured_hard_negatives": sum(
                    len(images) for images in hard_negative_images.values()
                ) if hard_negative_images else 0,
                "hard_negative_source": (
                    str(args.hard_negative_images)
                    if args.hard_negative_images
                    else None
                ),
                "seed": args.seed,
                "image_size": {"width": IMAGE_SIZE[0], "height": IMAGE_SIZE[1]},
                "counts": counts,
            },
            indent=2,
        )
        + "\n",
        encoding="utf-8",
    )
    print(f"[DATASET] Counts: {json.dumps(counts, sort_keys=True)}", flush=True)
    print(f"[DATASET] Created: {dataset_root}", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--positive-source", type=Path, default=POSITIVE_SOURCE)
    parser.add_argument("--negative-count", type=int, default=120)
    parser.add_argument("--synthetic-positive-count", type=int, default=120)
    parser.add_argument("--augmentations", type=int, default=2)
    parser.add_argument("--val-fraction", type=float, default=0.2)
    parser.add_argument("--warmup-frames", type=int, default=30)
    parser.add_argument("--fire-warmup-frames", type=int, default=90)
    parser.add_argument(
        "--fire-surface",
        choices=("floor", "bed"),
        default="floor",
        help="Place simulated WispyFire on the floor or on a hospital bed",
    )
    parser.add_argument(
        "--windowed",
        action="store_true",
        help="Run Isaac Sim with a visible window instead of headless rendering",
    )
    parser.add_argument(
        "--fire-position",
        type=float,
        nargs=3,
        default=(2.7, 1.25, 0.0),
        metavar=("X", "Y", "Z"),
        help="Floor position of the blue-base WispyFire in world metres",
    )
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--scene-usd", type=Path, default=SCENE_PATH)
    parser.add_argument(
        "--hard-negative-images",
        type=Path,
        help="Folder of unannotated RGB frames that contain no fire",
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=PROJECT_ROOT
        / "isaacpjt"
        / "runs"
        / f"fire_hardneg_{datetime.now().strftime('%Y%m%d_%H%M%S')}",
    )
    args, kit_args = parser.parse_known_args()
    if args.negative_count < 4:
        parser.error("--negative-count must be at least 4")
    if args.synthetic_positive_count < 0 or args.synthetic_positive_count == 1:
        parser.error("--synthetic-positive-count must be 0 or at least 2")
    if args.fire_warmup_frames < 0:
        parser.error("--fire-warmup-frames must be non-negative")
    if not all(math.isfinite(value) for value in args.fire_position):
        parser.error("--fire-position must contain finite coordinates")
    if args.augmentations < 0:
        parser.error("--augmentations must be non-negative")
    if not 0.1 <= args.val_fraction < 0.5:
        parser.error("--val-fraction must be in [0.1, 0.5)")
    args.positive_source = args.positive_source.expanduser().resolve()
    args.scene_usd = args.scene_usd.expanduser().resolve()
    args.output = args.output.expanduser().resolve()
    if args.hard_negative_images:
        args.hard_negative_images = args.hard_negative_images.expanduser().resolve()
    if not args.scene_usd.is_file():
        parser.error(f"Hospital USD not found: {args.scene_usd}")
    if args.output.exists():
        parser.error(f"Output directory already exists; choose a new --output: {args.output}")
    source_samples = {}
    try:
        for split in ("train", "val"):
            source_samples[split] = collect_source_split(args.positive_source, split)
    except (FileNotFoundError, RuntimeError, ValueError) as error:
        parser.error(str(error))
    hard_negative_images = None
    if args.hard_negative_images:
        try:
            hard_negative_images = split_hard_negative_images(
                collect_hard_negative_images(args.hard_negative_images),
                args.val_fraction,
                args.seed,
            )
        except (FileNotFoundError, RuntimeError, ValueError) as error:
            parser.error(str(error))

    sys.argv[1:] = kit_args
    from isaacsim import SimulationApp

    app = SimulationApp(
        {
            "headless": not args.windowed,
            "width": IMAGE_SIZE[0],
            "height": IMAGE_SIZE[1],
        }
    )
    generation_error = None
    try:
        _generate(app, args, args.output, source_samples, hard_negative_images)
    except Exception as error:
        print(f"[DATASET][ERROR] {type(error).__name__}: {error}", flush=True)
        generation_error = error
    finally:
        app.close()
    return 1 if generation_error else 0


if __name__ == "__main__":
    raise SystemExit(main())
