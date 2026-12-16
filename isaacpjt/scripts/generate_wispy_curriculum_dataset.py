#!/usr/bin/env python3
"""Render a staged, Go2-view RGB segmentation dataset of the animated WispyFire."""

from __future__ import annotations

import argparse
import json
import math
import random
import sys
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path

import numpy as np

SCRIPT_DIR = Path(__file__).resolve().parent
PROJECT_ROOT = SCRIPT_DIR.parents[1]
GO2_USD = PROJECT_ROOT / "isaacpjt" / "assets" / "go2" / "go2_from_urdf.usd"
IMAGE_SIZE = (640, 480)
FIRE_POSITION = (0.0, 0.0, 0.33)


@dataclass(frozen=True)
class Difficulty:
    name: str
    distance: tuple[float, float]
    approach_angle: tuple[float, float]
    yaw_jitter: tuple[float, float]
    pitch: tuple[float, float]
    dome_intensity: tuple[float, float]
    key_intensity: tuple[float, float]
    prop_count: tuple[int, int]
    wall_brightness: tuple[float, float]


DIFFICULTIES = (
    Difficulty(
        "easy", (2.0, 3.4), (-95.0, -85.0), (-3.0, 3.0), (12.0, 18.0),
        (0.0, 0.08), (0.0, 1.0), (0, 0), (0.008, 0.025),
    ),
    Difficulty(
        "medium", (2.0, 4.6), (-110.0, -70.0), (-8.0, 8.0), (8.0, 23.0),
        (0.08, 2.0), (15.0, 150.0), (1, 3), (0.025, 0.08),
    ),
    Difficulty(
        "hard", (1.5, 6.0), (-135.0, -45.0), (-15.0, 15.0), (5.0, 28.0),
        (2.0, 20.0), (150.0, 700.0), (3, 6), (0.05, 0.16),
    ),
)


class FireLabelError(RuntimeError):
    """Raised when an RGB frame cannot produce a trustworthy fire mask."""


def difficulty_for_view(view_index: int, view_count: int) -> Difficulty:
    progress = (view_index + 1) / max(view_count, 1)
    if progress <= 0.4:
        return DIFFICULTIES[0]
    if progress <= 0.75:
        return DIFFICULTIES[1]
    return DIFFICULTIES[2]


def fire_rgb_labels(rgb: np.ndarray) -> tuple[str, np.ndarray, dict[str, int]]:
    """Build YOLO segmentation polygons from fire colors in the controlled scene."""
    import cv2

    if rgb.shape != (IMAGE_SIZE[1], IMAGE_SIZE[0], 3) or rgb.dtype != np.uint8:
        raise ValueError(f"Expected uint8 RGB image {(IMAGE_SIZE[1], IMAGE_SIZE[0], 3)}, got {rgb.shape}")

    red, green, blue = (rgb[:, :, channel].astype(np.int16) for channel in range(3))
    orange = (red > 145) & (red - blue > 70) & (green > 28)
    blue_flame = (blue > 65) & (blue - red > 24) & (blue - green > 12)

    region = np.zeros(rgb.shape[:2], dtype=bool)
    region[24:-24, 48:-48] = True
    orange &= region
    blue_flame &= region
    orange_count = int(np.count_nonzero(orange))
    blue_count = int(np.count_nonzero(blue_flame))
    mask = (orange | blue_flame).astype(np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))

    component_count, component_ids, stats, _ = cv2.connectedComponentsWithStats(mask, 8)
    components = [
        (int(stats[index, cv2.CC_STAT_AREA]), index)
        for index in range(1, component_count)
        if int(stats[index, cv2.CC_STAT_AREA]) >= 12
    ]
    if not components:
        raise FireLabelError(
            f"No visible fire-color component (orange={orange_count}, blue={blue_count})"
        )

    largest_area = max(area for area, _ in components)
    selected_ids = [
        component_id
        for area, component_id in components
        if area >= max(12, int(largest_area * 0.015))
    ]
    mask = np.isin(component_ids, selected_ids).astype(np.uint8)
    mask_area = int(mask.sum())
    if orange_count < 40 or mask_area < 60:
        raise FireLabelError(
            f"Fire mask is too small (orange={orange_count}, blue={blue_count}, mask={mask_area})"
        )
    if mask_area > int(mask.size * 0.30):
        raise FireLabelError(
            f"Fire mask covers too much of the frame (mask={mask_area}, pixels={mask.size})"
        )

    contours = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]
    polygons = []
    for contour in sorted(contours, key=cv2.contourArea, reverse=True)[:12]:
        if cv2.contourArea(contour) < 10:
            continue
        points = cv2.approxPolyDP(contour, 1.2, True).reshape(-1, 2)
        if len(points) < 3:
            continue
        points = points.astype(np.float32) / np.array(IMAGE_SIZE, dtype=np.float32)
        polygons.append("0 " + " ".join(f"{value:.6f}" for value in points.ravel()))
    if not polygons:
        raise FireLabelError("Visible fire mask did not produce a valid polygon")

    return "\n".join(polygons), mask.astype(bool), {
        "orange_pixels": orange_count,
        "blue_pixels": blue_count,
        "mask_pixels": mask_area,
        "polygon_count": len(polygons),
    }


def _difficulty_counts(view_count: int) -> dict[str, int]:
    counts = {difficulty.name: 0 for difficulty in DIFFICULTIES}
    for index in range(view_count):
        counts[difficulty_for_view(index, view_count).name] += 1
    return counts


def _add_cube(stage, path, center, half_size, color):
    from pxr import Gf, UsdGeom

    cube = UsdGeom.Cube.Define(stage, path)
    xform = UsdGeom.Xformable(cube.GetPrim())
    translate = xform.AddTranslateOp()
    scale = xform.AddScaleOp()
    translate.Set(Gf.Vec3d(*center))
    scale.Set(Gf.Vec3f(*half_size))
    cube.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    return cube.GetPrim(), translate, scale


def _create_environment(stage):
    from pxr import Gf, UsdGeom, UsdLux

    world = UsdGeom.Xform.Define(stage, "/World")
    stage.SetDefaultPrim(world.GetPrim())
    floor, _, _ = _add_cube(
        stage, "/World/Environment/Floor", (0.0, 0.0, -0.06), (8.0, 8.0, 0.06), (0.015, 0.018, 0.022)
    )
    walls = [
        _add_cube(stage, f"/World/Environment/Wall_{index}", center, size, (0.02, 0.025, 0.03))[0]
        for index, (center, size) in enumerate(
            [
                ((0.0, 7.0, 2.5), (7.0, 0.1, 2.5)),
                ((0.0, -7.0, 2.5), (7.0, 0.1, 2.5)),
                ((7.0, 0.0, 2.5), (0.1, 7.0, 2.5)),
                ((-7.0, 0.0, 2.5), (0.1, 7.0, 2.5)),
            ]
        )
    ]
    props = [
        _add_cube(
            stage,
            f"/World/Environment/Prop_{index}",
            (0.0, 0.0, 0.0),
            (0.3, 0.3, 0.3),
            (0.05, 0.08, 0.10),
        )
        for index in range(8)
    ]

    dome = UsdLux.DomeLight.Define(stage, "/World/Lighting/Ambient")
    dome.CreateIntensityAttr(0.0)
    key = UsdLux.DistantLight.Define(stage, "/World/Lighting/Key")
    key.AddRotateXYZOp().Set(Gf.Vec3f(25.0, -25.0, 0.0))
    key.CreateIntensityAttr(0.0)
    key.CreateColorAttr(Gf.Vec3f(0.82, 0.90, 1.0))
    return floor, walls, props, dome.GetIntensityAttr(), key.GetIntensityAttr()


def _style_environment(
    stage_items,
    difficulty: Difficulty,
    rng: random.Random,
    fire_position: tuple[float, float, float],
    robot_position: tuple[float, float],
) -> int:
    from pxr import Gf, UsdGeom

    floor, walls, props, dome_intensity, key_intensity = stage_items
    wall_brightness = rng.uniform(*difficulty.wall_brightness)
    floor.GetAttribute("primvars:displayColor").Set(
        [Gf.Vec3f(wall_brightness * 0.72, wall_brightness * 0.82, wall_brightness)]
    )
    for index, wall in enumerate(walls):
        factor = rng.uniform(0.7, 1.3)
        wall.GetAttribute("primvars:displayColor").Set(
            [Gf.Vec3f(wall_brightness * factor, wall_brightness * factor, wall_brightness * factor)]
        )
        UsdGeom.Imageable(wall).MakeVisible()

    prop_count = rng.randint(*difficulty.prop_count)
    for index, (prim, translate, scale) in enumerate(props):
        if index >= prop_count:
            UsdGeom.Imageable(prim).MakeInvisible()
            continue
        half_height = rng.uniform(0.18, 0.7)
        scale_x = rng.uniform(0.15, 0.45)
        scale_y = rng.uniform(0.15, 0.45)
        for _ in range(100):
            angle = rng.uniform(-math.pi, math.pi)
            radius = rng.uniform(1.0, 4.5)
            prop_x, prop_y = radius * math.cos(angle), radius * math.sin(angle)
            line_x = fire_position[0] - robot_position[0]
            line_y = fire_position[1] - robot_position[1]
            line_length_squared = line_x * line_x + line_y * line_y
            projection = (
                (prop_x - robot_position[0]) * line_x
                + (prop_y - robot_position[1]) * line_y
            ) / line_length_squared
            projection = min(1.0, max(0.0, projection))
            closest_x = robot_position[0] + projection * line_x
            closest_y = robot_position[1] + projection * line_y
            if math.hypot(prop_x - closest_x, prop_y - closest_y) >= 0.85:
                break
        else:
            raise RuntimeError("Could not place a background prop outside the fire line of sight")
        translate.Set(Gf.Vec3d(prop_x, prop_y, half_height))
        scale.Set(Gf.Vec3f(scale_x, scale_y, half_height))
        tint = rng.choice(((0.04, 0.08, 0.11), (0.06, 0.10, 0.07), (0.09, 0.10, 0.12)))
        prim.GetAttribute("primvars:displayColor").Set([Gf.Vec3f(*tint)])
        UsdGeom.Imageable(prim).MakeVisible()

    dome_intensity.Set(rng.uniform(*difficulty.dome_intensity))
    key_intensity.Set(rng.uniform(*difficulty.key_intensity))
    return prop_count


def _set_robot_view(
    robot_translate,
    robot_yaw,
    camera_transform,
    fire_position: tuple[float, float, float],
    difficulty: Difficulty,
    rng: random.Random,
    robot_floor_z: float,
) -> dict[str, float]:
    from pxr import Gf

    distance = rng.uniform(*difficulty.distance)
    azimuth = math.radians(rng.uniform(*difficulty.approach_angle))
    robot_x = fire_position[0] - distance * math.cos(azimuth)
    robot_y = fire_position[1] - distance * math.sin(azimuth)
    heading = azimuth + math.radians(rng.uniform(*difficulty.yaw_jitter))
    pitch = math.radians(rng.uniform(*difficulty.pitch))
    c, s = math.cos(pitch), math.sin(pitch)
    camera_transform.Set(
        Gf.Matrix4d(
            0, -1, 0, 0,
            -s, 0, c, 0,
            -c, 0, -s, 0,
            0, 0, 0, 1,
        )
    )
    robot_translate.Set(Gf.Vec3d(robot_x, robot_y, robot_floor_z))
    robot_yaw.Set(math.degrees(heading))
    return {
        "robot_x": robot_x,
        "robot_y": robot_y,
        "robot_yaw_deg": math.degrees(heading),
        "camera_pitch_deg": math.degrees(pitch),
        "fire_distance_m": distance,
        "fire_azimuth_deg": math.degrees(azimuth),
    }


def _write_sample(root: Path, split: str, name: str, rgb: np.ndarray, labels: str) -> None:
    from PIL import Image

    image_dir = root / "images" / split
    label_dir = root / "labels" / split
    image_dir.mkdir(parents=True, exist_ok=True)
    label_dir.mkdir(parents=True, exist_ok=True)
    Image.fromarray(rgb).save(image_dir / f"{name}.png")
    (label_dir / f"{name}.txt").write_text(labels + ("\n" if labels else ""), encoding="utf-8")


def _save_preview(root: Path, name: str, rgb: np.ndarray, mask: np.ndarray) -> None:
    from PIL import Image

    overlay = rgb.copy()
    tint = np.array([40, 255, 40], dtype=np.uint8)
    overlay[mask] = ((overlay[mask].astype(np.uint16) + tint) // 2).astype(np.uint8)
    Image.fromarray(overlay).save(root / "previews" / f"{name}.png")


def _generate(app, args, staging: Path) -> dict[str, object]:
    import omni.replicator.core as rep
    import omni.timeline
    import omni.usd
    from isaacsim.core.utils.extensions import enable_extension
    from omni.kit.viewport.utility import get_active_viewport
    from pxr import Gf, Usd, UsdGeom, UsdPhysics

    sys.path.insert(0, str(SCRIPT_DIR))
    from level3_fire import Level3Fire

    rng = random.Random(args.seed)
    np.random.seed(args.seed)
    fire_position = tuple(map(float, args.fire_position))
    context = omni.usd.get_context()
    stage = context.get_stage()
    if stage is None:
        raise RuntimeError("Isaac Sim did not provide an active USD stage")
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    stage_items = _create_environment(stage)

    if not GO2_USD.is_file():
        raise FileNotFoundError(f"Go2 USD is missing: {GO2_USD}")
    robot_mount = UsdGeom.Xform.Define(stage, "/World/Go2/Placement")
    robot_heading = UsdGeom.Xform.Define(stage, "/World/Go2/Placement/Heading")
    robot = stage.DefinePrim("/World/Go2/Placement/Heading/Robot")
    if not robot.GetReferences().AddReference(str(GO2_USD)):
        raise RuntimeError(f"Could not reference Go2 USD: {GO2_USD}")
    for _ in range(60):
        app.update()
        if stage.GetPrimAtPath("/World/Go2/Placement/Heading/Robot/front_camera").IsValid():
            break
    for prim in Usd.PrimRange(robot):
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            UsdPhysics.RigidBodyAPI(prim).CreateRigidBodyEnabledAttr().Set(False)
        if prim.IsA(UsdPhysics.Joint):
            UsdPhysics.Joint(prim).CreateJointEnabledAttr().Set(False)
    bounds = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])
    robot_bounds = bounds.ComputeWorldBound(robot).ComputeAlignedRange()
    if robot_bounds.IsEmpty():
        raise RuntimeError(f"Go2 geometry did not load from {GO2_USD}")
    robot_floor_z = -float(robot_bounds.GetMin()[2])
    robot_translate = UsdGeom.Xformable(robot_mount.GetPrim()).AddTranslateOp()
    robot_yaw = UsdGeom.Xformable(robot_heading.GetPrim()).AddRotateZOp()

    camera_mount = robot.GetChild("front_camera")
    if not camera_mount:
        raise RuntimeError("The Go2 USD has no front_camera link")
    camera = UsdGeom.Camera.Define(stage, camera_mount.GetPath().AppendChild("RGB"))
    camera_transform = camera.AddTransformOp()
    camera.CreateFocalLengthAttr(16.0)
    camera.CreateHorizontalApertureAttr(24.0)
    camera.CreateVerticalApertureAttr(18.0)
    camera.CreateClippingRangeAttr(Gf.Vec2f(0.05, 30.0))

    viewport = get_active_viewport()
    if viewport is None:
        raise RuntimeError("No active viewport is available")
    viewport.camera_path = camera.GetPath()
    viewport.resolution = IMAGE_SIZE
    rgb_annotator = rep.AnnotatorRegistry.get_annotator("rgb")
    rgb_annotator.attach(viewport.get_render_product_path())
    for _ in range(20):
        app.update()

    output_records = []
    class_counts = {"positive": 0, "negative": 0}
    orange_total = 0
    blue_total = 0
    negative_views = args.negative_count
    timeline = omni.timeline.get_timeline_interface()
    timeline.play()

    def capture() -> np.ndarray:
        for _ in range(args.steps_per_frame):
            app.update()
        frame = np.asarray(rgb_annotator.get_data())
        if frame.ndim != 3 or frame.shape[:2] != (IMAGE_SIZE[1], IMAGE_SIZE[0]) or frame.shape[2] < 3:
            raise RuntimeError(f"Unexpected Replicator RGB shape: {frame.shape}")
        return frame[:, :, :3].astype(np.uint8, copy=True)

    for index in range(negative_views):
        difficulty = difficulty_for_view(index, max(negative_views, 1))
        pose = _set_robot_view(
            robot_translate, robot_yaw, camera_transform, fire_position, difficulty, rng, robot_floor_z
        )
        prop_count = _style_environment(
            stage_items, difficulty, rng, fire_position, (pose["robot_x"], pose["robot_y"])
        )
        for _ in range(5):
            app.update()
        frame = capture()
        split = "val" if index % 5 == 0 else "train"
        name = f"negative_{index:05d}"
        _write_sample(staging, split, name, frame, "")
        class_counts["negative"] += 1
        output_records.append(
            {"name": name, "split": split, "difficulty": difficulty.name, "positive": False, **pose, "props": prop_count}
        )

    enable_extension("omni.flowusd")
    app.update()
    fire_cfg = {
        "enabled": True,
        "max_blocks": args.max_blocks,
        "position": list(fire_position),
        "width_m": args.fire_width,
        "height_m": args.fire_height,
        "ceiling_z": 3.2,
        "smoke": args.smoke,
        "cell_m": args.cell_size,
        "light": 0.0,
        "rail_bounce": 0.0,
    }
    fire = Level3Fire(stage, fire_cfg)
    for _ in range(args.warmup_frames):
        fire.update(timeline.get_current_time())
        app.update()

    view_count = math.ceil(args.count / args.frames_per_view)
    for sample_index in range(args.count):
        view_index = sample_index // args.frames_per_view
        difficulty = difficulty_for_view(view_index, view_count)
        if sample_index % args.frames_per_view == 0:
            pose = _set_robot_view(
                robot_translate,
                robot_yaw,
                camera_transform,
                fire_position,
                difficulty,
                rng,
                robot_floor_z,
            )
            prop_count = _style_environment(
                stage_items, difficulty, rng, fire_position, (pose["robot_x"], pose["robot_y"])
            )
            print(
                f"[DATASET] View {view_index + 1}/{view_count} {difficulty.name} "
                f"fire=({fire_position[0]:.2f},{fire_position[1]:.2f}) "
                f"robot=({pose['robot_x']:.2f},{pose['robot_y']:.2f}) "
                f"distance={pose['fire_distance_m']:.2f}m",
                flush=True,
            )

        fire.update(timeline.get_current_time())
        frame = capture()
        try:
            label_text, mask, stats = fire_rgb_labels(frame)
        except FireLabelError:
            from PIL import Image

            Image.fromarray(frame).save(staging / "visibility_failure.png")
            raise

        split = "val" if view_index % 5 == 0 else "train"
        name = f"{difficulty.name}_{sample_index:05d}"
        _write_sample(staging, split, name, frame, label_text)
        class_counts["positive"] += 1
        orange_total += stats["orange_pixels"]
        blue_total += stats["blue_pixels"]
        if (
            sample_index % args.frames_per_view == 0
            or sample_index < 3
            or sample_index % 50 == 0
        ):
            _save_preview(staging, name, frame, mask)
        output_records.append(
            {
                "name": name,
                "split": split,
                "difficulty": difficulty.name,
                "positive": True,
                "props": prop_count,
                "fire_x": fire_position[0],
                "fire_y": fire_position[1],
                **pose,
                **stats,
            }
        )
        print(
            f"[DATASET] {sample_index + 1}/{args.count} {difficulty.name} "
            f"orange={stats['orange_pixels']} blue={stats['blue_pixels']} "
            f"mask={stats['mask_pixels']}",
            flush=True,
        )

    final_path = args.output.resolve()
    (staging / "data.yaml").write_text(
        f"path: {final_path.as_posix()}\n"
        "train: images/train\n"
        "val: images/val\n"
        "names:\n  0: fire\n",
        encoding="utf-8",
    )
    with (staging / "frames.jsonl").open("w", encoding="utf-8") as records_file:
        for record in output_records:
            records_file.write(json.dumps(record, sort_keys=True) + "\n")
    manifest = {
        "source_asset": str(PROJECT_ROOT / "isaacpjt" / "runs" / "level3" / "assets" / "WispyFire.usda"),
        "source_script": str(Path(__file__).resolve()),
        "camera": "Go2 front_camera RGB",
        "image_size": {"width": IMAGE_SIZE[0], "height": IMAGE_SIZE[1]},
        "positive_frames": class_counts["positive"],
        "negative_frames": class_counts["negative"],
        "frames_per_view": args.frames_per_view,
        "difficulty_views": _difficulty_counts(view_count),
        "mean_orange_pixels": orange_total / max(class_counts["positive"], 1),
        "mean_blue_pixels": blue_total / max(class_counts["positive"], 1),
        "fire_position_world_m": fire_position,
        "seed": args.seed,
        "label_method": "RGB orange/blue connected components in a controlled neutral scene",
        "warning": "Synthetic-only pretraining data. Inspect previews and validate on held-out real Go2 frames.",
        "created_at": datetime.now().astimezone().isoformat(),
    }
    (staging / "generation.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    return manifest


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--count", type=int, default=480, help="Positive RGB frames")
    parser.add_argument("--negative-count", type=int, default=60)
    parser.add_argument("--frames-per-view", type=int, default=4)
    parser.add_argument("--steps-per-frame", type=int, default=3)
    parser.add_argument("--warmup-frames", type=int, default=150)
    parser.add_argument("--fire-width", type=float, default=0.95)
    parser.add_argument("--fire-height", type=float, default=1.25)
    parser.add_argument("--smoke", type=float, default=0.22)
    parser.add_argument("--cell-size", type=float, default=0.02)
    parser.add_argument("--max-blocks", type=int, default=4096)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument(
        "--fire-position",
        type=float,
        nargs=3,
        default=FIRE_POSITION,
        metavar=("X", "Y", "Z"),
        help="World position for this fresh Flow simulation; vary it between runs",
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=PROJECT_ROOT
        / "isaacpjt"
        / "runs"
        / f"wispy_curriculum_{datetime.now().strftime('%Y%m%d_%H%M%S')}",
    )
    args, kit_args = parser.parse_known_args()
    if args.count < 2 or args.negative_count < 0:
        parser.error("--count must be at least 2 and --negative-count must be non-negative")
    if (
        args.frames_per_view < 1
        or args.steps_per_frame < 1
        or args.warmup_frames < 0
    ):
        parser.error("Frame steps must be positive and warmup frame counts must be non-negative")
    if args.fire_width <= 0 or args.fire_height <= 0 or args.cell_size <= 0 or args.smoke < 0:
        parser.error("Fire dimensions and cell size must be positive; smoke must be non-negative")
    if not all(math.isfinite(value) for value in args.fire_position):
        parser.error("--fire-position must contain finite coordinates")
    args.output = args.output.expanduser().resolve()
    staging = args.output.with_name(args.output.name + ".partial")
    failed = args.output.with_name(args.output.name + ".failed")
    if args.output.exists() or staging.exists() or failed.exists():
        parser.error(f"Output or diagnostic path already exists: {args.output}")

    staging.mkdir(parents=True)
    for folder in ("images/train", "images/val", "labels/train", "labels/val", "previews"):
        (staging / folder).mkdir(parents=True, exist_ok=True)

    sys.argv[1:] = kit_args
    from isaacsim import SimulationApp

    app = SimulationApp({"headless": True, "width": IMAGE_SIZE[0], "height": IMAGE_SIZE[1]})
    try:
        manifest = _generate(app, args, staging)
    except Exception as error:
        (staging / "failure.txt").write_text(f"{type(error).__name__}: {error}\n", encoding="utf-8")
        staging.rename(failed)
        print(f"[DATASET][ERROR] {type(error).__name__}: {error}", flush=True)
        app.close()
        return 1
    staging.rename(args.output)
    print(f"[DATASET] Complete: {args.output}", flush=True)
    print(
        f"[DATASET] positives={manifest['positive_frames']} negatives={manifest['negative_frames']} "
        f"mean_blue_pixels={manifest['mean_blue_pixels']:.1f}",
        flush=True,
    )
    app.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
