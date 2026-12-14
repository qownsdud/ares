#!/usr/bin/env python3
"""Generate an automatically labelled YOLO person dataset from the hospital scene.

Run this with Isaac Sim's Python (not the ROS/Ultralytics virtualenv). It opens the
existing hospital USD and NVIDIA F_Business_02 character asset, then renders
deterministically seeded camera views with upright and lying character transforms,
randomized scene/camera lighting, and partial debris-like occluders. Isaac Replicator's
2D tight bounding boxes provide ground-truth labels; no YOLO pseudo-labels are used.

The resulting train/validation folders and data.yaml are ready for
train_go2_person_model.py. The generated images are synthetic and should be treated as
pretraining/domain adaptation data: always compare the fine-tuned model against the
base checkpoint on real Go2 camera frames before deploying it.

Example:
  ~/isaacsim/python.sh isaacpjt/scripts/generate_go2_person_dataset.py --count 800
  ~/isaacsim/python.sh isaacpjt/scripts/generate_go2_person_dataset.py --count 800 --negative-count 200
"""

import argparse
import json
import math
import random
import shutil
import tempfile
from pathlib import Path

import numpy as np

SCRIPT_DIR = Path(__file__).resolve().parent
PROJECT_ROOT = SCRIPT_DIR.parents[1]
SCENE_PATH = SCRIPT_DIR.parent / "scenes" / "hospital_fire_disaster.usd"
PERSON_ASSET_REL = "Isaac/People/Characters/F_Business_02/F_Business_02.usd"
PERSON_SPOTS = ((0.0, 0.8), (5.5, 3.2), (-4.0, -0.5))
IMAGE_SIZE = (320, 240)


def _label_is_person(value) -> bool:
    if isinstance(value, bytes):
        value = value.decode("utf-8", errors="replace")
    if isinstance(value, np.ndarray):
        value = value.tolist()
    if isinstance(value, (list, tuple)):
        return any(_label_is_person(item) for item in value)
    return str(value).strip().lower() == "person"


def convert_replicator_output(
    raw_dir: Path,
    dataset_dir: Path,
    seed: int,
    source_scene: str,
    person_asset: str,
    evaluation_only: bool,
) -> tuple[int, int]:
    """Convert Replicator's RGB/tight-box output to YOLO folders and data.yaml."""
    image_by_frame = {}
    for image_path in raw_dir.rglob("rgb_*.png"):
        image_by_frame[image_path.stem.removeprefix("rgb_")] = image_path

    frames = []
    for bbox_path in sorted(raw_dir.rglob("bounding_box_2d_tight_*.npy")):
        frame_id = bbox_path.stem.removeprefix("bounding_box_2d_tight_")
        image_path = image_by_frame.get(frame_id)
        if image_path is None:
            raise RuntimeError(f"No RGB image matches Replicator annotation: {bbox_path}")
        labels_path = bbox_path.with_name(
            bbox_path.name.replace(
                "bounding_box_2d_tight_", "bounding_box_2d_tight_labels_", 1
            )
        ).with_suffix(".json")
        if not labels_path.is_file():
            raise RuntimeError(f"Replicator semantic labels are missing: {labels_path}")
        with labels_path.open(encoding="utf-8") as labels_file:
            id_to_labels = json.load(labels_file)

        bbox_data = np.load(bbox_path, allow_pickle=True)
        labels = []
        if bbox_data.dtype.names:
            required = {"semanticId", "x_min", "y_min", "x_max", "y_max"}
            if not required.issubset(bbox_data.dtype.names):
                raise RuntimeError(
                    f"Unexpected Replicator bbox fields in {bbox_path}: {bbox_data.dtype.names}"
                )
            for row in bbox_data:
                semantic = id_to_labels.get(str(int(row["semanticId"])), {})
                class_name = semantic.get("class", "") if isinstance(semantic, dict) else semantic
                if not _label_is_person(class_name):
                    continue
                x0, y0, x1, y1 = (
                    float(row["x_min"]),
                    float(row["y_min"]),
                    float(row["x_max"]),
                    float(row["y_max"]),
                )
                x0 = min(max(x0, 0.0), IMAGE_SIZE[0])
                x1 = min(max(x1, 0.0), IMAGE_SIZE[0])
                y0 = min(max(y0, 0.0), IMAGE_SIZE[1])
                y1 = min(max(y1, 0.0), IMAGE_SIZE[1])
                if x1 <= x0 or y1 <= y0:
                    continue
                cx = ((x0 + x1) / 2.0) / IMAGE_SIZE[0]
                cy = ((y0 + y1) / 2.0) / IMAGE_SIZE[1]
                width = (x1 - x0) / IMAGE_SIZE[0]
                height = (y1 - y0) / IMAGE_SIZE[1]
                labels.append(f"0 {cx:.6f} {cy:.6f} {width:.6f} {height:.6f}")
        frames.append((image_path, labels))

    if not frames:
        raise RuntimeError(f"Replicator produced no image annotations under {raw_dir}")
    if not any(labels for _, labels in frames):
        raise RuntimeError(
            "Replicator produced no visible person boxes. Check the character asset, "
            "camera framing, and semantic labels before training."
        )

    if evaluation_only:
        splits = {"train": [], "val": frames}
    else:
        random.Random(seed).shuffle(frames)
        validation_count = max(1, round(len(frames) * 0.2))
        splits = {
            "train": frames[validation_count:],
            "val": frames[:validation_count],
        }
        if not splits["train"]:
            raise RuntimeError("At least two rendered frames are required for train/validation splits")

    for split_name, split_frames in splits.items():
        image_dir = dataset_dir / "images" / split_name
        label_dir = dataset_dir / "labels" / split_name
        image_dir.mkdir(parents=True, exist_ok=False)
        label_dir.mkdir(parents=True, exist_ok=False)
        for index, (source_image, labels) in enumerate(split_frames):
            image_name = f"hospital_{index:06d}.png"
            shutil.copy2(source_image, image_dir / image_name)
            (label_dir / f"hospital_{index:06d}.txt").write_text(
                "\n".join(labels) + ("\n" if labels else ""), encoding="utf-8"
            )

    (dataset_dir / "data.yaml").write_text(
        f"path: {dataset_dir.as_posix()}\n"
        f"train: {dataset_dir.as_posix()}/images/train\n"
        f"val: {dataset_dir.as_posix()}/images/val\n"
        "names:\n  0: person\n",
        encoding="utf-8",
    )
    positive_frames = sum(bool(labels) for _, labels in frames)
    box_count = sum(len(labels) for _, labels in frames)
    empty_frames = len(frames) - positive_frames
    (dataset_dir / "generation.json").write_text(
        json.dumps(
            {
                "source_scene": source_scene,
                "person_asset": person_asset,
                "frames": len(frames),
                "positive_frames": positive_frames,
                "empty_frames": empty_frames,
                "person_boxes": box_count,
                "seed": seed,
                "evaluation_only": evaluation_only,
                "image_size": {"width": IMAGE_SIZE[0], "height": IMAGE_SIZE[1]},
                "warning": "Synthetic-only data; validate on real Go2 camera images.",
            },
            indent=2,
        )
        + "\n",
        encoding="utf-8",
    )
    return positive_frames, box_count


def _parse_spot(value: str) -> tuple[float, float]:
    try:
        coordinates = tuple(float(part.strip()) for part in value.split(","))
    except ValueError as exc:
        raise argparse.ArgumentTypeError("spot must be X,Y in meters") from exc
    if len(coordinates) != 2:
        raise argparse.ArgumentTypeError("spot must be X,Y in meters")
    return coordinates


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--count", type=int, default=800, help="Number of rendered camera frames")
    parser.add_argument(
        "--negative-count",
        type=int,
        default=0,
        help="Additional frames rendered with all person actors hidden",
    )
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument(
        "--output",
        type=Path,
        default=PROJECT_ROOT / "isaacpjt" / "data" / "go2_person_synthetic",
    )
    parser.add_argument("--scene-usd", type=Path, default=SCENE_PATH, help="USD environment to render")
    parser.add_argument("--person-usd", help="Override the Isaac F_Business_02 USD asset URL/path")
    parser.add_argument(
        "--person-spot",
        action="append",
        type=_parse_spot,
        metavar="X,Y",
        help="World-space floor location in meters; repeat for multiple locations",
    )
    parser.add_argument("--floor-z", type=float, default=0.0, help="World-space floor height in meters")
    parser.add_argument(
        "--evaluation-only",
        action="store_true",
        help="Put every rendered frame in val; do not use this dataset for training",
    )
    args, kit_args = parser.parse_known_args()
    if args.count < 2:
        parser.error("--count must be at least 2")
    if args.negative_count < 0:
        parser.error("--negative-count must be non-negative")
    dataset_dir = args.output.resolve()
    if dataset_dir.exists():
        parser.error(f"Output directory already exists; choose a new --output path: {dataset_dir}")
    args.scene_usd = args.scene_usd.expanduser().resolve()
    if not args.scene_usd.is_file():
        parser.error(f"Scene USD is missing: {args.scene_usd}")

    import sys

    sys.argv[1:] = kit_args
    from isaacsim import SimulationApp

    app = SimulationApp({"headless": True, "enable_motion_bvh": True})
    try:
        _generate(app, args, dataset_dir)
    finally:
        app.close()
    return 0


def _generate(app, args, dataset_dir: Path) -> None:
    import omni.replicator.core as rep
    import omni.usd
    from isaacsim.core.utils.semantics import add_labels
    from isaacsim.storage.native import get_assets_root_path
    from pxr import Gf, Usd, UsdGeom, UsdLux

    randomizer = random.Random(args.seed)
    np.random.seed(args.seed)
    context = omni.usd.get_context()
    context.open_stage(str(args.scene_usd))
    for _ in range(20):
        app.update()
        if context.get_stage() is not None and context.get_stage_loading_status()[2] == 0:
            break
    stage = context.get_stage()
    if stage is None:
        raise RuntimeError(f"Could not open scene stage: {args.scene_usd}")

    person_url = args.person_usd
    if not person_url:
        assets_root = get_assets_root_path()
        if not assets_root:
            raise RuntimeError("Isaac asset root unavailable; provide --person-usd")
        person_url = f"{assets_root.rstrip('/')}/{PERSON_ASSET_REL}"

    capture_root = UsdGeom.Xform.Define(stage, "/World/PersonDataset")
    actors = []
    for index in range(3):
        actor_root = UsdGeom.Xform.Define(stage, f"{capture_root.GetPath()}/Actor_{index}")
        actor = stage.DefinePrim(f"{actor_root.GetPath()}/Character")
        if not actor.GetReferences().AddReference(person_url):
            raise RuntimeError(f"Could not reference character asset: {person_url}")
        add_labels(actor, labels=["person"])
        xform = UsdGeom.Xformable(actor_root.GetPrim())
        xform.ClearXformOpOrder()
        translate = xform.AddTranslateOp()
        rotate_z = xform.AddRotateZOp()
        rotate_y = xform.AddRotateYOp()
        rotate_x = xform.AddRotateXOp()
        actors.append(
            {
                "root": actor_root.GetPrim(),
                "imageable": UsdGeom.Imageable(actor_root.GetPrim()),
                "translate": translate,
                "rotate_z": rotate_z,
                "rotate_y": rotate_y,
                "rotate_x": rotate_x,
            }
        )

    camera_mount = UsdGeom.Xform.Define(stage, "/World/PersonDataset/CameraMount")
    camera_mount_xform = UsdGeom.Xformable(camera_mount.GetPrim())
    camera_mount_xform.ClearXformOpOrder()
    camera_translate = camera_mount_xform.AddTranslateOp()
    camera_yaw = camera_mount_xform.AddRotateZOp()
    camera = UsdGeom.Camera.Define(stage, "/World/PersonDataset/CameraMount/Camera")
    camera.AddTransformOp().Set(
        Gf.Matrix4d(
            0, -1, 0, 0,
            0, 0, 1, 0,
            -1, 0, 0, 0,
            0, 0, 0, 1,
        )
    )
    camera.CreateFocalLengthAttr(11.0)
    camera.CreateHorizontalApertureAttr(20.955)
    camera.CreateVerticalApertureAttr(15.716)
    camera.CreateClippingRangeAttr(Gf.Vec2f(0.05, 30.0))
    render_product = rep.create.render_product(str(camera.GetPath()), IMAGE_SIZE)
    writer = rep.writers.get("BasicWriter")

    light_intensities = {}
    for prim in stage.Traverse():
        intensity = prim.GetAttribute("inputs:intensity")
        if intensity and intensity.HasValue():
            light_intensities[str(prim.GetPath())] = (intensity, float(intensity.Get()))

    camera_light = UsdLux.SphereLight.Define(stage, "/World/PersonDataset/CameraLight")
    camera_light.CreateRadiusAttr(0.08)
    camera_light_intensity = camera_light.CreateIntensityAttr(0.0)
    camera_light_xform = UsdGeom.Xformable(camera_light.GetPrim())
    camera_light_position = camera_light_xform.AddTranslateOp()

    occluders = []
    for index in range(3):
        cube = UsdGeom.Cube.Define(stage, f"/World/PersonDataset/Occluder_{index}")
        cube.CreateDisplayColorAttr([(0.16, 0.13, 0.11)])
        xform = UsdGeom.Xformable(cube.GetPrim())
        xform.ClearXformOpOrder()
        scale = xform.AddScaleOp()
        translate = xform.AddTranslateOp()
        occluders.append((UsdGeom.Imageable(cube.GetPrim()), scale, translate))
        UsdGeom.Imageable(cube.GetPrim()).MakeInvisible()

    dataset_dir.mkdir(parents=True)
    with tempfile.TemporaryDirectory(prefix="ares-person-raw-") as raw_temp:
        writer.initialize(
            output_dir=raw_temp,
            rgb=True,
            bounding_box_2d_tight=True,
            image_output_format="png",
            frame_padding=6,
        )
        writer.attach(render_product)
        rep.orchestrator.set_capture_on_play(False)

        person_spots = args.person_spot or PERSON_SPOTS
        total_frames = args.count + args.negative_count
        for frame_index in range(total_frames):
            background_only = frame_index >= args.count
            target_x, target_y = randomizer.choice(person_spots)
            distance = randomizer.uniform(2.2, 6.0)
            bearing = randomizer.uniform(-math.pi, math.pi)
            cam_x = target_x - distance * math.cos(bearing)
            cam_y = target_y - distance * math.sin(bearing)
            view_yaw = math.degrees(math.atan2(target_y - cam_y, target_x - cam_x))
            view_yaw += randomizer.uniform(-18.0, 18.0)
            camera_translate.Set(Gf.Vec3d(cam_x, cam_y, randomizer.uniform(0.75, 1.25)))
            camera_yaw.Set(view_yaw)
            camera_light_position.Set(
                Gf.Vec3d(cam_x, cam_y, randomizer.uniform(1.0, 1.8))
            )
            camera_light_intensity.Set(
                0.0 if randomizer.random() < 0.25 else randomizer.uniform(250.0, 9000.0)
            )

            for intensity_attr, base_intensity in light_intensities.values():
                intensity_attr.Set(base_intensity * randomizer.uniform(0.02, 0.8))

            visible_count = randomizer.choices((1, 2, 3), weights=(0.55, 0.3, 0.15))[0]
            for actor_index, actor in enumerate(actors):
                if background_only or actor_index >= visible_count:
                    actor["imageable"].MakeInvisible()
                    continue
                actor["imageable"].MakeVisible()
                x = target_x + randomizer.uniform(-0.65, 0.65)
                y = target_y + randomizer.uniform(-0.45, 0.45)
                pose = randomizer.choices(
                    ("standing", "back", "side", "prone"), weights=(0.35, 0.25, 0.2, 0.2)
                )[0]
                actor["rotate_z"].Set(randomizer.uniform(-180.0, 180.0))
                if pose == "standing":
                    actor["rotate_y"].Set(randomizer.uniform(-15.0, 15.0))
                    actor["rotate_x"].Set(randomizer.uniform(-8.0, 8.0))
                elif pose == "side":
                    actor["rotate_y"].Set(randomizer.uniform(-8.0, 8.0))
                    actor["rotate_x"].Set(randomizer.choice((-90.0, 90.0)) + randomizer.uniform(-12.0, 12.0))
                else:
                    actor["rotate_y"].Set(randomizer.choice((-90.0, 90.0)) + randomizer.uniform(-12.0, 12.0))
                    actor["rotate_x"].Set(randomizer.uniform(-12.0, 12.0))
                actor["translate"].Set(Gf.Vec3d(x, y, 0.0))
                bounds = UsdGeom.BBoxCache(
                    Usd.TimeCode.Default(), [UsdGeom.Tokens.default_]
                ).ComputeWorldBound(actor["root"])
                if not bounds.GetRange().IsEmpty():
                    floor_z = float(bounds.GetRange().GetMin()[2])
                    actor["translate"].Set(Gf.Vec3d(x, y, args.floor_z - floor_z + 0.01))

            for imageable, scale_op, translate_op in occluders:
                if randomizer.random() < 0.58:
                    imageable.MakeVisible()
                    scale_op.Set(
                        Gf.Vec3f(
                            randomizer.uniform(0.12, 0.45),
                            randomizer.uniform(0.12, 0.5),
                            randomizer.uniform(0.08, 0.35),
                        )
                    )
                    fraction = randomizer.uniform(0.2, 0.78)
                    lateral = randomizer.uniform(-0.35, 0.35)
                    direction_x = math.cos(view_yaw * math.pi / 180.0)
                    direction_y = math.sin(view_yaw * math.pi / 180.0)
                    translate_op.Set(
                        Gf.Vec3d(
                            cam_x + fraction * (target_x - cam_x) - lateral * direction_y,
                            cam_y + fraction * (target_y - cam_y) + lateral * direction_x,
                            randomizer.uniform(0.15, 0.55),
                        )
                    )
                else:
                    imageable.MakeInvisible()

            for _ in range(3):
                app.update()
            rep.orchestrator.step(rt_subframes=4)
            if (frame_index + 1) % 100 == 0:
                print(f"[DATASET] Rendered {frame_index + 1}/{total_frames} frames", flush=True)

        writer.detach()
        rep.orchestrator.wait_until_complete()
        render_product.destroy()
        positive_frames, person_boxes = convert_replicator_output(
            Path(raw_temp),
            dataset_dir,
            args.seed,
            str(args.scene_usd),
            person_url,
            args.evaluation_only,
        )
    print(
        f"[DATASET] Wrote {args.count + args.negative_count} frames "
        f"({positive_frames} positive, {args.count + args.negative_count - positive_frames} empty), "
        f"{person_boxes} boxes: {dataset_dir}",
        flush=True,
    )


if __name__ == "__main__":
    raise SystemExit(main())
