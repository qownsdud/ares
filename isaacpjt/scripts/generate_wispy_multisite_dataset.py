#!/usr/bin/env python3
"""Generate and merge fresh Isaac Sim captures at several physical fire locations."""

from __future__ import annotations

import argparse
import json
import os
import shutil
import subprocess
import tempfile
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[2]
GENERATOR = Path(__file__).with_name("generate_wispy_curriculum_dataset.py")
DEFAULT_POSITIONS = ((0.0, 0.0, 0.33), (1.0, 0.6, 0.33), (-1.1, -0.8, 0.33))


def _copy_site_dataset(source: Path, destination: Path, site_index: int) -> list[dict]:
    records = []
    prefix = f"site{site_index:02d}_"
    for split in ("train", "val"):
        for kind in ("images", "labels"):
            source_dir = source / kind / split
            destination_dir = destination / kind / split
            destination_dir.mkdir(parents=True, exist_ok=True)
            for path in sorted(source_dir.glob("*")):
                target = destination_dir / f"{prefix}{path.name}"
                shutil.copy2(path, target)

    preview_dir = destination / "previews"
    preview_dir.mkdir(parents=True, exist_ok=True)
    for path in sorted((source / "previews").glob("*.png")):
        shutil.copy2(path, preview_dir / f"{prefix}{path.name}")

    with (source / "frames.jsonl").open(encoding="utf-8") as source_records:
        for line in source_records:
            record = json.loads(line)
            record["name"] = prefix + record["name"]
            record["site_index"] = site_index
            records.append(record)
    return records


def _merge(sources: list[Path], output: Path, staging: Path) -> dict:
    manifests = [json.loads((source / "generation.json").read_text(encoding="utf-8")) for source in sources]
    records = []
    for index, source in enumerate(sources):
        records.extend(_copy_site_dataset(source, staging, index))

    (staging / "data.yaml").write_text(
        f"path: {output.as_posix()}\n"
        "train: images/train\n"
        "val: images/val\n"
        "names:\n  0: fire\n",
        encoding="utf-8",
    )
    with (staging / "frames.jsonl").open("w", encoding="utf-8") as records_file:
        for record in records:
            records_file.write(json.dumps(record, sort_keys=True) + "\n")

    positive_count = sum(int(manifest["positive_frames"]) for manifest in manifests)
    negative_count = sum(int(manifest["negative_frames"]) for manifest in manifests)
    difficulty_views = {name: 0 for name in ("easy", "medium", "hard")}
    for manifest in manifests:
        for name, count in manifest["difficulty_views"].items():
            difficulty_views[name] += int(count)
    mean_blue = sum(
        float(manifest["mean_blue_pixels"]) * int(manifest["positive_frames"])
        for manifest in manifests
    ) / max(positive_count, 1)

    merged = {
        "source_asset": manifests[0]["source_asset"],
        "source_script": str(GENERATOR),
        "camera": "Go2 front_camera RGB",
        "image_size": manifests[0]["image_size"],
        "positive_frames": positive_count,
        "negative_frames": negative_count,
        "fire_sites": [
            {
                "position_world_m": manifest["fire_position_world_m"],
                "positive_frames": manifest["positive_frames"],
                "negative_frames": manifest["negative_frames"],
            }
            for manifest in manifests
        ],
        "difficulty_views": difficulty_views,
        "mean_blue_pixels": mean_blue,
        "label_method": manifests[0]["label_method"],
        "warning": "Synthetic-only pretraining data. Inspect previews and validate on held-out real Go2 frames.",
    }
    (staging / "generation.json").write_text(json.dumps(merged, indent=2) + "\n", encoding="utf-8")
    return merged


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--count-per-site", type=int, default=240)
    parser.add_argument("--negative-count-per-site", type=int, default=40)
    parser.add_argument("--frames-per-view", type=int, default=4)
    parser.add_argument("--warmup-frames", type=int, default=300)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument(
        "--output",
        type=Path,
        default=PROJECT_ROOT / "isaacpjt" / "runs" / "wispy_curriculum_multisite",
    )
    parser.add_argument(
        "--isaac-python",
        type=Path,
        default=Path(os.environ.get("ISAAC_SIM_ROOT", Path.home() / "isaacsim")) / "python.sh",
    )
    args = parser.parse_args()
    if (
        args.count_per_site < 2
        or args.negative_count_per_site < 0
        or args.frames_per_view < 1
        or args.warmup_frames < 0
    ):
        parser.error("Counts must be positive, frames-per-view at least 1, and warmup non-negative")
    args.output = args.output.expanduser().resolve()
    args.isaac_python = args.isaac_python.expanduser().resolve()
    if not args.isaac_python.is_file():
        parser.error(f"Isaac Sim Python launcher not found: {args.isaac_python}")
    if (
        args.output.exists()
        or args.output.with_name(args.output.name + ".partial").exists()
        or args.output.with_name(args.output.name + ".failed").exists()
    ):
        parser.error(f"Output already exists: {args.output}")

    staging = args.output.with_name(args.output.name + ".partial")
    staging.mkdir(parents=True)
    try:
        with tempfile.TemporaryDirectory(prefix="ares_wispy_sites_") as temporary:
            temporary_root = Path(temporary)
            site_paths = []
            for index, position in enumerate(DEFAULT_POSITIONS):
                site_output = temporary_root / f"site{index:02d}"
                command = [
                    str(args.isaac_python),
                    str(GENERATOR),
                    "--count",
                    str(args.count_per_site),
                    "--negative-count",
                    str(args.negative_count_per_site),
                    "--frames-per-view",
                    str(args.frames_per_view),
                    "--warmup-frames",
                    str(args.warmup_frames),
                    "--seed",
                    str(args.seed + index),
                    "--fire-position",
                    *(str(value) for value in position),
                    "--output",
                    str(site_output),
                ]
                print(
                    f"[MULTISITE] Capturing site {index + 1}/{len(DEFAULT_POSITIONS)} "
                    f"at {position}",
                    flush=True,
                )
                subprocess.run(command, check=True, cwd=PROJECT_ROOT)
                manifest_path = site_output / "generation.json"
                if not manifest_path.is_file():
                    failed_output = site_output.with_name(site_output.name + ".failed")
                    failure_path = failed_output / "failure.txt"
                    details = failure_path.read_text(encoding="utf-8") if failure_path.is_file() else "no manifest produced"
                    diagnostic_image = failed_output / "visibility_failure.png"
                    if diagnostic_image.is_file():
                        shutil.copy2(
                            diagnostic_image,
                            staging / f"site{index:02d}_visibility_failure.png",
                        )
                    raise RuntimeError(f"Site {index + 1} failed: {details.strip()}")
                site_manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
                if (
                    site_manifest["positive_frames"] != args.count_per_site
                    or site_manifest["negative_frames"] != args.negative_count_per_site
                ):
                    raise RuntimeError(f"Site {index + 1} produced incomplete sample counts")
                site_paths.append(site_output)
            manifest = _merge(site_paths, args.output, staging)
        staging.rename(args.output)
    except Exception as error:
        (staging / "failure.txt").write_text(f"{type(error).__name__}: {error}\n", encoding="utf-8")
        failed = args.output.with_name(args.output.name + ".failed")
        staging.rename(failed)
        print(f"[MULTISITE][ERROR] {type(error).__name__}: {error}", flush=True)
        return 1

    print(
        f"[MULTISITE] Complete: {args.output} "
        f"(positive={manifest['positive_frames']}, negative={manifest['negative_frames']})",
        flush=True,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
