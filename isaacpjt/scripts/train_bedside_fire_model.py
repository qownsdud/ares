#!/usr/bin/env python3
"""Fine-tune a fire segmentation checkpoint on existing positives and hard negatives."""

import argparse
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_START = (
    Path.home()
    / "ares"
    / "isaacpjt"
    / "runs"
    / "bed_thermal"
    / "wispy_seg"
    / "weights"
    / "best.pt"
)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data", type=Path, required=True, help="Generated data.yaml")
    parser.add_argument("--weights", type=Path, default=DEFAULT_START)
    parser.add_argument("--project", type=Path, default=PROJECT_ROOT / "isaacpjt" / "runs")
    parser.add_argument("--name", default="fire_hardneg_finetune")
    parser.add_argument("--epochs", type=int, default=60)
    parser.add_argument("--imgsz", type=int, default=640)
    parser.add_argument("--batch", type=int, default=8)
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--device", default="0")
    args = parser.parse_args()

    args.data = args.data.expanduser().resolve()
    args.weights = args.weights.expanduser().resolve()
    if not args.data.is_file():
        parser.error(f"Dataset YAML not found: {args.data}")
    if not args.weights.is_file():
        parser.error(f"Starting fire checkpoint not found: {args.weights}")
    if args.epochs < 1 or args.imgsz < 32 or args.batch < 1 or args.workers < 0:
        parser.error("--epochs, --batch, and --imgsz must be positive; --workers >= 0")

    from ultralytics import YOLO

    model = YOLO(str(args.weights))
    if model.task != "segment":
        raise RuntimeError(
            f"Expected a YOLO segmentation checkpoint, got task={model.task!r}"
        )
    baseline = model.val(
        data=str(args.data),
        imgsz=args.imgsz,
        batch=args.batch,
        workers=args.workers,
        device=args.device,
        plots=True,
        project=str(args.project),
        name=f"{args.name}_baseline",
    )
    print(
        f"[BASELINE] precision={baseline.box.mp:.4f} "
        f"recall={baseline.box.mr:.4f} mAP50={baseline.box.map50:.4f} "
        f"mAP50-95={baseline.box.map:.4f}",
        flush=True,
    )

    model.train(
        data=str(args.data),
        epochs=args.epochs,
        imgsz=args.imgsz,
        batch=args.batch,
        workers=args.workers,
        device=args.device,
        project=str(args.project),
        name=args.name,
        seed=42,
        deterministic=True,
        patience=15,
        close_mosaic=8,
        hsv_h=0.015,
        hsv_s=0.55,
        hsv_v=0.45,
        degrees=8.0,
        translate=0.08,
        scale=0.35,
        fliplr=0.5,
        mosaic=0.25,
        plots=True,
        exist_ok=False,
    )
    best = Path(model.trainer.best)
    if not best.is_file():
        raise RuntimeError(f"Training did not produce best.pt: {best}")

    tuned = YOLO(str(best)).val(
        data=str(args.data),
        imgsz=args.imgsz,
        batch=args.batch,
        workers=args.workers,
        device=args.device,
        plots=True,
        project=str(args.project),
        name=f"{args.name}_validation",
    )
    print(
        f"[FINETUNED] precision={tuned.box.mp:.4f} "
        f"recall={tuned.box.mr:.4f} mAP50={tuned.box.map50:.4f} "
        f"mAP50-95={tuned.box.map:.4f}",
        flush=True,
    )
    print(f"[MODEL] {best.resolve()}", flush=True)
    print(f"[PLOTS] {tuned.save_dir}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
