#!/usr/bin/env python3
"""Fine-tune the existing YOLO11n checkpoint for simulated Go2 survivor detection.

This trains from the current COCO-pretrained yolo11n.pt using the automatically
labelled hospital dataset produced by generate_go2_person_dataset.py. It keeps the
base checkpoint unchanged, writes a separate rescue-specific best.pt, evaluates the
base and fine-tuned checkpoints on the validation split, and prints precision/recall/mAP
for comparison. Optionally evaluates the final checkpoint on a held-out test dataset
and saves plots.

Run with the existing Ultralytics environment:
  ~/.venvs/go2-person/bin/python isaacpjt/scripts/train_go2_person_model.py

Synthetic validation is not proof of real-world robustness. Test the resulting weights
on separately captured Go2 frames spanning dark, lying, and partially occluded cases.
"""

import argparse
import json
import shutil
from pathlib import Path

SCRIPT_DIR = Path(__file__).resolve().parent
PROJECT_ROOT = SCRIPT_DIR.parents[1]


def _metric_line(name: str, metrics) -> str:
    box = metrics.box
    return (
        f"{name}: precision={box.mp:.4f}, recall={box.mr:.4f}, "
        f"mAP50={box.map50:.4f}, mAP50-95={box.map:.4f}"
    )


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--data",
        type=Path,
        default=PROJECT_ROOT / "isaacpjt" / "data" / "go2_person_synthetic" / "data.yaml",
    )
    parser.add_argument("--weights", type=Path, default=PROJECT_ROOT / "yolo11n.pt")
    parser.add_argument(
        "--output",
        type=Path,
        default=PROJECT_ROOT / "isaacpjt" / "models" / "go2_person_yolo11n.pt",
    )
    parser.add_argument("--epochs", type=int, default=80)
    parser.add_argument("--imgsz", type=int, default=640)
    parser.add_argument("--batch", type=int, default=8)
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--device", default="auto", help="Ultralytics device, e.g. auto, cpu, 0")
    parser.add_argument(
        "--test-data",
        type=Path,
        help="Optional held-out dataset YAML for final evaluation and plots",
    )
    parser.add_argument(
        "--test-split",
        choices=("test", "val"),
        default="test",
        help="Dataset split to evaluate; use val for --evaluation-only datasets",
    )
    parser.add_argument(
        "--test-name",
        help="Ultralytics results directory name (default: <training name>_test)",
    )
    parser.add_argument(
        "--project",
        type=Path,
        default=PROJECT_ROOT / "isaacpjt" / "runs" / "go2_person",
    )
    parser.add_argument("--name", default="yolo11n_rescue")
    parser.add_argument("--overwrite", action="store_true")
    args = parser.parse_args()

    if args.epochs < 1 or args.imgsz < 32 or args.batch < 1:
        parser.error("--epochs, --imgsz, and --batch must be positive (imgsz >= 32)")
    if not args.data.is_file():
        parser.error(f"Dataset YAML not found: {args.data}. Generate the dataset first.")
    if args.test_data is not None and not args.test_data.is_file():
        parser.error(f"Held-out test dataset YAML not found: {args.test_data}")
    if not args.weights.is_file():
        parser.error(f"Starting YOLO weights not found: {args.weights}")
    if args.output.exists() and not args.overwrite:
        parser.error(f"Output already exists; choose another --output or pass --overwrite: {args.output}")

    from ultralytics import YOLO

    device = args.device
    if device == "auto":
        import torch

        device = "0" if torch.cuda.is_available() else "cpu"
    if device == "cpu":
        print(
            "[WARN] Training on CPU. This is supported but substantially slower; "
            "use an Ultralytics environment with CUDA-enabled PyTorch for practical runs.",
            flush=True,
        )

    base = YOLO(str(args.weights))
    baseline_metrics = base.val(
        data=str(args.data),
        imgsz=args.imgsz,
        batch=args.batch,
        device=device,
        workers=args.workers,
        plots=False,
        verbose=False,
    )
    print(_metric_line("Base checkpoint", baseline_metrics), flush=True)

    base.train(
        data=str(args.data),
        epochs=args.epochs,
        imgsz=args.imgsz,
        batch=args.batch,
        workers=args.workers,
        device=device,
        project=str(args.project),
        name=args.name,
        seed=42,
        deterministic=True,
        patience=20,
        close_mosaic=10,
        hsv_h=0.015,
        hsv_s=0.7,
        hsv_v=0.8,
        degrees=20.0,
        translate=0.1,
        scale=0.5,
        fliplr=0.5,
        mosaic=0.5,
        mixup=0.1,
        plots=True,
        exist_ok=False,
    )
    best_weights = Path(base.trainer.best)
    if not best_weights.is_file():
        raise RuntimeError(f"Ultralytics training did not produce best.pt: {best_weights}")

    args.output.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(best_weights, args.output)
    tuned_metrics = YOLO(str(args.output)).val(
        data=str(args.data),
        imgsz=args.imgsz,
        batch=args.batch,
        device=device,
        workers=args.workers,
        plots=False,
        verbose=False,
    )
    print(_metric_line("Fine-tuned checkpoint", tuned_metrics), flush=True)
    print(f"[MODEL] Saved separate rescue weights to {args.output}", flush=True)

    if args.test_data is not None:
        test_name = args.test_name or f"{args.name}_test"
        test_metrics = YOLO(str(args.output)).val(
            data=str(args.test_data),
            split=args.test_split,
            imgsz=args.imgsz,
            batch=args.batch,
            device=device,
            workers=args.workers,
            project=str(args.project),
            name=test_name,
            plots=True,
            verbose=False,
        )
        box = test_metrics.box
        report = {
            "weights": str(args.output.resolve()),
            "dataset": str(args.test_data.resolve()),
            "split": args.test_split,
            "precision": float(box.mp),
            "recall": float(box.mr),
            "map50": float(box.map50),
            "map50_95": float(box.map),
        }
        results_dir = Path(test_metrics.save_dir)
        report_path = results_dir / "test_metrics.json"
        report_path.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
        print(_metric_line("Held-out test set", test_metrics), flush=True)
        print(f"[TEST] Plots and metrics saved to {results_dir}", flush=True)

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
