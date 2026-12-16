#!/usr/bin/env python3
"""Compare base and fine-tuned person detectors on held-out domains.

Each --domain is a name=dataset.yaml pair. Its val split must contain scenes,
assets, or real camera frames that were not used for training or model selection.
The script writes one CSV and one JSON report with per-domain detection metrics.
"""

import argparse
import csv
import json
from pathlib import Path

SCRIPT_DIR = Path(__file__).resolve().parent
PROJECT_ROOT = SCRIPT_DIR.parents[1]


def _parse_named_path(value: str) -> tuple[str, Path]:
    name, separator, path = value.partition("=")
    if not separator or not name.strip() or not path.strip():
        raise argparse.ArgumentTypeError("expected NAME=PATH")
    return name.strip(), Path(path.strip()).expanduser()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--domain",
        action="append",
        type=_parse_named_path,
        required=True,
        metavar="NAME=DATA_YAML",
        help="Held-out evaluation domain; repeat for each scene, asset, or real dataset",
    )
    parser.add_argument("--base", type=Path, default=PROJECT_ROOT / "yolo11n.pt")
    parser.add_argument(
        "--fine-tuned",
        type=Path,
        default=PROJECT_ROOT / "isaacpjt" / "models" / "go2_person_yolo11n.pt",
    )
    parser.add_argument("--imgsz", type=int, default=640)
    parser.add_argument("--batch", type=int, default=8)
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--device", default="auto", help="Ultralytics device, e.g. auto, cpu, 0")
    parser.add_argument(
        "--output",
        type=Path,
        default=PROJECT_ROOT / "isaacpjt" / "data" / "go2_person_domain_metrics.csv",
    )
    args = parser.parse_args()

    if args.imgsz < 32 or args.batch < 1:
        parser.error("--imgsz must be >= 32 and --batch must be positive")
    domain_names = [name for name, _ in args.domain]
    if len(set(domain_names)) != len(domain_names):
        parser.error("each --domain must have a unique name")
    for name, data_yaml in args.domain:
        if not data_yaml.is_file():
            parser.error(f"Dataset YAML for domain {name!r} does not exist: {data_yaml}")

    model_specs = [
        ("base", args.base.expanduser()),
        ("fine_tuned", args.fine_tuned.expanduser()),
    ]
    for model_name, weights in model_specs:
        if not weights.is_file():
            parser.error(f"{model_name} weights do not exist: {weights}")

    import torch
    from ultralytics import YOLO

    device = args.device
    if device == "auto":
        device = "0" if torch.cuda.is_available() else "cpu"
    if device == "cpu":
        print("[WARN] Evaluating on CPU; this is supported but will be slower.", flush=True)

    rows = []
    for model_name, weights in model_specs:
        model = YOLO(str(weights))
        for domain_name, data_yaml in args.domain:
            metrics = model.val(
                data=str(data_yaml),
                split="val",
                imgsz=args.imgsz,
                batch=args.batch,
                workers=args.workers,
                device=device,
                plots=False,
                verbose=False,
            )
            box = metrics.box
            row = {
                "domain": domain_name,
                "model": model_name,
                "weights": str(weights.resolve()),
                "precision": float(box.mp),
                "recall": float(box.mr),
                "map50": float(box.map50),
                "map50_95": float(box.map),
            }
            rows.append(row)
            print(
                f"{domain_name} | {model_name}: "
                f"P={row['precision']:.4f} R={row['recall']:.4f} "
                f"mAP50={row['map50']:.4f} mAP50-95={row['map50_95']:.4f}",
                flush=True,
            )

    output = args.output.expanduser().resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    fields = ["domain", "model", "weights", "precision", "recall", "map50", "map50_95"]
    with output.open("w", newline="", encoding="utf-8") as report_file:
        writer = csv.DictWriter(report_file, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)
    json_output = output.with_suffix(".json")
    json_output.write_text(json.dumps(rows, indent=2) + "\n", encoding="utf-8")
    print(f"[REPORT] {output}", flush=True)
    print(f"[REPORT] {json_output}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())