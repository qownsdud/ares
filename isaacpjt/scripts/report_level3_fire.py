"""Summarize an isolated before/after run using system Python."""

import json
from pathlib import Path

import numpy as np
from PIL import Image

out = Path(__file__).resolve().parents[1] / "runs/level3"
if not (out / "complete").exists():
    raise SystemExit("No completed fire comparison in runs/level3")
sensors = []
for name in ["before", "after"]:
    gpu = np.loadtxt(out / (name + ".csv"), delimiter=",", ndmin=2)
    stats = json.loads((out / (name + ".json")).read_text())
    print(name, stats, "GPU %, VRAM MiB", gpu.mean(axis=0), "samples", len(gpu))
    with np.load(out / (name + ".npz")) as data:
        sensors.append(dict(data, rgb=np.asarray(Image.open(out / (name + ".png")))))
for key, a in sensors[0].items():
    b = sensors[1][key]
    valid = np.isfinite(a) & np.isfinite(b)
    d = np.abs(a[valid].astype(float) - b[valid])
    print(
        key,
        a.shape,
        "finite",
        len(d),
        "finite status changed",
        np.sum(np.isfinite(a) != np.isfinite(b)),
    )
    if len(d):
        print(
            "range",
            a[valid].min(),
            a[valid].max(),
            "MAE",
            d.mean(),
            "max",
            d.max(),
            "changed > 1cm or 1 RGB level",
            np.sum(d > (1 if key == "rgb" else 0.01)),
        )
