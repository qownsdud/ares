"""Compare elapsed Isaac timeline and host monotonic clock on the same run."""

import json
from pathlib import Path

import numpy as np

out = Path(__file__).resolve().parents[1] / "runs/person_thermal"
baseline = json.loads((out / "baseline.json").read_text())
clock = np.loadtxt(out / "clock.csv", delimiter=",", ndmin=2)
detections = np.loadtxt(out / "detections.csv", delimiter=",", ndmin=2)
clock = clock[: len(detections)]
if len(clock) < 2 or not np.array_equal(clock[:, 0], detections[:, 0]):
    raise ValueError("Need at least two matching clock and detection samples")
wall, sim = clock[-1, 1:] - clock[0, 1:]


def stats(wall, sim):
    return {
        "wall_seconds": float(wall),
        "sim_seconds": float(sim),
        "rtf": float(sim / wall),
        "drift_seconds": float(sim - wall),
    }


report = {
    "render": stats(**baseline),
    "live": stats(wall, sim),
    "frames": len(clock),
    "person": int((detections[:, 1] > 0).sum()),
    "fire": int((detections[:, 2] > 0).sum()),
    "both": int((detections[:, 1:3] > 0).all(axis=1).sum()),
}
windows = []
for k in range(0, len(clock) - 20, 20):
    windows.append(stats(*(clock[k + 20, 1:] - clock[k, 1:])))
report["per_20_intervals"] = windows
result = json.dumps(report, indent=2)
(out / "report.json").write_text(result)
print(result)
