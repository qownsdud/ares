"""Evaluate fixed Go2 frames without feeding posture labels to either network."""

import csv
import os

import cv2
import numpy as np
from ultralytics import YOLO

from run_bedside_person import bed, out, process


def main():
    os.chdir(out)
    people = YOLO("yolo11n-seg.pt")
    pose = YOLO("yolo11n-pose.pt")
    fire = YOLO(bed / "wispy_seg/weights/best.pt")
    folder = out / "postures"
    rows = []
    with (folder / "pose.csv").open("w") as f:
        log = csv.writer(f)
        log.writerow(
            [
                "posture",
                "frame",
                "pose_conf",
                "person_pixels",
                "fire_pixels",
                "peak_x",
                "peak_y",
                "max_C",
            ]
        )
        for name in ("standing", "supine", "prone", "seated"):
            hits = 0
            for i in range(20):
                image = cv2.imread(str(folder / f"{name}_{i:02}.png"))
                if image is None:
                    raise FileNotFoundError("Render --postures first")
                panel, mask, flame, t, score = process(image, people, fire, pose)
                assert not (mask & flame).any() and np.array_equal(
                    np.isfinite(t), mask | flame
                )
                peak = []
                if mask.any():
                    hits += 1
                    y, x = np.unravel_index(np.argmax(np.where(mask, t, -1)), t.shape)
                    peak = [x, y, t[y, x]]
                log.writerow([name, i, score, mask.sum(), flame.sum(), *peak])
                if i == 0:
                    cv2.imwrite(str(folder / f"pose_{name}.png"), panel)
                    np.savez_compressed(
                        folder / f"pose_{name}.npz", human=mask, celsius=t, fire=flame
                    )
                    cv2.putText(
                        panel,
                        name.upper(),
                        (450, 30),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.65,
                        (255, 255, 255),
                        1,
                    )
                    rows.append(panel)
            print(name, hits, flush=True)
    cv2.imwrite(str(folder / "pose.png"), np.vstack(rows))


if __name__ == "__main__":
    main()
