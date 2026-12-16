"""Train a small fixture-specific YOLO segmenter on synthetic silhouettes."""

from pathlib import Path

import cv2
import numpy as np
from ultralytics import YOLO

root = Path(__file__).resolve().parents[1]
data = root / "runs/flow_data"
for split, indices in [("train", range(64)), ("val", range(64, 76))]:
    for folder in ["images", "labels"]:
        (data / folder / split).mkdir(parents=True, exist_ok=True)
    for i in indices:
        img = cv2.imread(str(root / f"runs/flow_camera/rgb{i}.png"))
        b, g, r = cv2.split(img.astype(np.int16))
        mask = ((r - b > 38) & (r > 145)).astype("uint8")
        contours = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]
        if not contours or max(map(cv2.contourArea, contours)) < 500:
            raise RuntimeError(f"Flow missing in frame {i}")
        poly = max(contours, key=cv2.contourArea)
        points = poly.reshape(-1, 2) / [img.shape[1], img.shape[0]]
        cv2.imwrite(str(data / "images" / split / f"{i}.png"), img)
        (data / "labels" / split / f"{i}.txt").write_text(
            "0 " + " ".join(map(str, points.flatten()))
        )
config = data / "fire.yaml"
config.write_text(
    f"path: {data}\ntrain: images/train\nval: images/val\nnames: [fire]\n"
)
YOLO("yolo11n-seg.pt").train(
    data=str(config),
    project=str(root / "runs"),
    name="flow_seg",
    epochs=12,
    batch=8,
    imgsz=320,
    workers=0,
    device="cpu",
    mosaic=0,
    scale=0.15,
    plots=False,
    exist_ok=True,
)
