"""Fit a one-view WispyFire segmentation model using rendered RGB pseudo-labels."""

from pathlib import Path

import cv2
import numpy as np
from ultralytics import YOLO

out = Path(__file__).resolve().parents[1] / "runs/bed_thermal"
data = out / "labels_wispy"
for split, indices in [("train", range(64)), ("val", range(64, 76))]:
    for folder in ["images", "labels"]:
        (data / folder / split).mkdir(parents=True, exist_ok=True)
    for k in indices:
        im = cv2.imread(str(out / f"rgb{k:03}.png"))
        b, g, r = cv2.split(im.astype("i"))
        mask = ((r > 168) & (r - b > 95) & (g > 40)).astype("uint8")
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
        polys = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]
        labels = []
        for poly in polys:
            if cv2.contourArea(poly) < 350:
                continue
            points = cv2.approxPolyDP(poly, 1.2, True).reshape(-1, 2) / [
                im.shape[1],
                im.shape[0],
            ]
            labels.append("0 " + " ".join(map(str, points.flatten())))
        if not labels:
            raise RuntimeError(f"No visible fire in RGB {k}")
        (data / "labels" / split / f"{k}.txt").write_text("\n".join(labels))
        cv2.imwrite(str(data / "images" / split / f"{k}.png"), im)
    if split == "val":
        continue
    cv2.imwrite(
        str(data / "images" / split / "off.png"), cv2.imread(str(out / "off.png"))
    )
    (data / "labels" / split / "off.txt").write_text("")
config = data / "fire.yaml"
config.write_text(
    f"path: {data}\ntrain: images/train\nval: images/val\nnames: [fire]\n"
)
YOLO("yolo11n-seg.pt").train(
    data=str(config),
    project=str(out),
    name="wispy_seg",
    epochs=16,
    batch=8,
    imgsz=416,
    workers=0,
    device="cpu",
    mosaic=0,
    scale=0.12,
    plots=False,
    exist_ok=True,
)
