"""Segment rendered Go2 RGB and map synthetic flame temperatures."""

import argparse
from pathlib import Path

import cv2
import numpy as np
from PIL import Image
from ultralytics import YOLO

from flame_field import field

runs = Path(__file__).resolve().parents[1] / "runs"
out = runs / "flow_camera"


def process(model, k):
    bgr = cv2.imread(str(out / f"rgb{k}.png"))
    result = model(bgr, imgsz=320, retina_masks=True, conf=0.35, verbose=False)[0]
    mask = np.zeros(bgr.shape[:2], bool)
    if result.masks is not None:
        mask = result.masks.data.cpu().numpy().any(axis=0)
    projected = field(mask, bgr)
    np.save(out / f"celsius{k}.npy", projected)
    cv2.imwrite(str(out / f"mask{k}.png"), mask.astype("uint8") * 255)
    print(f"frame {k}: mapped pixels {np.isfinite(projected).sum()}")
    scale = np.nan_to_num((projected - 22) / 978)
    heat = cv2.applyColorMap((scale * 255).astype("uint8"), cv2.COLORMAP_INFERNO)
    overlay = bgr.copy()
    overlay[mask] = 0.55 * overlay[mask] + np.array([90, 100, 0])
    panel = np.hstack([img[:, 140:500] for img in (bgr, overlay, heat)])
    for x, title in enumerate(["Go2 RGB", "YOLO fire mask", "Synthetic temperature"]):
        cv2.rectangle(panel, (360 * x, 0), (360 * x + 359, 48), (32, 25, 22), -1)
        cv2.putText(
            panel,
            title,
            (360 * x + 16, 32),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.72,
            (255, 255, 255),
            1,
            cv2.LINE_AA,
        )
    heatbar = np.tile(np.arange(256, dtype="uint8"), (12, 1))
    panel[413:425, 772:1028] = cv2.applyColorMap(heatbar, cv2.COLORMAP_INFERNO)
    for x, label in [(772, "22 C"), (975, "1000 C")]:
        cv2.putText(panel, label, (x, 448), 0, 0.48, (255, 255, 255), 1, cv2.LINE_AA)
    cv2.imwrite(str(out / f"panel{k}.png"), panel)
    return Image.fromarray(panel[:, :, ::-1])


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--frames", type=int, default=24)
    args = parser.parse_args()
    model = YOLO(runs / "flow_seg/weights/best.pt")
    images = [process(model, k) for k in range(args.frames)]
    images[0].save(
        out / "preview.gif",
        save_all=True,
        append_images=images[1:],
        duration=90,
        loop=0,
    )
