"""Check recorded masks, exported heat and a no-fire control."""

import cv2
import numpy as np
from go2_thermal import detect, out, views
from ultralytics import YOLO

count = int((out / "count.txt").read_text())
pixels = []
for k in range(count):
    with np.load(out / f"frame{k:03}.npz") as data:
        mask, temp, heat = data["mask"], data["celsius"], data["heat"]
        assert mask.shape == temp.shape == (480, 640)
        assert np.array_equal(mask, np.isfinite(temp))
        assert np.isnan(temp[~mask]).all() and not heat[~mask].any()
        assert ((temp[mask] >= 22) & (temp[mask] <= 1000)).all()
        pixels.append(mask.sum())
print(
    f"{np.count_nonzero(pixels)}/{count} frames with masks; {min(pixels)} to {max(pixels)} pixels"
)
im = cv2.imread(str(out / "off.png"))
mask, temp, heat = detect(YOLO(out / "wispy_seg/weights/best.pt"), im)
cv2.imwrite(str(out / "off_check.png"), np.hstack(views(im, mask, temp, heat)))
assert not mask.any() and not heat.any() and np.isnan(temp).all()
print("No-fire control blank")
video = cv2.VideoCapture(str(out / "thermal.mp4"))
decoded = 0
while True:
    ok, frame = video.read()
    if not ok:
        break
    assert frame.shape == (576, 1280, 3)
    decoded += 1
assert count == decoded > 0
print("Decoded frames:", decoded)
