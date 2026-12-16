"""Compare the unchanged screen-height temperature model in three orientations."""

import csv

import cv2
import numpy as np
from ultralytics import YOLO
from run_bedside_person import process, out, bed, map_person


def main():
    folder = out / "postures"
    dest = folder
    dest.mkdir(exist_ok=True)
    people = YOLO(out / "yolo11n-seg.pt")
    fire = YOLO(bed / "wispy_seg/weights/best.pt")
    rows = []
    stats = []
    for name in ("standing", "supine", "prone"):
        samples = []
        for i in range(20):
            image = cv2.imread(str(folder / f"{name}_{i:02}.png"))
            panel, mask, _, temp, score = process(image, people, fire)
            hot = mask & (temp >= 34)
            stats.append([name, i, score, mask.sum(), hot.sum()])
            samples.append((score, panel, hot))
        score, panel, hot = max(samples, key=lambda item: item[0])
        print(name, sum(s > 0 for s, *_ in samples), score)
        cv2.imwrite(str(dest / f"{name}.png"), panel)
        row = panel[46:526].copy()
        row[:, 640:][hot] = (255, 55, 255)
        header = np.full((44, 1280, 3), (28, 23, 21), np.uint8)
        for x, label in [
            (16, f"{name.upper()}    /    RGB + SEG"),
            (656, "THERMAL    /    PINK = PERSON >= 34 C"),
        ]:
            cv2.putText(
                header,
                label,
                (x, 29),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.65,
                (245, 245, 245),
                1,
                cv2.LINE_AA,
            )
        rows.extend([header, row])
    cv2.imwrite(str(dest / "comparison.png"), np.vstack(rows))
    with (dest / "detections.csv").open("w") as f:
        writer = csv.writer(f)
        writer.writerow(
            ["orientation", "frame", "confidence", "pixels", "pixels_ge_34"]
        )
        writer.writerows(stats)


def manual_demo():
    # Approximate outlines traced on the two 640x480 test frames, relative to row 320.
    outlines = {
        "supine": [
            (6, 99),
            (6, 76),
            (27, 47),
            (60, 42),
            (82, 50),
            (84, 64),
            (125, 37),
            (153, 28),
            (244, 31),
            (240, 42),
            (340, 51),
            (406, 61),
            (438, 51),
            (455, 12),
            (478, 19),
            (490, 40),
            (490, 100),
            (468, 103),
            (461, 111),
            (334, 104),
            (248, 115),
            (258, 124),
            (254, 136),
            (152, 131),
            (52, 122),
            (49, 106),
            (29, 115),
        ],
        "prone": [
            (9, 77),
            (13, 52),
            (43, 28),
            (61, 26),
            (80, 36),
            (117, 24),
            (151, 24),
            (169, 30),
            (245, 21),
            (322, 42),
            (384, 31),
            (463, 39),
            (483, 52),
            (496, 126),
            (476, 132),
            (450, 90),
            (403, 81),
            (349, 89),
            (300, 100),
            (227, 105),
            (230, 112),
            (115, 112),
            (61, 91),
            (30, 97),
        ],
    }
    folder = out / "postures"
    rows = []
    for name, points in outlines.items():
        image = cv2.imread(str(folder / f"{name}_00.png"))
        mask = np.zeros(image.shape[:2], np.uint8)
        cv2.fillPoly(mask, [np.array(points) + [0, 320]], 1)
        mask = mask.astype(bool)
        temp = np.full(mask.shape, np.nan, np.float32)
        heat = np.zeros_like(image)
        map_person(mask, temp, heat)
        heat[temp >= 34] = (255, 55, 255)
        header = np.full((44, 1280, 3), (28, 23, 21), np.uint8)
        for x, label in [
            (16, name.upper() + "  /  RGB x2 BRIGHTNESS"),
            (656, "MANUAL MASK   /   PINK >= 34 C"),
        ]:
            cv2.putText(
                header,
                label,
                (x, 29),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.65,
                (245, 245, 245),
                1,
                cv2.LINE_AA,
            )
        rows.extend([header, np.hstack([cv2.add(image, image), heat])[310:]])
    cv2.imwrite(str(folder / "manual.png"), np.vstack(rows))


if __name__ == "__main__":
    main()
    manual_demo()
