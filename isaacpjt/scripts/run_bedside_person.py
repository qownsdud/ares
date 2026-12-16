"""Measure a live pose-aware Go2 camera stream with one person beside the bed."""

import argparse
import os

import cv2
import numpy as np
from ultralytics import YOLO

import pose_thermal
from go2_thermal import base, detect, live, show, text
from go2_thermal import out as bed

out = base / "runs/person_thermal"
CYAN = (255, 220, 65)
GREEN = (120, 255, 70)


def map_person(human, temp, heat):
    # Illustrative clothing and head temperatures, no medical interpretation.
    if human.any():
        y, _x = np.where(human)
        h = (y - y.min()) / max(1, np.ptp(y))
        temp[human] = (
            29.5
            + 5.0 * np.exp(-0.5 * ((h - 0.08) / 0.064) ** 2)
            + 1.1 * np.exp(-0.5 * ((h - 0.33) / 0.16) ** 2)
        )
        colors = cv2.applyColorMap(
            np.clip((np.nan_to_num(temp) - 22) * 255 / 16, 0, 255).astype("uint8"),
            cv2.COLORMAP_OCEAN,
        )
        heat[human] = colors[human]


def process(bgr, people, fire, pose=None):
    if pose is not None:
        human, joints, score = pose_thermal.locate(bgr, pose, people)
    else:
        result = people(
            bgr, imgsz=640, classes=[0], conf=0.35, retina_masks=True, verbose=False
        )[0]
        human = np.zeros(bgr.shape[:2], bool)
        score = 0.0
        if result.masks is not None:
            # This fixture has exactly one character. Reject detached wheel fragments.
            raw = result.masks.data[0].cpu().numpy().astype("uint8")
            count, labels, stats, _ = cv2.connectedComponentsWithStats(raw)
            if count > 1:
                human = labels == (1 + np.argmax(stats[1:, cv2.CC_STAT_AREA]))
            score = float(result.boxes.conf[0]) if human.any() else 0.0
    flame, temp, heat = detect(fire, bgr)
    flame[human] = False
    overlay = bgr.copy()
    if pose is None:
        map_person(human, temp, heat)
    else:
        pose_thermal.paint(human, joints, temp, heat, overlay)
    for mask, color in [(flame, GREEN), (human, CYAN)]:
        contours = cv2.findContours(
            mask.astype("uint8"), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
        )[0]
        cv2.drawContours(overlay, contours, -1, color, 1, cv2.LINE_AA)
    panels = [
        cv2.copyMakeBorder(img, 46, 50, 0, 0, cv2.BORDER_CONSTANT, value=(28, 23, 21))
        for img in (overlay, heat)
    ]
    text(panels[0], "GO2   /   FRONT RGB", 16, 30)
    text(panels[1], "GO2   /   SYNTHETIC THERMAL", 16, 30)
    text(
        panels[0],
        f"PERSON   {score:.0%}" if score else "NO PERSON",
        16,
        558,
        0.55,
        CYAN,
    )
    text(panels[0], "FIRE" if flame.any() else "NO FIRE", 370, 558, 0.55, GREEN)
    text(panels[1], "PERSON   22 - 38 C", 16, 558, 0.54, CYAN)
    text(panels[1], "FIRE   22 - 1000 C", 365, 558, 0.54, (80, 170, 255))
    return np.hstack(panels), human, flame, temp, score


def main(args):
    out.mkdir(exist_ok=True, parents=True)
    os.chdir(out)
    pose = YOLO("yolo11n-pose.pt")
    people = YOLO("yolo11n-seg.pt")
    fire = YOLO(bed / "wispy_seg/weights/best.pt")
    for model, size in [(people, 640), (fire, 416)]:
        model(np.zeros((480, 640, 3), np.uint8), imgsz=size, verbose=False)
    frames = live(args, output=out, extra=("--person", "--benchmark"))
    records = []
    video = []
    try:
        for k, bgr in enumerate(frames):
            panel, human, flame, temp, score = process(bgr, people, fire, pose)
            assert (
                np.array_equal(np.isfinite(temp), human | flame)
                and not (human & flame).any()
            )
            records.append([k, int(human.sum()), int(flame.sum()), score])
            if k < 100:
                video.append(panel)
            if k == 0:
                cv2.imwrite("person.png", panel)
                cv2.imwrite("front.png", bgr)
                np.savez("masks.npz", human=human, flame=flame, celsius=temp)
            if not args.headless and show(np.hsplit(panel, 2), k == 0, 1, "Live"):
                break
    finally:
        cv2.destroyAllWindows()
        frames.close()
    np.savetxt(
        "detections.csv",
        records,
        delimiter=",",
        header="frame,human_pixels,fire_pixels,confidence",
    )
    print(
        "Detected frames (person, fire)",
        np.count_nonzero(np.asarray(records)[:, 1:3], axis=0),
        flush=True,
    )
    for k, panel in enumerate(video):
        cv2.imwrite(f"pair{k:03}.png", panel)
    panel, h, f, _, score = process(cv2.imread("off.png"), people, fire, pose)
    cv2.imwrite("control.png", panel)
    print("CONTROL", h.sum(), f.sum(), score, flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--frames", type=int, default=200)
    parser.add_argument("--headless", action="store_true")
    main(parser.parse_args())
