"""Display per-frame Go2 YOLO segmentation and masked synthetic temperatures."""

import argparse
import os
import subprocess
from pathlib import Path

import cv2
import numpy as np
from flame_field import field

base = Path(__file__).resolve().parents[1]
out = base / "runs/bed_thermal"
titles = ["Go2 | RGB + YOLO", "Go2 | Thermal (simulated)"]


def detect(model, bgr):
    result = model(
        bgr, imgsz=416, conf=0.35, retina_masks=True, classes=[0], verbose=False
    )[0]
    mask = np.zeros(bgr.shape[:2], bool)
    if result.masks is not None:
        mask = result.masks.data.cpu().numpy().any(axis=0)
    # Clip each YOLO silhouette to luminous pixels so dark rails stay unheated.
    blue, green, red = cv2.split(bgr.astype(np.int16))
    mask &= (red > 148) & (red - blue > 90) & (green > 35)
    temp = field(mask, bgr, smooth_edges=True)
    scale = np.nan_to_num((temp - 22) / 978)
    heat = cv2.applyColorMap((255 * scale).astype("uint8"), cv2.COLORMAP_INFERNO)
    heat[~mask] = 0
    return mask, temp, heat


def text(img, label, x, y, size=0.56, color=(240, 240, 240)):
    cv2.putText(
        img, label, (x, y), cv2.FONT_HERSHEY_SIMPLEX, size, color, 1, cv2.LINE_AA
    )


def views(bgr, mask, temp, heat):
    overlay = bgr.copy()
    lines = cv2.findContours(
        mask.astype("uint8"), cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE
    )[0]
    cv2.drawContours(overlay, lines, -1, (132, 248, 58), 2, cv2.LINE_AA)
    frames = []
    for img, label in [
        (overlay, "GO2   /   FRONT RGB"),
        (heat, "GO2   /   SYNTHETIC THERMAL"),
    ]:
        panel = cv2.copyMakeBorder(
            img, 45, 51, 0, 0, cv2.BORDER_CONSTANT, value=(28, 23, 21)
        )
        text(panel, label, 16, 29)
        frames.append(panel)
    text(frames[0], "FIRE" if mask.any() else "NO FIRE", 521, 29, 0.55, (132, 248, 58))
    text(frames[0], f"YOLO SEG    |    {mask.sum():,} pixels", 16, 555)
    if mask.any():
        y, x = np.unravel_index(np.nanargmax(temp), mask.shape)
        text(frames[1], f"Peak {temp[y, x]:.1f} C", 483, 29, 0.56, (40, 198, 255))
    else:
        text(frames[1], "NO SIGNAL", 510, 29)
    bar = np.tile(np.linspace(0, 255, 420, dtype="uint8"), (12, 1))
    frames[1][544:556, 95:515] = cv2.applyColorMap(bar, cv2.COLORMAP_INFERNO)
    text(frames[1], "22 C", 25, 556)
    text(frames[1], "1000 C", 540, 556)
    return frames


def live(args, *, output=out, extra=()):
    isaac = Path(os.environ.get("ISAAC_SIM_ROOT", Path.home() / "isaacsim"))
    r, w = os.pipe()
    cmd = [
        isaac / "python.sh",
        base / "scripts/render_go2_thermal.py",
        "--fd",
        str(w),
        "--frames",
        str(args.frames),
    ]
    cmd.extend(extra)
    with (output / "render.log").open("w") as log, os.fdopen(r, "rb") as pipe:
        proc = subprocess.Popen(
            cmd, pass_fds=(w,), stdout=log, stderr=subprocess.STDOUT
        )
        os.close(w)
        try:
            while data := pipe.read(640 * 480 * 3):
                yield (
                    np.frombuffer(data, np.uint8)
                    .reshape(480, 640, 3)[:, :, ::-1]
                    .copy()
                )
        finally:
            pipe.close()
            if proc.wait() != 0:
                raise RuntimeError(
                    f"Isaac Sim exited with error. See {output}/render.log"
                )


def show(panels, first, delay, mode):
    names = [title + "  /  " + mode for title in titles]
    for i, title in enumerate(names):
        cv2.imshow(title, panels[i])
        if first:
            cv2.moveWindow(title, 220 + i * 680, 185)
    return cv2.waitKey(delay) & 255 in (27, ord("q")) or any(
        cv2.getWindowProperty(n, cv2.WND_PROP_VISIBLE) < 1 for n in names
    )


def preview():
    video = cv2.VideoCapture(str(out / "thermal.mp4"))
    if not video.isOpened():
        raise RuntimeError("No thermal.mp4. Record a run first.")
    first = True
    try:
        while True:
            ok, pair = video.read()
            if not ok:
                video.set(cv2.CAP_PROP_POS_FRAMES, 0)
                ok, pair = video.read()
                if not ok:
                    break
            if show(np.hsplit(pair, 2), first, 50, "Replay"):
                break
            first = False
    finally:
        video.release()
        cv2.destroyAllWindows()


def run(args):
    from ultralytics import YOLO

    model = None
    if args.replay:
        frames = (
            cv2.imread(str(out / f"rgb{i:03}.png")) for i in range(args.frames or 100)
        )
    else:
        frames = live(args)
    count = 0
    try:
        for k, bgr in enumerate(frames):
            if model is None:
                model = YOLO(out / "wispy_seg/weights/best.pt")
            mask, temp, heat = detect(model, bgr)
            panels = views(bgr, mask, temp, heat)
            if k == 0 or args.record:
                cv2.imwrite(str(out / f"pair{k:03}.png"), np.hstack(panels))
                cv2.imwrite(str(out / f"thermal{k:03}.png"), panels[1])
                np.savez_compressed(
                    out / f"frame{k:03}.npz",
                    bgr=bgr,
                    mask=mask,
                    celsius=temp,
                    heat=heat,
                )
            count += int(mask.any())
            if not args.headless and show(
                panels,
                k == 0,
                35 if args.replay else 1,
                "Replay" if args.replay else "Live",
            ):
                break
        if args.record:
            (out / "count.txt").write_text(str(k + 1))
        print("Frames with a mask:", count, flush=True)
    finally:
        cv2.destroyAllWindows()
        frames.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--frames", type=int, default=0)
    parser.add_argument("--record", action="store_true")
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--replay", action="store_true")
    parser.add_argument("--preview", action="store_true")
    options = parser.parse_args()
    if options.preview:
        preview()
    else:
        run(options)
