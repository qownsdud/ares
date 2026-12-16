"""Isolated hospital fire comparison on a disposable session layer."""

import argparse
import json
import subprocess
import time
from pathlib import Path

from isaacsim import SimulationApp

base = Path(__file__).resolve().parents[1]
parser = argparse.ArgumentParser()
parser.add_argument("--config", type=Path, default=base / "config/level3_fire.json")
parser.add_argument("--gui", action="store_true")
args = parser.parse_args()
cfg = json.loads(args.config.read_text())
out = base / "runs/level3"
out.mkdir(exist_ok=True, parents=True)
(out / "complete").unlink(missing_ok=True)
app = SimulationApp({"headless": not args.gui, "width": 960, "height": 540})


def run():
    import numpy as np
    import omni.kit.commands
    import omni.replicator.core as rep
    import omni.timeline
    import omni.usd
    import psutil
    from isaacsim.core.utils.extensions import enable_extension
    from isaacsim.core.utils.viewports import set_camera_view
    from omni.kit.viewport.utility import get_active_viewport
    from PIL import Image
    from pxr import Gf, UsdGeom, UsdPhysics

    ctx = omni.usd.get_context()
    ctx.open_stage(str(base / "scenes/hospital_fire_disaster.usd"))
    stage = ctx.get_stage()
    stage.SetEditTarget(stage.GetSessionLayer())
    for path in [
        "/World/Disaster/FlowFire",
        "/World/Disaster/SmokeCanopy",
        "/World/Disaster/Lights",
    ]:
        p = stage.GetPrimAtPath(path)
        if p:
            p.SetActive(False)
    enable_extension("omni.flowusd")
    enable_extension("isaacsim.sensors.physx")
    from isaacsim.sensors.physx import _range_sensor
    from level3_fire import Level3Fire

    vp = get_active_viewport()
    vp.resolution = (960, 540)
    set_camera_view(
        eye=np.array(cfg["eye"]),
        target=np.array(cfg["target"]),
    )
    cam = UsdGeom.Camera(stage.GetPrimAtPath(vp.camera_path))
    cam.GetFocalLengthAttr().Set(cam.GetHorizontalApertureAttr().Get() * 0.31)
    if not any(p.IsA(UsdPhysics.Scene) for p in stage.Traverse()):
        UsdPhysics.Scene.Define(stage, "/World/BenchPhysics")
    _, lid = omni.kit.commands.execute(
        "RangeSensorCreateLidar",
        path="/World/TestScan",
        parent=None,
        min_range=0.1,
        max_range=25.0,
        draw_points=False,
        draw_lines=False,
        horizontal_fov=360.0,
        vertical_fov=30.0,
        horizontal_resolution=0.5,
        vertical_resolution=2.0,
        rotation_rate=0.0,
        high_lod=False,
        yaw_offset=0.0,
    )
    UsdGeom.XformCommonAPI(lid.GetPrim()).SetTranslate(Gf.Vec3d(*cfg["eye"]))
    scanner = _range_sensor.acquire_lidar_sensor_interface()
    for _ in range(45):
        app.update()
    rgb, dep = [
        rep.AnnotatorRegistry.get_annotator(n)
        for n in ["rgb", "distance_to_image_plane"]
    ]
    for a in [rgb, dep]:
        a.attach(vp.get_render_product_path())
    for _ in range(12):
        app.update()
    tl = omni.timeline.get_timeline_interface()
    tl.play()
    fire = None

    def step():
        if fire:
            fire.update(tl.get_current_time())
        app.update()

    def snap(name):
        Image.fromarray(np.asarray(rgb.get_data())[:, :, :3]).save(
            out / (name + ".png")
        )
        np.savez(
            out / (name + ".npz"),
            depth=dep.get_data(),
            lidar=scanner.get_linear_depth_data("/World/TestScan"),
        )
        print("SNAP", name, flush=True)

    for name in ["before", "after"]:
        if name == "after":
            if not cfg["enabled"]:
                break
            fire = Level3Fire(stage, cfg)
        for _ in range(190):
            step()
        snap(name)
        with (out / (name + ".csv")).open("w") as f:
            monitor = subprocess.Popen(
                [
                    "nvidia-smi",
                    "--query-gpu=utilization.gpu,memory.used",
                    "--format=csv,noheader,nounits",
                    "-lms",
                    "250",
                ],
                stdout=f,
            )
            try:
                psutil.cpu_percent()
                wall = time.perf_counter()
                sim = tl.get_current_time()
                for _ in range(550):
                    step()
                elapsed = time.perf_counter() - wall
                result = {
                    "seconds": elapsed,
                    "rtf": (tl.get_current_time() - sim) / elapsed,
                    "cpu": psutil.cpu_percent(),
                    "fps": 550 / elapsed,
                }
                print("RESULT", name, result, flush=True)
                (out / (name + ".json")).write_text(json.dumps(result))
            finally:
                monitor.terminate()
                monitor.wait()
    if fire:
        for i in range(100):
            for _ in range(3):
                step()
            Image.fromarray(np.asarray(rgb.get_data())[:, :, :3]).save(
                out / f"fire{i:03}.png"
            )
        (out / "complete").touch()
    while args.gui and app.is_running():
        step()


try:
    run()
finally:
    app.close()
