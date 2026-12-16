"""One fixed Go2 at the Level 3 hospital bed. Stream raw front RGB via a pipe."""

import argparse
import json
import math
import os
import time
from pathlib import Path

base = Path(__file__).resolve().parents[1]
GO2_USD = base / "assets/go2/go2_from_urdf.usd"


def mount_camera(stage, cfg):
    from pxr import Gf, Usd, UsdGeom, UsdPhysics

    # Use a parent transform so that the referenced asset retains its own xform ops.
    robot_mount = UsdGeom.Xform.Define(stage, "/World/Go2")
    go2 = stage.DefinePrim("/World/Go2/Robot")
    if not GO2_USD.is_file() or not go2.GetReferences().AddReference(str(GO2_USD)):
        raise RuntimeError(f"Cannot reference Go2 USD: {GO2_USD}")

    # Freeze the imported pose for a repeatable camera test.
    for prim in Usd.PrimRange(go2):
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            UsdPhysics.RigidBodyAPI(prim).CreateRigidBodyEnabledAttr().Set(False)
        if prim.IsA(UsdPhysics.Joint):
            UsdPhysics.Joint(prim).CreateJointEnabledAttr().Set(False)
    bounds = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])
    robot_range = bounds.ComputeWorldBound(go2).ComputeAlignedRange()
    if robot_range.IsEmpty():
        raise RuntimeError(f"Go2 geometry did not load: {GO2_USD}")
    x, y = -12.90, 9.02
    fx, fy, _ = cfg["position"]
    robot_mount.AddTranslateOp().Set(Gf.Vec3d(x, y, -robot_range.GetMin()[2]))
    robot_mount.AddRotateZOp().Set(math.degrees(math.atan2(fy - y, fx - x)))

    front_mount = go2.GetChild("front_camera")
    if not front_mount:
        raise RuntimeError("The Go2 USD has no front_camera link.")
    camera = UsdGeom.Camera.Define(stage, front_mount.GetPath().AppendChild("RGB"))
    # USD looks down -Z with +Y up. At the Go2 mount, +X is forward and +Z is up.
    pitch = math.radians(
        9
        if cfg.get("postures")
        else 18
        if cfg.get("person")
        else 24
        if cfg.get("attach_to")
        else 17
    )
    c, s = math.cos(pitch), math.sin(pitch)
    camera.AddTransformOp().Set(
        Gf.Matrix4d(0, -1, 0, 0, -s, 0, c, 0, -c, 0, -s, 0, 0, 0, 0, 1)
    )
    camera.CreateFocalLengthAttr(
        12 if cfg.get("person") else 14 if cfg.get("attach_to") else 8.2
    )
    camera.CreateHorizontalApertureAttr(24)
    camera.CreateVerticalApertureAttr(18)
    camera.CreateClippingRangeAttr(Gf.Vec2f(0.05, 30))
    return camera.GetPath()


def run(app, args):
    import numpy as np
    import omni.replicator.core as rep
    import omni.timeline
    import omni.usd
    from isaacsim.core.utils.extensions import enable_extension
    from omni.kit.viewport.utility import get_active_viewport
    from PIL import Image

    from level3_fire import Level3Fire

    cfg = json.loads((base / "config/level3_fire.json").read_text())
    out = base / "runs" / ("person_thermal" if args.person else "bed_thermal")
    if args.postures:
        out = base / "runs/person_thermal/postures"
        args.person = True
        cfg["postures"] = True
    if args.output is not None:
        out = args.output.expanduser().resolve()
    out.mkdir(exist_ok=True, parents=True)
    ctx = omni.usd.get_context()
    ctx.open_stage(str(base / "scenes/hospital_fire_disaster.usd"))
    stage = ctx.get_stage()
    stage.SetEditTarget(stage.GetSessionLayer())
    for name in ["FlowFire", "SmokeCanopy", "Lights"]:
        prim = stage.GetPrimAtPath("/World/Disaster/" + name)
        if prim:
            prim.SetActive(False)
    enable_extension("omni.flowusd")
    vp = get_active_viewport()
    vp.resolution = (640, 480)
    from isaacsim.core.utils.viewports import set_camera_view

    set_camera_view(eye=np.array(cfg["eye"]), target=np.array(cfg["target"]))
    print("Warming up", flush=True)
    for _ in range(40):
        app.update()
    print("Mounting", flush=True)
    if args.person:
        from thermal_person import place_person

        cfg["person"] = True
        place_person(stage)
    path = mount_camera(stage, cfg)
    for _ in range(10):
        app.update()
    vp.camera_path = path
    for _ in range(25):
        app.update()
    print("RGB", flush=True)
    rgb = rep.AnnotatorRegistry.get_annotator("rgb")
    rgb.attach(vp.get_render_product_path())
    for _ in range(15):
        app.update()
    tl = omni.timeline.get_timeline_interface()
    tl.play()
    for _ in range(40):
        app.update()

    def read():
        frame = np.asarray(rgb.get_data())[:, :, :3].copy()
        if frame.shape != (480, 640, 3) or str(vp.camera_path) != str(path):
            raise RuntimeError("Unexpected camera or RGB resolution")
        return frame

    Image.fromarray(read()).save(out / "off.png")
    fire = Level3Fire(stage, cfg)
    stream = os.fdopen(args.fd, "wb") if args.fd is not None else None
    for _ in range(130):
        fire.update(tl.get_current_time())
        app.update()

    if args.postures:
        from pxr import UsdGeom

        body = UsdGeom.Xform(stage.GetPrimAtPath("/World/BedsidePerson"))
        move, yaw = body.GetOrderedXformOps()
        tilt = body.AddRotateXOp()
        for name, angle, z in [
            ("standing", 0, 0.002),
            ("supine", -90, 0.15),
            ("prone", 90, 0.16),
            ("seated",0,-0.77),
        ]:
            yaw.Set(25 if not angle else 101 if angle < 0 else -79)
            tilt.Set(angle)
            move.Set((-13.48, 10.44, z) if not angle else (-12.65, 10.60, z))
            if name == "seated":
                from thermal_person import lower_arms
                lower_arms(stage.GetPrimAtPath("/World/BedsidePerson/Character"), seated=True)
                yaw.Set(76)
                move.Set((-13.75,10.50,z))
            for i in range(50):
                fire.update(tl.get_current_time())
                app.update()
                if i >= 30:
                    Image.fromarray(read()).save(out / f"{name}_{i - 30:02}.png")
        return

    def stamp():
        return time.perf_counter(), tl.get_current_time()

    if args.benchmark:
        start = stamp()
        for _ in range(360):
            fire.update(tl.get_current_time())
            app.update()
        end = stamp()
        (out / "baseline.json").write_text(
            json.dumps({"wall": end[0] - start[0], "sim": end[1] - start[1]})
        )
        print("BASELINE", end[0] - start[0], end[1] - start[1], flush=True)
    timing = (out / "clock.csv").open("w", buffering=1) if args.benchmark else None
    k = 0
    while not args.frames or k < args.frames:
        for _ in range(3):
            fire.update(tl.get_current_time())
            app.update()
        frame = read()
        if stream:
            try:
                stream.write(frame.tobytes())
            except BrokenPipeError:
                break
        else:
            Image.fromarray(frame).save(out / f"rgb{k:03}.png")
        if timing:
            wall, sim = stamp()
            timing.write(f"{k},{wall},{sim}\n")
        k += 1
        if k % 20 == 0:
            print("THERMAL RGB", k, flush=True)
    if timing:
        timing.close()
    if stream:
        stream.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--frames", type=int, default=100)
    parser.add_argument("--person", action="store_true")
    parser.add_argument("--postures", action="store_true")
    parser.add_argument("--benchmark", action="store_true")
    parser.add_argument("--fd", type=int)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    from isaacsim import SimulationApp

    app = SimulationApp({"headless": True, "width": 640, "height": 480})
    try:
        run(app, args)
    finally:
        app.close()
