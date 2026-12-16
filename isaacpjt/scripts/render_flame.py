"""Render the Go2 front-camera flame fixture in Isaac Sim 5.1."""

import argparse
from pathlib import Path

GO2_USD = Path(__file__).resolve().parents[1] / "assets/go2/go2_from_urdf.usd"

OUT = GO2_USD.parents[2] / "runs/flow_camera"


def run(app, frames, output_dir):
    import carb
    import numpy as np
    import omni.replicator.core as rep
    import omni.timeline
    import omni.usd
    from isaacsim.core.utils.extensions import enable_extension
    from PIL import Image
    from pxr import Gf, Usd, UsdGeom, UsdLux, UsdPhysics

    enable_extension("omni.flowusd")
    settings = carb.settings.get_settings()
    settings.set("/rtx/flow/enabled", True)
    settings.set("/rtx/flow/maxBlocks", 4096)

    output_dir.mkdir(parents=True, exist_ok=True)
    context = omni.usd.get_context()
    app.update()
    stage = context.get_stage()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1)
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, "/World").GetPrim())

    floor = UsdGeom.Cube.Define(stage, "/World/Floor")
    floor.AddTranslateOp().Set(Gf.Vec3d(1.5, 0, -0.05))
    floor.AddScaleOp().Set(Gf.Vec3f(4, 3, 0.05))
    floor.CreateDisplayColorAttr([(0.24, 0.28, 0.32)])
    dome = UsdLux.DomeLight.Define(stage, "/World/Ambient")
    dome.CreateIntensityAttr(32)
    sun = UsdLux.DistantLight.Define(stage, "/World/KeyLight")
    sun.AddRotateXYZOp().Set(Gf.Vec3f(35, -25, 0))
    sun.CreateIntensityAttr(180)
    sun.CreateAngleAttr(5)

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
    robot_mount.AddTranslateOp().Set(Gf.Vec3d(0, 0, -robot_range.GetMin()[2]))

    front_mount = go2.GetChild("front_camera")
    if not front_mount:
        raise RuntimeError("The Go2 USD has no front_camera link.")
    camera = UsdGeom.Camera.Define(stage, front_mount.GetPath().AppendChild("RGB"))
    # USD looks down -Z with +Y up. At the Go2 mount, +X is forward and +Z is up.
    camera.AddTransformOp().Set(
        Gf.Matrix4d(
            0,
            -1,
            0,
            0,
            0,
            0,
            1,
            0,
            -1,
            0,
            0,
            0,
            0,
            0,
            0,
            1,
        )
    )
    camera.CreateFocalLengthAttr(16)
    camera.CreateHorizontalApertureAttr(24)
    camera.CreateVerticalApertureAttr(18)
    camera.CreateClippingRangeAttr(Gf.Vec2f(0.05, 30))
    root = stage.DefinePrim("/World/FlowFire")
    scene = GO2_USD.parents[2] / "scenes/hospital_fire_disaster.usd"
    emitters = []
    for kind in (
        "flowSimulate_Fire",
        "flowOffscreen_Fire",
        "flowRender_Fire",
        *(f"Fire_LobbyHearth_{i}" for i in range(3)),
    ):
        prim = stage.DefinePrim(root.GetPath().AppendChild(kind))
        prim.GetReferences().AddReference(
            str(scene), "/World/Disaster/FlowFire/" + kind
        )
        if kind.startswith("Fire_"):
            pos = prim.GetAttribute("position")
            x, y, z = pos.Get()
            emitters.append(prim)
            pos.Set(Gf.Vec3f(2.35 + y - 1.65, 0.7 - x, z))
        if kind == "flowSimulate_Fire":
            prim.GetAttribute("densityCellSize").Set(0.014)
    from omni.kit.viewport.utility import get_active_viewport

    vp = get_active_viewport()
    vp.camera_path = camera.GetPath()
    vp.resolution = (640, 480)
    settings.set("/rtx/flow/enabled", True)
    for _ in range(30):
        app.update()
    render_product = vp.get_render_product_path()
    rgb = rep.AnnotatorRegistry.get_annotator("rgb")
    rgb.attach(render_product)
    for _ in range(12):
        app.update()
    omni.timeline.get_timeline_interface().play()
    for _ in range(60):
        app.update()
    for k in range(frames):
        for j, em in enumerate(emitters):
            phase = k * 0.44 + j * 2.1
            em.GetAttribute("radius").Set(float(0.145 + 0.045 * np.sin(phase)))
            em.GetAttribute("temperature").Set(float(2.1 + 0.5 * np.sin(phase)))
            em.GetAttribute("velocity").Set(
                Gf.Vec3f(
                    0, float(0.35 * np.sin(phase)), float(1.5 + 0.8 * np.cos(phase))
                )
            )
        for _ in range(5):
            app.update()
        frame = np.asarray(rgb.get_data())
        Image.fromarray(frame[:, :, :3]).save(output_dir / f"rgb{k}.png")
        print("FLOW", k, flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--frames", type=int, default=24)
    parser.add_argument("--output", type=Path, default=OUT)
    args = parser.parse_args()
    from isaacsim import SimulationApp

    app = SimulationApp({"headless": True})
    try:
        run(app, args.frames, args.output.expanduser())
    finally:
        app.close()
