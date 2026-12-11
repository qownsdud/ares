"""Render the Go2 front-camera person-detection fixture in Isaac Sim 5.1."""

import argparse
from pathlib import Path

GO2_USD = Path(__file__).resolve().parents[1] / "assets/go2/go2_from_urdf.usd"
PERSON_ASSET = "Isaac/People/Characters/F_Business_02/F_Business_02.usd"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--no-person", action="store_true")
    parser.add_argument("--person-usd", help="Override the default Isaac Sim character USD")
    args, kit_args = parser.parse_known_args()

    import sys

    sys.argv[1:] = kit_args
    from isaacsim import SimulationApp

    app = SimulationApp({"headless": args.headless})
    try:
        run(app, args)
    finally:
        app.close()


def run(app, args):
    import omni.graph.core as og
    import omni.replicator.core as rep
    import omni.timeline
    import omni.usd
    from isaacsim.core.utils.extensions import enable_extension
    from isaacsim.core.utils.viewports import set_camera_view
    from isaacsim.storage.native import get_assets_root_path
    from pxr import Gf, Usd, UsdGeom, UsdLux, UsdPhysics

    enable_extension("isaacsim.ros2.bridge")
    app.update()
    context = omni.usd.get_context()
    context.new_stage()
    stage = context.get_stage()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1)
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, "/World").GetPrim())

    floor = UsdGeom.Cube.Define(stage, "/World/Floor")
    floor.AddTranslateOp().Set(Gf.Vec3d(1.5, 0, -0.05))
    floor.AddScaleOp().Set(Gf.Vec3f(4, 3, 0.05))
    floor.CreateDisplayColorAttr([(0.24, 0.28, 0.32)])
    dome = UsdLux.DomeLight.Define(stage, "/World/Ambient")
    dome.CreateIntensityAttr(450)
    sun = UsdLux.DistantLight.Define(stage, "/World/KeyLight")
    sun.AddRotateXYZOp().Set(Gf.Vec3f(35, -25, 0))
    sun.CreateIntensityAttr(1800)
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

    if not args.no_person:
        person_url = args.person_usd
        if not person_url:
            root = get_assets_root_path()
            if not root:
                raise RuntimeError("Isaac Sim asset root is unavailable. Set --person-usd to a local copy.")
            person_url = f"{root.rstrip('/')}/{PERSON_ASSET}"
        person_mount = UsdGeom.Xform.Define(stage, "/World/Person")
        person_mount.AddTranslateOp().Set(Gf.Vec3d(3, 0, 0))
        person_mount.AddRotateZOp().Set(-90)  # NVIDIA character forward is -Y.
        person = stage.DefinePrim("/World/Person/Character")
        if not person.GetReferences().AddReference(person_url) or not any(
            prim.IsA(UsdGeom.Mesh) for prim in Usd.PrimRange(person, Usd.TraverseInstanceProxies())
        ):
            raise RuntimeError(f"Character geometry did not load: {person_url}")

    front_mount = go2.GetChild("front_camera")
    if not front_mount:
        raise RuntimeError("The Go2 USD has no front_camera link.")
    camera = UsdGeom.Camera.Define(stage, front_mount.GetPath().AppendChild("RGB"))
    # USD looks down -Z with +Y up. At the Go2 mount, +X is forward and +Z is up.
    camera.AddTransformOp().Set(Gf.Matrix4d(
        0, -1, 0, 0,
        0, 0, 1, 0,
        -1, 0, 0, 0,
        0, 0, 0, 1,
    ))
    camera.CreateFocalLengthAttr(16)
    camera.CreateHorizontalApertureAttr(24)
    camera.CreateVerticalApertureAttr(18)
    camera.CreateClippingRangeAttr(Gf.Vec2f(0.05, 30))
    render_product = rep.create.render_product(str(camera.GetPath()), (640, 480))

    keys = og.Controller.Keys
    og.Controller.edit(
        {"graph_path": "/World/Go2CameraROS", "evaluator_name": "execution"},
        {
            keys.CREATE_NODES: [
                ("Tick", "omni.graph.action.OnPlaybackTick"),
                ("Context", "isaacsim.ros2.bridge.ROS2Context"),
                ("Image", "isaacsim.ros2.bridge.ROS2CameraHelper"),
            ],
            keys.SET_VALUES: [
                ("Image.inputs:renderProductPath", render_product.path),
                ("Image.inputs:topicName", "/go2/person_test/image_raw"),
                ("Image.inputs:frameId", "go2_front_camera_optical"),
                ("Image.inputs:type", "rgb"),
                ("Image.inputs:frameSkipCount", 5),
            ],
            keys.CONNECT: [
                ("Tick.outputs:tick", "Image.inputs:execIn"),
                ("Context.outputs:context", "Image.inputs:context"),
            ],
        },
    )
    if not args.headless:
        set_camera_view(eye=(5.3, -5.1, 3.2), target=(1.5, 0, 0.65))
    timeline = omni.timeline.get_timeline_interface()
    timeline.play()
    try:
        while app.is_running():
            app.update()
    finally:
        timeline.stop()


if __name__ == "__main__":
    main()
