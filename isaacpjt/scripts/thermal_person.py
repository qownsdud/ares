"""Add a single Isaac character beside the bed, in the session layer only."""

from run_go2_person_test import PERSON_ASSET


def place_person(stage):
    from isaacsim.storage.native import get_assets_root_path
    from pxr import Gf, UsdGeom, UsdLux

    root = get_assets_root_path()
    if not root:
        raise RuntimeError("Isaac Sim asset root unavailable")
    person = UsdGeom.Xform.Define(stage, "/World/BedsidePerson")
    person.AddTranslateOp().Set(Gf.Vec3d(-14.70, 10.99, 0.002))
    person.AddRotateZOp().Set(36)
    model = stage.DefinePrim("/World/BedsidePerson/Character")
    if not model.GetReferences().AddReference(root.rstrip("/") + "/" + PERSON_ASSET):
        raise RuntimeError("Cannot load character")
    lower_arms(model)
    light = UsdLux.SphereLight.Define(stage, "/World/PersonFill")
    light.AddTranslateOp().Set(Gf.Vec3d(-14.32, 10.15, 1.45))
    light.CreateRadiusAttr(0.18)
    light.CreateTreatAsPointAttr(True)
    light.CreateIntensityAttr(3600.0)
    light.CreateColorAttr(Gf.Vec3f(1.0, 0.79, 0.63))


def lower_arms(model, seated=False):
    from pxr import Gf, Usd, UsdSkel

    p = next(p for p in Usd.PrimRange(model) if p.IsA(UsdSkel.Skeleton))
    skeleton = UsdSkel.Skeleton(p)
    joints = skeleton.GetJointsAttr().Get()
    rest = skeleton.GetRestTransformsAttr().Get()
    bind = skeleton.GetBindTransformsAttr().Get()
    # Rotate about the shoulder in skeleton space, then restore parent coordinates.
    for index, joint in enumerate(joints):
        name = joint.split("/")[-1]
        leg = seated and name.lower() in (
            "l_thigh",
            "r_thigh",
            "l_upperleg",
            "r_upperleg",
        )
        if leg or name in ("L_Upperarm", "R_Upperarm"):
            parent = bind[list(joints).index(joint.rsplit("/", 1)[0])]
            angle = 74 if name.startswith("L") else -74
            if leg:
                angle = -89
            rotation = Gf.Matrix4d(1).SetRotate(
                Gf.Rotation(Gf.Vec3d(1, 0, 0) if leg else Gf.Vec3d(0, 1, 0), angle)
            )
            pose = bind[index] * rotation
            pose.SetTranslateOnly(bind[index].ExtractTranslation())
            rest[index] = pose * parent.GetInverse()
    skeleton.GetRestTransformsAttr().Set(rest)
