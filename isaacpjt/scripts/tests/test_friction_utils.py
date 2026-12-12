"""friction_utils 단위 테스트 (pxr + PhysxSchema 필요). 실행: isaacpjt/scripts/tests/run_usd_tests.sh"""
import os
import sys

import pytest

pxr = pytest.importorskip("pxr")
pytest.importorskip("pxr.PhysxSchema")
from pxr import Gf, PhysxSchema, Usd, UsdGeom, UsdPhysics, UsdShade  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import friction_utils as fu  # noqa: E402


def _robot_stage(instanced=False):
    st = Usd.Stage.CreateInMemory()
    UsdGeom.Xform.Define(st, "/World")
    if instanced:
        # 프로토타입을 class 로 두고 instance 로 참조 (URDF 변환 에셋처럼 충돌체가 instance proxy)
        proto = UsdGeom.Xform.Define(st, "/Proto/foot_col").GetPrim()
        cube = UsdGeom.Cube.Define(st, "/Proto/foot_col/geom")
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
        st.GetPrimAtPath("/Proto").SetSpecifier(pxr.Sdf.SpecifierClass)
        assert proto
    for leg in ("FL", "FR", "RL", "RR"):
        for link in ("calf", "foot"):
            body = UsdGeom.Xform.Define(st, f"/World/Go2/{leg}_{link}").GetPrim()
            UsdPhysics.RigidBodyAPI.Apply(body)
            if instanced:
                col = st.DefinePrim(f"/World/Go2/{leg}_{link}/collisions", "Xform")
                col.GetReferences().AddInternalReference("/Proto/foot_col")
                col.SetInstanceable(True)
            else:
                c = UsdGeom.Sphere.Define(st, f"/World/Go2/{leg}_{link}/collisions")
                UsdPhysics.CollisionAPI.Apply(c.GetPrim())
    floor = UsdGeom.Cube.Define(st, "/World/Floor")
    UsdPhysics.CollisionAPI.Apply(floor.GetPrim())
    return st


def test_make_material_fields():
    st = Usd.Stage.CreateInMemory()
    m = fu.make_physics_material(st, "/M", 0.8, 0.6, "max")
    api = UsdPhysics.MaterialAPI(m.GetPrim())
    assert api.GetStaticFrictionAttr().Get() == pytest.approx(0.8)
    assert api.GetDynamicFrictionAttr().Get() == pytest.approx(0.6)
    assert api.GetRestitutionAttr().Get() == 0.0
    assert PhysxSchema.PhysxMaterialAPI(m.GetPrim()).GetFrictionCombineModeAttr().Get() == "max"


def test_apply_binds_every_collider_not_floor():
    st = _robot_stage()
    logs = []
    n = fu.apply_train_friction(st, "/World/Go2", log=logs.append)
    assert n == 8
    for p in fu.collision_prims(st, "/World/Go2"):
        info = fu.material_info(p)
        assert info["path"] == fu.TRAIN_MATERIAL_PATH
        assert (info["static"], info["dynamic"], info["friction_combine"]) == (pytest.approx(0.8), pytest.approx(0.6), "max")
        rel = UsdShade.MaterialBindingAPI(p).GetDirectBindingRel("physics")
        assert rel.GetTargets()
    assert fu.material_info(st.GetPrimAtPath("/World/Floor"))["path"] == fu.PHYSX_DEFAULT["path"]
    assert "충돌체 8/8" in logs[0]


def test_apply_deinstances_proxies():
    st = _robot_stage(instanced=True)
    before = fu.collision_prims(st, "/World/Go2")
    assert before and all(p.IsInstanceProxy() for p in before)
    n = fu.apply_train_friction(st, "/World/Go2", log=lambda s: None)
    assert n == 8
    assert all(fu.material_info(p)["static"] == pytest.approx(0.8) for p in fu.collision_prims(st, "/World/Go2"))


def test_zero_colliders_raises():
    st = Usd.Stage.CreateInMemory()
    UsdGeom.Xform.Define(st, "/World/Go2")
    with pytest.raises(RuntimeError):
        fu.apply_train_friction(st, "/World/Go2", log=lambda s: None)


def test_visual_material_counts_as_default():
    st = _robot_stage()
    vis = UsdShade.Material.Define(st, "/Looks/Ash")
    UsdShade.MaterialBindingAPI.Apply(st.GetPrimAtPath("/World/Floor")).Bind(vis)
    assert fu.material_info(st.GetPrimAtPath("/World/Floor"))["path"] == fu.PHYSX_DEFAULT["path"]


def test_describe_lists_feet_and_floor():
    st = _robot_stage()
    logs = []
    d = fu.describe_friction(st, "/World/Go2", ["/World/Floor"], log=logs.append)
    assert len(d["feet"]) == 4 and "/World/Floor" in d["floor"]
    assert any("발" in s for s in logs) and any("바닥" in s for s in logs)


def test_effective_friction_rules():
    robot = {"static": 0.8, "dynamic": 0.6, "friction_combine": "max"}
    assert fu.effective_friction(robot, fu.PHYSX_DEFAULT) == {"static": 0.8, "dynamic": 0.6, "mode": "max"}
    slick = {"static": 0.25, "dynamic": 0.22, "friction_combine": "average"}
    assert fu.effective_friction(fu.PHYSX_DEFAULT, slick)["dynamic"] == pytest.approx(0.36)
    train_floor = {"static": 1.0, "dynamic": 1.0, "friction_combine": "multiply"}
    e = fu.effective_friction({"static": 0.8, "dynamic": 0.6, "friction_combine": "multiply"}, train_floor)
    assert (e["static"], e["dynamic"]) == (pytest.approx(0.8), pytest.approx(0.6))


def test_slip_meter_counts_only_stance_and_regions():
    m = fu.SlipMeter(2, regions={"slick": (0.0, 1.0, -1.0, 1.0)})
    m.add([(0.0, 0.0), (5.0, 0.0)], [True, False], 0.005)
    m.add([(0.1, 0.0), (5.5, 0.0)], [True, False], 0.005)     # 발 0 디딤 중 0.1 m, 발 1 공중
    m.add([(0.2, 0.0), (6.0, 0.0)], [False, True], 0.005)     # 발 0 들림 → 더하지 않음
    m.add([(0.3, 0.0), (6.05, 0.0)], [True, True], 0.005)     # 발 1 디딤 0.05 (영역 밖)
    s = m.summary(moved_m=1.0)
    assert m.total == pytest.approx(0.15)
    assert s["slip_per_foot_m"] == pytest.approx(0.075)
    assert s["slip_slick_per_foot_m"] == pytest.approx(0.05)
    assert s["slip_per_m"] == pytest.approx(0.075)


def test_slip_meter_tags_and_contact_tag():
    g = [("/World/DynamicRubble", "debris"), ("/World/SlickPatch", "slick"), ("/World/RoughTerrain", "terrain")]
    assert fu.contact_tag("/World/DynamicRubble/deb_3", g) == "debris"
    assert fu.contact_tag("/World/Disaster/beam_0", g) == "other"
    assert fu.contact_tag("", g) == ""
    m = fu.SlipMeter(1)
    m.add([(0.0, 0.0)], [True], 0.01, tags=["debris"])
    m.add([(0.2, 0.0)], [True], 0.01, tags=["debris"])
    m.add([(0.3, 0.0)], [True], 0.01, tags=["terrain"])
    s = m.summary()
    assert s["on_debris_slip_per_foot_m"] == pytest.approx(0.2)
    assert s["on_terrain_slip_per_foot_m"] == pytest.approx(0.1)
    assert s["on_debris_slip_speed_mps"] == pytest.approx(20.0)


@pytest.mark.parametrize("friction,match,expect", [(None, True, (0.8, 0.6)), (None, False, (1.0, 1.0)), (0.5, False, (0.5, 0.5))])
def test_resolved_friction_reaches_feet_only(friction, match, expect):
    """--match-train-friction 이 --friction 기본값에 가려지지 않고 발 material 까지 간다 (elif 버그)."""
    from go2_multi_core import resolve_friction
    st = _robot_stage()
    fr = resolve_friction(friction, match)
    fu.apply_train_friction(st, "/World/Go2", static=fr["static"], dynamic=fr["dynamic"],
                            material_path="/World/M", foot_only=True, log=lambda s: None)
    foot = fu.material_info(st.GetPrimAtPath("/World/Go2/FL_foot/collisions"))
    assert (foot["static"], foot["dynamic"]) == (pytest.approx(expect[0]), pytest.approx(expect[1]))
    assert fu.material_info(st.GetPrimAtPath("/World/Go2/FL_calf/collisions"))["path"] == fu.PHYSX_DEFAULT["path"]
