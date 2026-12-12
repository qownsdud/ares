"""physx_match 단위 테스트 (pxr 필요). 실행: isaacpjt/scripts/tests/run_usd_tests.sh"""
import os
import sys

import pytest

pytest.importorskip("pxr.PhysxSchema")
from pxr import Usd, UsdGeom, UsdPhysics  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import physx_match as pm  # noqa: E402


def _stage():
    st = Usd.Stage.CreateInMemory()
    UsdPhysics.Scene.Define(st, "/physicsScene")
    base = UsdGeom.Xform.Define(st, "/World/Go2/base").GetPrim()
    UsdPhysics.ArticulationRootAPI.Apply(base)
    for n in ("base", "FL_calf"):
        UsdPhysics.RigidBodyAPI.Apply(UsdGeom.Xform.Define(st, f"/World/Go2/{n}").GetPrim())
    UsdPhysics.RigidBodyAPI.Apply(UsdGeom.Xform.Define(st, "/World/Box").GetPrim())
    return st


def test_parse_items():
    assert pm.parse_items("") == []
    assert pm.parse_items("all") == list(pm.ITEMS)
    assert pm.parse_items("solver,ccd") == ["ccd", "solver"]
    with pytest.raises(ValueError):
        pm.parse_items("ccd,typo")


def test_defaults_are_reported_then_matched():
    st = _stage()
    items = [i for i in pm.ITEMS if i != "asset"]
    rep = pm.usd_report(st, "/World/Go2", "/physicsScene")
    assert rep["links"] == 2
    assert rep["body"]["angularDamping"]["authored"] == 0
    assert float(rep["body"]["angularDamping"]["values"][0]) == pytest.approx(0.05)
    assert len(pm.check_applied(rep, items)) > 0
    pm.apply_scene(st, "/physicsScene", items)
    assert pm.apply_robot(st, "/World/Go2", items) == 2
    rep = pm.usd_report(st, "/World/Go2", "/physicsScene")
    assert pm.check_applied(rep, items) == []
    assert rep["scene"]["enableExternalForcesEveryIteration"] == ["True", True]


def test_only_selected_item_and_only_robot():
    st = _stage()
    pm.apply_robot(st, "/World/Go2", ["depenetration"])
    rep = pm.usd_report(st, "/World/Go2", "/physicsScene")
    assert rep["body"]["maxDepenetrationVelocity"]["values"] == ["1.0"]
    assert rep["body"]["angularDamping"]["authored"] == 0
    assert not st.GetPrimAtPath("/World/Box").GetAttribute("physxRigidBody:maxDepenetrationVelocity").HasAuthoredValue()


def test_missing_robot_raises():
    st = _stage()
    UsdGeom.Xform.Define(st, "/World/Empty")
    with pytest.raises(RuntimeError):
        pm.apply_robot(st, "/World/Empty", ["damping"])


def test_max_velocity_units():
    """학습 값은 1000 deg/s 그대로, _rad 는 1000 rad/s 를 deg/s 로 바꾼 값 (비교용, all 에는 없음)."""
    import math
    assert dict(pm.BODY_ATTRS["max_velocity"])["maxAngularVelocity"] == 1000.0
    assert dict(pm.BODY_ATTRS["max_velocity_rad"])["maxAngularVelocity"] == pytest.approx(math.degrees(1000.0), rel=1e-6)
    assert "max_velocity_rad" not in pm.parse_items("all")
    with pytest.raises(ValueError):
        pm.parse_items("max_velocity,max_velocity_rad")
    st = _stage()
    pm.apply_scene(st, "/physicsScene", ["max_velocity_rad"])
    pm.apply_robot(st, "/World/Go2", ["max_velocity_rad"])
    assert pm.check_applied(pm.usd_report(st, "/World/Go2", "/physicsScene"), ["max_velocity_rad"]) == []
