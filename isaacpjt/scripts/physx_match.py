"""브리지의 PhysX 장면 · 로봇 물리 속성을 학습 (Isaac Lab env.yaml) 값으로 맞추기 (--match-train) 와 실제 값 읽기.

값의 출처: 학습 params/env.yaml 의 sim.physics 와 scene.robot.spawn.rigid_props / articulation_props
(rough · rough_2026 · ares_v1 모두 같은 값). 실행 중인 stage 에만 쓰고 파일에는 저장하지 않는다.
대조표: isaacpjt/scripts/check/physx_compare.py. 단위 테스트: tests/test_physx_match.py (run_usd_tests.sh).
"""
from __future__ import annotations

from pxr import PhysxSchema, Usd, UsdPhysics

# 항목 순서 = 측정 때 하나씩 켜는 순서 ((e1) ~ )
ITEMS = {
    "ccd": "장면 CCD 끔",
    "ext_forces": "외력 (관절 토크) 을 TGS 반복마다 적용",
    "bounce": "bounce threshold 0.5 m/s",
    "cylinder": "원기둥 · 원뿔 충돌체를 볼록 메시로",
    "damping": "링크 선 · 각 감쇠 0",
    "depenetration": "최대 침투 해소 속도 1.0 m/s",
    "max_velocity": "링크 최대 선 · 각 속도 1000",
    "solver": "articulation 솔버 반복 4/0",
    "asset": "학습 로봇 USD (링크 19 개, 로터 · 질량 0 링크 없음)",
}
# 'all' 에 들지 않는 비교용 항목
EXTRA_ITEMS = {"max_velocity_rad": "링크 최대 각속도를 1000 rad/s 로 해석 (57295.8 deg/s)"}
SCENE_ATTRS = {                    # 항목 → (physxScene 속성, 값)
    "ccd": (("enableCCD", False),),
    "ext_forces": (("enableExternalForcesEveryIteration", True),),
    "bounce": (("bounceThreshold", 0.5),),
}
BODY_ATTRS = {                     # 항목 → (physxRigidBody 속성, 값)
    "damping": (("linearDamping", 0.0), ("angularDamping", 0.0)),
    "depenetration": (("maxDepenetrationVelocity", 1.0),),
    # 단위 확인 (2026-12-12): physxRigidBody:maxAngularVelocity 는 deg/s (PhysxSchema generatedSchema.usda 107.3 · 110.3,
    # 기본 5729.58 = 100 rad/s). Isaac Lab RigidBodyPropertiesCfg.max_angular_velocity 도 "(in deg/s)" 이고
    # apply_namespaced_schemas 가 변환 없이 그대로 쓴다 (변환하는 것은 관절 max_joint_velocity 뿐).
    # → 학습의 실제 값 = 1000 deg/s = 17.45 rad/s. 아래 값이 학습과 같다 (단위 오류 아님).
    "max_velocity": (("maxLinearVelocity", 1000.0), ("maxAngularVelocity", 1000.0)),
    # 1000 을 rad/s 로 보았을 때의 값. 학습과는 다르다 (단위 가설 비교용).
    "max_velocity_rad": (("maxLinearVelocity", 1000.0), ("maxAngularVelocity", 57295.78125)),
}
CARB = {"cylinder": (("/physics/collisionCylinderCustomGeometry", False), ("/physics/collisionConeCustomGeometry", False))}
CARB_REPORT = ("/physics/collisionCylinderCustomGeometry", "/physics/collisionConeCustomGeometry",
               "/physics/suppressReadback")


def parse_items(text):
    """'all' 또는 'ccd,damping' → 항목 목록 (ITEMS 순서). 모르는 이름은 ValueError."""
    want = [t.strip() for t in (text or "").split(",") if t.strip()]
    if want == ["all"]:
        return list(ITEMS)
    bad = [t for t in want if t not in ITEMS and t not in EXTRA_ITEMS]
    if bad:
        raise ValueError(f"--match-train 에 없는 항목 {bad} (가능: all, {', '.join(ITEMS)})")
    if "max_velocity" in want and "max_velocity_rad" in want:
        raise ValueError("max_velocity 와 max_velocity_rad 는 함께 쓸 수 없습니다")
    return [k for k in (*ITEMS, *EXTRA_ITEMS) if k in want]


def robot_bodies(stage, root):
    return [p for p in Usd.PrimRange(stage.GetPrimAtPath(root), Usd.TraverseInstanceProxies())
            if p.HasAPI(UsdPhysics.RigidBodyAPI)]


def _set(api, name, value):
    getattr(api, f"Create{name[0].upper()}{name[1:]}Attr")().Set(value)


def apply_scene(stage, scene_path, items):
    api = PhysxSchema.PhysxSceneAPI.Apply(stage.GetPrimAtPath(scene_path))
    for it in items:
        for name, value in SCENE_ATTRS.get(it, ()):
            _set(api, name, value)


def apply_robot(stage, root, items):
    """링크 속성 · 솔버 반복. → 바꾼 링크 수 (맞출 링크가 0 개면 RuntimeError)."""
    attrs = [a for it in items for a in BODY_ATTRS.get(it, ())]
    n = 0
    if attrs:
        for p in robot_bodies(stage, root):
            if p.IsInstanceProxy():
                raise RuntimeError(f"링크가 instance 안에 있어 속성을 쓸 수 없음: {p.GetPath()}")
            api = PhysxSchema.PhysxRigidBodyAPI.Apply(p)
            for name, value in attrs:
                _set(api, name, value)
            n += 1
        if n == 0:
            raise RuntimeError(f"{root} 아래 링크가 없음")
    if "solver" in items:
        roots = [p for p in Usd.PrimRange(stage.GetPrimAtPath(root)) if p.HasAPI(UsdPhysics.ArticulationRootAPI)]
        if not roots:
            raise RuntimeError(f"{root} 아래 articulation root 가 없음")
        for p in roots:
            api = PhysxSchema.PhysxArticulationAPI.Apply(p)
            api.CreateSolverPositionIterationCountAttr().Set(4)
            api.CreateSolverVelocityIterationCountAttr().Set(0)
    return n


def _values(prim, api_name, prefix):
    """API 가 적용됐으면 그 값, 아니면 스키마 기본값 (= PhysX 가 쓰는 값). → {이름: (값, 작성 여부)}"""
    d = Usd.SchemaRegistry().FindAppliedAPIPrimDefinition(api_name)
    out = {}
    for full in d.GetPropertyNames():
        a = prim.GetAttribute(full)
        authored = bool(a and a.HasAuthoredValue())
        out[full.replace(prefix, "")] = (a.Get() if authored else d.GetAttributeFallbackValue(full), authored)
    return out


def usd_report(stage, root, scene_path=None):
    """stage 의 물리 값 (스키마 기본값으로 남은 것 포함). 링크 속성은 서로 다른 값들의 목록."""
    bodies = robot_bodies(stage, root)
    body = {}
    for p in bodies:
        for k, (v, auth) in _values(p, "PhysxRigidBodyAPI", "physxRigidBody:").items():
            e = body.setdefault(k, {"values": [], "authored": 0})
            v = str(v)
            if v not in e["values"]:
                e["values"].append(v)
            e["authored"] += int(auth)
    rep = {"links": len(bodies), "body": body,
           "usd_mass": {p.GetName(): UsdPhysics.MassAPI(p).GetMassAttr().Get() for p in bodies}}
    arts = [p for p in Usd.PrimRange(stage.GetPrimAtPath(root), Usd.TraverseInstanceProxies())
            if p.HasAPI(UsdPhysics.ArticulationRootAPI)]
    if arts:
        rep["articulation"] = {k: [str(v), a] for k, (v, a) in
                               _values(arts[0], "PhysxArticulationAPI", "physxArticulation:").items()}
    rep["joints"] = {}
    for p in Usd.PrimRange(stage.GetPrimAtPath(root), Usd.TraverseInstanceProxies()):
        if p.IsA(UsdPhysics.RevoluteJoint):
            j = {k: [str(v), a] for k, (v, a) in _values(p, "PhysxJointAPI", "physxJoint:").items()}
            drv = UsdPhysics.DriveAPI.Get(p, "angular")
            if drv:
                j["drive"] = {"type": drv.GetTypeAttr().Get(), "stiffness": drv.GetStiffnessAttr().Get(),
                              "damping": drv.GetDampingAttr().Get(), "maxForce": drv.GetMaxForceAttr().Get()}
            rep["joints"][p.GetName()] = j
    if scene_path:
        sp = stage.GetPrimAtPath(scene_path)
        rep["scene"] = {k: [str(v), a] for k, (v, a) in _values(sp, "PhysxSceneAPI", "physxScene:").items()
                        if not k.startswith("gpu")}
        sc = UsdPhysics.Scene(sp)
        rep["gravity"] = [str(sc.GetGravityDirectionAttr().Get()), sc.GetGravityMagnitudeAttr().Get()]
    return rep


def runtime_report(articulation_view, names):
    """PhysX 안에 실제로 들어간 값 (tensor API). 읽지 못한 항목은 'error: ...' 로 남긴다."""
    import numpy as np
    pv = articulation_view._physics_view
    out = {}

    def get(key, fn):
        try:
            v = fn()
            v = v.numpy() if hasattr(v, "numpy") else np.asarray(v)
            out[key] = np.round(np.asarray(v, dtype=float)[0], 6).tolist()
        except Exception as exc:  # noqa: BLE001
            out[key] = f"error: {exc}"
    links = list(getattr(articulation_view, "body_names", None) or [])
    get("masses", pv.get_masses)
    if isinstance(out["masses"], list) and links:
        out["masses"] = dict(zip(links, out["masses"]))
        out["total_mass"] = round(sum(out["masses"].values()), 4)
    for key, fn in (("armature", "get_dof_armatures"), ("friction", "get_dof_friction_coefficients"),
                    ("max_velocity", "get_dof_max_velocities"), ("max_force", "get_dof_max_forces"),
                    ("stiffness", "get_dof_stiffnesses"), ("damping", "get_dof_dampings"),
                    ("contact_offset", "get_contact_offsets"), ("rest_offset", "get_rest_offsets")):
        get(key, lambda fn=fn: getattr(pv, fn)())
    out["dof_names"] = list(names)
    return out


def check_applied(rep, items, carb_get=None):
    """맞추기로 한 값이 usd_report 에 실제로 남아 있는지. → 어긋난 것 목록."""
    bad = []
    for it in items:
        for name, value in SCENE_ATTRS.get(it, ()):
            got = rep["scene"][name][0]
            if got != str(value):
                bad.append(f"scene {name}: {got} (원함 {value})")
        for name, value in BODY_ATTRS.get(it, ()):
            if rep["body"][name]["values"] != [str(value)]:
                bad.append(f"body {name}: {rep['body'][name]['values']} (원함 {value})")
        for path, value in CARB.get(it, ()):
            if carb_get is not None and carb_get(path) != value:
                bad.append(f"{path}: {carb_get(path)} (원함 {value})")
    if "solver" in items:
        a = rep["articulation"]
        got = (a["solverPositionIterationCount"][0], a["solverVelocityIterationCount"][0])
        if got != ("4", "0"):
            bad.append(f"solver {got}")
    if "asset" in items and rep["links"] != 19:
        bad.append(f"링크 {rep['links']} 개 (학습 19)")
    return bad
