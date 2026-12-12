"""로봇 마찰 맞추기 · 발 접촉 · 디딤 중 발 미끄러짐 측정 공용 유틸.

학습 (Isaac Lab velocity env.yaml): 로봇 physics material 0.8/0.6 (startup 이벤트), 지형 1.0/1.0, 둘 다 multiply
→ 발-바닥 정지 0.8 / 운동 0.6. 병원 씬 · 데모 지형은 바닥에 physics material 이 없어서 PhysX 기본
(0.5/0.5, average) 이 쓰인다. 바닥 · 씬 USD 는 건드리지 않고 로봇 쪽 material 의 combine 을 max 로 두면
발-바닥 마찰 = max(0.8, 바닥) 으로 학습과 같거나 높아진다.

pxr 만 쓰는 부분 (make_physics_material, apply_train_friction, material_info, SlipMeter) 은 단위 테스트가 있다
(isaacpjt/scripts/tests/test_friction_utils.py). FootContacts 는 Isaac Sim (omni.physx) 안에서만 쓴다.
"""

from __future__ import annotations

import math

from pxr import PhysxSchema, Sdf, Usd, UsdPhysics, UsdShade

PHYSX_DEFAULT = {"static": 0.5, "dynamic": 0.5, "restitution": 0.0, "friction_combine": "average",
                 "path": "(PhysX 기본 material)"}
TRAIN_MATERIAL_PATH = "/World/PhysicsMaterials/go2_train_friction"


def make_physics_material(stage, path, static, dynamic, combine="max", restitution=0.0):
    """UsdShade.Material + UsdPhysics.MaterialAPI + PhysxSchema.PhysxMaterialAPI (friction combine)."""
    mat = UsdShade.Material.Define(stage, path)
    prim = mat.GetPrim()
    api = UsdPhysics.MaterialAPI.Apply(prim)
    api.CreateStaticFrictionAttr().Set(float(static))
    api.CreateDynamicFrictionAttr().Set(float(dynamic))
    api.CreateRestitutionAttr().Set(float(restitution))
    px = PhysxSchema.PhysxMaterialAPI.Apply(prim)
    px.CreateFrictionCombineModeAttr().Set(combine)
    px.CreateRestitutionCombineModeAttr().Set("max" if combine == "max" else combine)
    return mat


def collision_prims(stage, root):
    """root 아래 CollisionAPI 가 있는 모든 prim (instance proxy 포함)."""
    top = stage.GetPrimAtPath(root)
    if not top:
        return []
    return [p for p in Usd.PrimRange(top, Usd.TraverseInstanceProxies()) if p.HasAPI(UsdPhysics.CollisionAPI)]


def _instance_root(prim):
    while prim and prim.IsInstanceProxy():
        prim = prim.GetParent()
    return prim


def material_info(prim):
    """prim 에 purpose physics 로 묶인 material 의 마찰 (없으면 PhysX 기본). 보이는 용도 material 만 있어도 기본."""
    mat, _rel = UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial("physics")
    if not mat or not mat.GetPrim().HasAPI(UsdPhysics.MaterialAPI):
        return dict(PHYSX_DEFAULT)
    mp = mat.GetPrim()
    api = UsdPhysics.MaterialAPI(mp)
    comb = "average"
    if mp.HasAPI(PhysxSchema.PhysxMaterialAPI):
        comb = PhysxSchema.PhysxMaterialAPI(mp).GetFrictionCombineModeAttr().Get() or "average"
    return {"static": api.GetStaticFrictionAttr().Get(), "dynamic": api.GetDynamicFrictionAttr().Get(),
            "restitution": api.GetRestitutionAttr().Get(), "friction_combine": comb, "path": str(mp.GetPath())}


def format_material(info):
    return (f"정지 {info['static']} / 운동 {info['dynamic']} / combine {info['friction_combine']}"
            f" ({info['path']})")


def apply_train_friction(stage, robot_root, static=0.8, dynamic=0.6, combine="max",
                         material_path=TRAIN_MATERIAL_PATH, foot_only=False, log=print):
    """robot_root 아래 충돌체에 physics material 을 purpose physics (strongerThanDescendants) 로 묶는다.

    foot_only=True 이면 발 충돌체(foot_collision_prims)에만 묶어 몸통/다리가 바닥에 걸리지 않게 한다.
    instance 안의 충돌체 (instance proxy) 는 그대로는 고칠 수 없어서 그 instance 를 이 stage 에서만 푼다
    (파일에는 저장하지 않는다). 바닥 · 씬은 건드리지 않는다. 묶은 충돌체 수를 돌려주고, 0 개면 RuntimeError.
    """
    cols = foot_collision_prims(stage, robot_root) if foot_only else collision_prims(stage, robot_root)
    roots = {str(_instance_root(p).GetPath()): _instance_root(p) for p in cols if p.IsInstanceProxy()}
    for p in roots.values():
        p.SetInstanceable(False)
    if roots:
        cols = foot_collision_prims(stage, robot_root) if foot_only else collision_prims(stage, robot_root)
    mat = make_physics_material(stage, material_path, static, dynamic, combine)
    n = 0
    for p in cols:
        if p.IsInstanceProxy():
            continue
        UsdShade.MaterialBindingAPI.Apply(p).Bind(mat, UsdShade.Tokens.strongerThanDescendants, "physics")
        n += 1
    ok = sum(1 for p in cols if material_info(p)["path"] == material_path)
    log(f"[Friction] {robot_root}: 충돌체 {n}/{len(cols)} 개에 정지 {static} / 운동 {dynamic} / combine {combine}"
        f" physics material 바인딩 (instance 해제 {len(roots)} 개, 확인 {ok} 개)")
    if n == 0 or ok == 0:
        raise RuntimeError(f"[Friction] {robot_root} 아래 마찰을 적용한 충돌체가 0 개")
    return n


def foot_collision_prims(stage, robot_root):
    """이름에 foot 이 들어간 충돌체 (없으면 calf)."""
    cols = collision_prims(stage, robot_root)
    for key in ("foot", "calf"):
        got = [p for p in cols if key in str(p.GetPath()).lower()]
        if got:
            return got
    return []


def describe_friction(stage, robot_root, floor_paths=(), log=print):
    """발 충돌체와 바닥 prim 의 physics material 을 출력하고 dict 로 돌려준다 (원래 값 기록용)."""
    out = {"feet": {}, "floor": {}}
    for p in foot_collision_prims(stage, robot_root):
        out["feet"][str(p.GetPath())] = material_info(p)
    for path in floor_paths:
        prim = stage.GetPrimAtPath(path)
        if prim:
            out["floor"][path] = material_info(prim)
    seen = set()
    for kind, d in (("발", out["feet"]), ("바닥", out["floor"])):
        for path, info in d.items():
            key = (kind, info["path"], info["static"], info["dynamic"], info["friction_combine"])
            if key in seen:
                continue
            seen.add(key)
            n = sum(1 for i in d.values() if i["path"] == info["path"])
            log(f"[Friction] {kind} {path}{f' 외 {n - 1} 개' if n > 1 else ''}: {format_material(info)}")
    return out


def floor_prims_below(scene_query, points, skip_prefixes=("/World/Go2",), z_from=None, length=3.0):
    """points [(x, y, z)] 에서 아래로 레이를 쏴서 처음 맞은 (skip 이 아닌) 충돌체 경로 목록."""
    found = []
    for x, y, z in points:
        z0 = float(z) if z_from is None else float(z_from)
        for _ in range(12):
            hit = scene_query.raycast_closest((float(x), float(y), z0), (0.0, 0.0, -1.0), length)
            if not hit["hit"]:
                break
            path = hit.get("collision", "")
            if any(path.startswith(s) for s in skip_prefixes):
                z0 = float(hit["position"][2]) - 0.01
                continue
            if path not in found:
                found.append(path)
            break
    return found


def effective_friction(a, b):
    """PhysX combine 규칙 (두 material 중 우선순위 높은 mode: average < min < multiply < max)."""
    order = {"average": 0, "min": 1, "multiply": 2, "max": 3}
    mode = max(a["friction_combine"], b["friction_combine"], key=lambda m: order.get(m, 0))
    f = {"average": lambda x, y: 0.5 * (x + y), "min": min, "multiply": lambda x, y: x * y, "max": max}[mode]
    return {"static": f(a["static"], b["static"]), "dynamic": f(a["dynamic"], b["dynamic"]), "mode": mode}


def contact_tag(path, groups):
    """상대 충돌체 경로 → 이름. groups: [(접두사, 이름)] 순서대로, 없으면 'other'."""
    if not path:
        return ""
    for prefix, name in groups:
        if path.startswith(prefix):
            return name
    return "other"


class SlipMeter:
    """디딤 중 발 수평 이동 거리. 연속한 두 표본에서 둘 다 접촉이면 그 사이 수평 이동을 더한다.

    regions: {"이름": (xmin, xmax, ymin, ymax)} 이면 그 안에서의 미끄러짐을 따로 더한다 (발 위치 기준).
    """

    def __init__(self, n_feet, regions=None):
        self.n = n_feet
        self.prev = [None] * n_feet
        self.total = 0.0
        self.stance_time = 0.0
        self.region = {k: 0.0 for k in (regions or {})}
        self.region_time = {k: 0.0 for k in (regions or {})}
        self.regions = regions or {}
        self.tag = {}           # 발이 닿은 상대 (예: debris, terrain) 별 미끄러짐
        self.tag_time = {}

    def add(self, positions, contacts, dt, tags=None):
        """tags: 발마다 지금 닿은 상대 이름 (None 이면 따로 세지 않는다)."""
        for i, (p, c) in enumerate(zip(positions, contacts)):
            q = self.prev[i]
            if c and q is not None:
                d = math.hypot(p[0] - q[0], p[1] - q[1])
                self.total += d
                self.stance_time += dt
                if tags is not None and tags[i]:
                    self.tag[tags[i]] = self.tag.get(tags[i], 0.0) + d
                    self.tag_time[tags[i]] = self.tag_time.get(tags[i], 0.0) + dt
                for k, (x0, x1, y0, y1) in self.regions.items():
                    if x0 <= p[0] <= x1 and y0 <= p[1] <= y1:
                        self.region[k] += d
                        self.region_time[k] += dt
            self.prev[i] = (float(p[0]), float(p[1])) if c else None

    def per_foot(self):
        return self.total / self.n if self.n else 0.0

    def summary(self, moved_m=None):
        out = {"slip_per_foot_m": self.per_foot(), "slip_total_m": self.total,
               "stance_s_per_foot": self.stance_time / self.n if self.n else 0.0}
        if moved_m:
            out["slip_per_m"] = self.per_foot() / moved_m if moved_m > 1e-6 else float("nan")
        for k in self.regions:
            out[f"slip_{k}_per_foot_m"] = self.region[k] / self.n
            out[f"slip_{k}_speed_mps"] = self.region[k] / self.region_time[k] if self.region_time[k] > 0 else 0.0
        for k in sorted(self.tag):
            out[f"on_{k}_slip_per_foot_m"] = self.tag[k] / self.n
            out[f"on_{k}_stance_s_per_foot"] = self.tag_time[k] / self.n
            out[f"on_{k}_slip_speed_mps"] = self.tag[k] / self.tag_time[k] if self.tag_time[k] > 0 else 0.0
        return out


class FootContacts:
    """PhysX contact report 로 발마다 바닥 (로봇 자신 제외) 과 닿아 있는지 본다. Isaac Sim 안에서만.

    foot_body_paths: 발 강체 (또는 발 충돌체가 있는 강체) 경로. 그 아래 충돌체도 발로 본다.
    물리 스텝마다 update() 를 부른다 (contact report 는 한 스텝 동안만 남는다).
    """

    def __init__(self, stage, foot_body_paths, robot_root):
        from omni.physx import get_physx_simulation_interface
        self._sim = get_physx_simulation_interface()
        self.feet = [str(p) for p in foot_body_paths]
        self.robot_root = str(robot_root)
        for p in self.feet:
            prim = stage.GetPrimAtPath(p)
            api = PhysxSchema.PhysxContactReportAPI.Apply(prim)
            api.CreateThresholdAttr().Set(0.0)
        self.state = [False] * len(self.feet)
        self.touching = [""] * len(self.feet)
        self.materials = {}            # (발 material, 상대 material) → 접촉 수 (실제로 쓰인 material 확인용)

    def _foot_index(self, path):
        for i, f in enumerate(self.feet):
            if path == f or path.startswith(f + "/"):
                return i
        return -1

    FORCE_N = 1.0       # Isaac Lab ContactSensor 디딤 기준과 같다

    def update(self, dt):
        """dt: 물리 스텝. 발마다 이번 스텝 접촉 충격량 합 / dt > 1 N 이면 디딤 (contact offset 안의 '가까움' 은 제외)."""
        from pxr import PhysicsSchemaTools
        from omni.physx.bindings._physx import ContactEventType
        headers, data = self._sim.get_contact_report()
        imp = [0.0] * len(self.feet)
        best = [(0.0, "")] * len(self.feet)     # 발마다 가장 세게 닿은 상대 충돌체
        for h in headers:
            a0 = str(PhysicsSchemaTools.intToSdfPath(h.actor0))
            a1 = str(PhysicsSchemaTools.intToSdfPath(h.actor1))
            c0 = str(PhysicsSchemaTools.intToSdfPath(h.collider0))
            c1 = str(PhysicsSchemaTools.intToSdfPath(h.collider1))
            for me_a, me_c, other_a, other_c, side in ((a0, c0, a1, c1, 0), (a1, c1, a0, c0, 1)):
                i = self._foot_index(me_a)
                if i < 0:
                    i = self._foot_index(me_c)
                if i < 0 or other_a.startswith(self.robot_root) or other_c.startswith(self.robot_root):
                    continue
                if h.type != ContactEventType.CONTACT_LOST:
                    pair = 0.0
                    for k in range(h.contact_data_offset, h.contact_data_offset + h.num_contact_data):
                        v = data[k].impulse
                        pair += math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
                    imp[i] += pair
                    if pair > best[i][0]:
                        best[i] = (pair, other_c or other_a)
                    if len(self.materials) < 64:
                        for k in range(h.contact_data_offset, h.contact_data_offset + min(h.num_contact_data, 1)):
                            m0 = str(PhysicsSchemaTools.intToSdfPath(data[k].material0))
                            m1 = str(PhysicsSchemaTools.intToSdfPath(data[k].material1))
                            mine, theirs = (m0, m1) if side == 0 else (m1, m0)
                            key = (mine or "(기본)", theirs or "(기본)")
                            self.materials[key] = self.materials.get(key, 0) + 1
        self.force = [x / dt for x in imp]
        self.state = [f > self.FORCE_N for f in self.force]
        self.touching = [b[1] if st else "" for b, st in zip(best, self.state)]
        return list(self.state)


def self_collision_report(stage, root):
    """자기 충돌 관련 상태: articulation 의 enabledSelfCollisions, 충돌체 수, instance 수, 충돌 필터 쌍 수."""
    top = stage.GetPrimAtPath(root)
    prims = list(Usd.PrimRange(top, Usd.TraverseInstanceProxies())) if top else []
    arts = []
    for p in prims:
        if p.HasAPI(UsdPhysics.ArticulationRootAPI):
            v = None
            if p.HasAPI(PhysxSchema.PhysxArticulationAPI):
                v = PhysxSchema.PhysxArticulationAPI(p).GetEnabledSelfCollisionsAttr().Get()
            arts.append((str(p.GetPath()), v))
    filt = 0
    for p in prims:
        if p.HasAPI(UsdPhysics.FilteredPairsAPI):
            filt += len(UsdPhysics.FilteredPairsAPI(p).GetFilteredPairsRel().GetTargets())
    return {"articulation_self_collision": arts,
            "colliders": sum(1 for p in prims if p.HasAPI(UsdPhysics.CollisionAPI)),
            "collider_instance_proxies": sum(1 for p in prims if p.HasAPI(UsdPhysics.CollisionAPI) and p.IsInstanceProxy()),
            "instanceable_prims": sum(1 for p in prims if not p.IsInstanceProxy() and p.IsInstanceable()),
            "filtered_pairs": filt,
            "collision_enabled_false": sum(1 for p in prims if p.HasAPI(UsdPhysics.CollisionAPI)
                                           and UsdPhysics.CollisionAPI(p).GetCollisionEnabledAttr().Get() is False)}
