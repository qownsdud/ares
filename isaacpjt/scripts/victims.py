"""생존자 (사람 모델) 를 설정 파일대로 놓고 정답 위치를 저장한다. 씬 파일은 바꾸지 않는다 (실행 중인 stage 에만 추가).

라이다 (PhysX 레이캐스트) 에도 잡히도록 보이지 않는 충돌체를 같이 둔다: 서 있으면 세로 캡슐, 누우면 상자.
"""
import os

import yaml

HEIGHT = 1.70          # F_Business_02 키 [m]
LIE_Z = 0.13           # 누웠을 때 몸 가운데 높이 [m]


def load(path):
    with open(os.path.expanduser(path), encoding="utf-8") as f:
        cfg = yaml.safe_load(f)
    seen = set()
    for v in cfg["victims"]:
        if v["pose"] not in ("standing", "lying"):
            raise ValueError(f"victims: pose 는 standing 또는 lying: {v}")
        if v["id"] in seen:
            raise ValueError(f"victims: id {v['id']} 가 두 번 나옴")
        seen.add(v["id"])
        for k in ("x", "y", "yaw"):
            v[k] = float(v[k])
    return cfg


def truth(cfg):
    """정답: 몸 가운데의 map 좌표. x, y 는 설정 값 그대로 (누운 사람도 몸 가운데 기준으로 놓는다)"""
    return {"frame_id": "map", "victims": [
        {"id": v["id"], "x": v["x"], "y": v["y"], "z": HEIGHT / 2 if v["pose"] == "standing" else LIE_Z,
         "pose": v["pose"], "yaw_deg": v["yaw"], "place": v.get("place", "")} for v in cfg["victims"]]}


def arms_down(stage, model, deg=72.0):
    """기본 자세가 양팔을 벌린 T 자라서 팔을 내린다 (벽을 뚫지 않게). 위팔 관절만 돌린 정지 자세를 골격에 건다"""
    from pxr import Gf, Usd, UsdSkel
    for prim in Usd.PrimRange(model):
        if not prim.IsA(UsdSkel.Skeleton):
            continue
        skel = UsdSkel.Skeleton(prim)
        joints = list(skel.GetJointsAttr().Get())
        local, bind = list(skel.GetRestTransformsAttr().Get()), skel.GetBindTransformsAttr().Get()
        for i, j in enumerate(joints):
            side = {"L_Upperarm": 1, "R_Upperarm": -1}.get(j.split("/")[-1])
            if side:
                m = bind[i] * Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0, 1, 0), side * deg))
                m.SetTranslateOnly(bind[i].ExtractTranslation())
                local[i] = m * bind[joints.index(j.rsplit("/", 1)[0])].GetInverse()
        anim = UsdSkel.Animation.Define(stage, f"{model.GetParent().GetPath()}/Pose")
        anim.CreateJointsAttr(joints)
        anim.SetTransforms(local)
        UsdSkel.BindingAPI.Apply(prim).CreateAnimationSourceRel().SetTargets([anim.GetPath()])


def spawn(stage, cfg, asset_root, floor_z=0.0, root="/World/Victims"):
    from pxr import Gf, Usd, UsdGeom, UsdPhysics
    url = cfg["asset"] if cfg["asset"].startswith(("/", "http")) else f"{asset_root.rstrip('/')}/{cfg['asset']}"
    UsdGeom.Xform.Define(stage, root)
    for v in cfg["victims"]:
        top = UsdGeom.Xform.Define(stage, f"{root}/Victim_{v['id']}")
        top.AddTranslateOp().Set(Gf.Vec3d(v["x"], v["y"], floor_z))
        top.AddRotateZOp().Set(v["yaw"])                              # 이 아래: +X = 얼굴 (서 있음) 또는 머리 (누움)
        body = UsdGeom.Xform.Define(stage, f"{top.GetPath()}/Body")
        if v["pose"] == "standing":
            body.AddRotateZOp().Set(90)                               # 모델은 -Y 를 본다
        else:
            body.AddTranslateOp().Set(Gf.Vec3d(-HEIGHT / 2, 0, LIE_Z))
            body.AddRotateZOp().Set(-90)
            body.AddRotateXOp().Set(-90)                              # 얼굴 (-Y) 이 위, 머리 (+Z) 는 +Y → 위 줄에서 +X
        model = stage.DefinePrim(f"{body.GetPath()}/Model")
        if not model.GetReferences().AddReference(url) or not any(
                p.IsA(UsdGeom.Mesh) for p in Usd.PrimRange(model, Usd.TraverseInstanceProxies())):
            raise RuntimeError(f"사람 모델을 읽지 못함: {url}")
        arms_down(stage, model)
        if v["pose"] == "standing":
            col = UsdGeom.Capsule.Define(stage, f"{top.GetPath()}/Collider")
            col.CreateRadiusAttr(0.17)
            col.CreateHeightAttr(HEIGHT - 0.34)
            col.AddTranslateOp().Set(Gf.Vec3d(0, 0, HEIGHT / 2))
        else:
            col = UsdGeom.Cube.Define(stage, f"{top.GetPath()}/Collider")
            col.CreateSizeAttr(1.0)
            col.AddTranslateOp().Set(Gf.Vec3d(0, 0, LIE_Z))
            col.AddScaleOp().Set(Gf.Vec3f(HEIGHT, 0.42, 2 * LIE_Z))
        col.CreateVisibilityAttr("invisible")
        UsdPhysics.CollisionAPI.Apply(col.GetPrim())
    return url


def save_truth(cfg, path):
    path = os.path.expanduser(path)
    os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        f.write("# 생존자 정답 위치 (브리지가 --victims 로 놓은 값). 탐지 노드에는 주지 않는다: 평가용\n")
        yaml.safe_dump(truth(cfg), f, allow_unicode=True, sort_keys=False)
    return path


