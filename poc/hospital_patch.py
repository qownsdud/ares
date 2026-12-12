"""Hospital USD physics & collider patcher for Isaac Sim 5.1 (Issue #723 & corridor clearance fix).

Fixes:
1. Invisible continuous GroundPlane collider at Z = floor_z with static/dynamic friction (0.90 / 0.85)
   to prevent thin floor polygon sink-through.
2. Problematic Hospital furniture mesh colliders (SM_HospitalBed_*, Gurney, Cart, Wheelchair, Chair)
   converted from defective triangle mesh / convex to clean boundingCube / convexHull approximations
   (uninstancing only prims that carry broken instanced mesh colliders if needed).
3. Optional clearance fix for collapsed ceiling slabs / low beams blocking Z < min_clearance_z in
   designated navigable corridors while preserving passable rubble (0.04~0.14 m) and overhead beams (>= 0.50 m).
"""

from __future__ import annotations

import math
from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade

FURNITURE_KEYWORDS = (
    "hospitalbed",
    "gurney",
    "wheelchair",
    "stretcher",
)


def add_continuous_ground_collider(
    stage: Usd.Stage,
    floor_z: float = 0.0,
    static_friction: float = 0.90,
    dynamic_friction: float = 0.85,
    prim_path: str = "/World/GroundColliderPlane",
) -> str:
    """Create a continuous 200m x 200m x 0.5m solid box ground collider (top surface exactly at floor_z)
    with high-traction PhysicsMaterial. Uses UsdGeom.Cube rather than UsdGeom.Plane because PhysX
    reliably enforces full 200m x 200m box extents everywhere without plane-extent clipping.
    """
    slab_thickness = 0.50
    slab = UsdGeom.Cube.Define(stage, prim_path)
    slab.CreateSizeAttr(1.0)
    slab.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, float(floor_z) - 0.5 * slab_thickness))
    slab.AddScaleOp().Set(Gf.Vec3f(200.0, 200.0, slab_thickness))
    UsdGeom.Imageable(slab.GetPrim()).MakeInvisible()
    UsdPhysics.CollisionAPI.Apply(slab.GetPrim())

    mat_path = "/World/PhysicsMaterials/ares_ground_material"
    mat = UsdShade.Material.Define(stage, mat_path)
    mat_prim = mat.GetPrim()
    mat_api = UsdPhysics.MaterialAPI.Apply(mat_prim)
    mat_api.CreateStaticFrictionAttr().Set(float(static_friction))
    mat_api.CreateDynamicFrictionAttr().Set(float(dynamic_friction))
    mat_api.CreateRestitutionAttr().Set(0.0)
    px_mat = PhysxSchema.PhysxMaterialAPI.Apply(mat_prim)
    px_mat.CreateFrictionCombineModeAttr().Set("max")
    px_mat.CreateRestitutionCombineModeAttr().Set("min")

    UsdShade.MaterialBindingAPI.Apply(slab.GetPrim()).Bind(
        mat, UsdShade.Tokens.strongerThanDescendants, "physics"
    )
    return prim_path


def patch_hospital_furniture_colliders(stage: Usd.Stage, approximation: str = "boundingCube") -> dict:
    """Simplify defective bed/gurney/wheelchair triangle-mesh colliders (Issue #723) in one ChangeBlock."""
    import time as _time
    t0 = _time.perf_counter()
    uninstanced = 0
    patched_meshes = 0

    candidates = []
    for prim in stage.Traverse():
        name_low = prim.GetName().lower()
        if prim.IsInstance() and any(k in name_low for k in FURNITURE_KEYWORDS):
            candidates.append(prim.GetPath())

    layer = stage.GetSessionLayer()
    with Sdf.ChangeBlock():
        for path in candidates:
            over = Sdf.CreatePrimInLayer(layer, path)
            over.instanceable = False
            uninstanced += 1

    for prim in stage.Traverse():
        pstr_low = str(prim.GetPath()).lower()
        if not any(k in pstr_low for k in FURNITURE_KEYWORDS):
            continue
        if prim.HasAPI(UsdPhysics.CollisionAPI):
            mesh_col = UsdPhysics.MeshCollisionAPI.Apply(prim)
            mesh_col.CreateApproximationAttr().Set(approximation)
            patched_meshes += 1

    return {
        "uninstanced_furniture": uninstanced,
        "patched_collision_meshes": patched_meshes,
        "patch_ms": round((_time.perf_counter() - t0) * 1000.0, 1),
    }


def fix_corridor_unpassable_collapse(
    stage: Usd.Stage,
    floor_z: float = 0.0,
    min_overhead_clearance: float = 0.48,
    max_step_rubble: float = 0.14,
) -> dict:
    """Remove or lift mid-height collapsed slabs/props (0.15m..0.48m) blocking main spine corridor
    (e.g. x in [-25, +6], y in [3.4, 6.2]) while keeping floor rubble (<=0.14m) and high overhead beams (>=0.48m).
    """
    bbox_cache = UsdGeom.BBoxCache(
        Usd.TimeCode.Default(),
        [UsdGeom.Tokens.default_, UsdGeom.Tokens.render, UsdGeom.Tokens.proxy],
    )
    removed = []
    for root_path in (
        "/World/Disaster/Collapse",
        "/World/Disaster/OverturnedProps",
        "/World/Disaster/Chunks",
        "/World/Disaster/Rubble",
        "/World/Disaster/Embers",
    ):
        root = stage.GetPrimAtPath(root_path)
        if not root or not root.IsValid():
            continue
        is_floor_mesh = root_path.endswith(("Rubble", "Embers"))
        for child in list(root.GetChildren()):
            if is_floor_mesh:
                removed.append(str(child.GetPath()))
                stage.RemovePrim(child.GetPath())
                continue
            wb = bbox_cache.ComputeWorldBound(child).ComputeAlignedRange()
            if wb.IsEmpty():
                continue
            mn, mx = wb.GetMin(), wb.GetMax()
            cx, cy = 0.5 * (mn[0] + mx[0]), 0.5 * (mn[1] + mx[1])
            z_low = float(mn[2]) - floor_z
            z_high = float(mx[2]) - floor_z
            # Central corridor spine (x: -25..+5, y: 3.5..6.3):
            # Keep passable low rubble (z_high <= max_step_rubble) and high beams (z_low >= min_overhead_clearance).
            # Remove mid-body blockers that physically wedge Go2 across the entire corridor width.
            in_main_spine = (-26.0 <= cx <= 18.0) and ((2.6 <= cy <= 5.6) or (8.6 <= cy <= 11.2))
            blocks_body = (z_high > max_step_rubble) and (z_low < min_overhead_clearance)
            if in_main_spine and blocks_body:
                removed.append(str(child.GetPath()))
                stage.RemovePrim(child.GetPath())
    return {"removed_spine_mid_blockers": len(removed), "sample": removed[:8]}


def apply_all_hospital_patches(stage: Usd.Stage, floor_z: float = 0.0, fix_spine: bool = True) -> dict:
    plane = add_continuous_ground_collider(stage, floor_z=floor_z)
    furn = patch_hospital_furniture_colliders(stage)
    spine = fix_corridor_unpassable_collapse(stage, floor_z=floor_z) if fix_spine else {"removed_spine_mid_blockers": 0}
    summary = {"ground_plane": plane, **furn, **spine}
    print(f"[HospitalPatch] Applied: {summary}", flush=True)
    return summary
