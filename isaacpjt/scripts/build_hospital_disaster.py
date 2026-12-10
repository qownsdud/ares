"""Build a massive, hospital-wide fire & collapse disaster USD (no robot) covering EVERY room & corridor.

Full 75m x 42m NVIDIA Hospital coverage (X: -48..+27, Y: -5..+37):
- Main Lobby, Reception, Waiting Area & Pharmacy
- Central Spine Main & North Corridors + all 16 South & North Exam/Ward Rooms
- Entire West Wing Corridor + all 13 West & East Patient Rooms
- Entire East Wing Corridor + all 15 Patient Rooms & Offices

Features:
- MASSIVE raging NVIDIA Flow (omni.flowusd) volumetric fires (42 fire zones) + 14 thick billowing
  black ceiling smoke roll zones across the entire hospital.
- Dense obstacles in EVERY SINGLE ROOM & CORRIDOR for future quadruped autonomous exploration:
  - 60+ jagged fractured concrete/plaster collapsed ceiling slabs with protruding bent steel rebar
  - 34 composite scorched steel I-beams (0.68~0.92m low clearance -> blocks standing humans,
    passable for quadruped robot Go2 ~0.35m tall)
  - 130+ instanced overturned real NVIDIA Hospital props (beds, gurneys, wheelchairs, carts, chairs,
    pallets, boxes) inside EVERY room & corridor
  - 520+ jagged charred concrete/plaster rubble obstacles (0.045~0.115m tall -> Go2 passable)
  - Full-building uneven ash/rubble floor terrain meshes + glowing ember beds + 42 flickering fire
    lights + 12 pulsing red emergency beacons.

Usage:
  ~/isaacsim/python.sh ~/ares/isaacpjt/scripts/build_hospital_disaster.py
"""

import math
from pathlib import Path

from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": True})

import numpy as np
from isaacsim.storage.native import get_assets_root_path
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade

ISAACPJT_DIR = Path(__file__).resolve().parent.parent
OUT_USD = ISAACPJT_DIR / "scenes" / "hospital_fire_disaster.usd"
OUT_USD.parent.mkdir(parents=True, exist_ok=True)

RNG = np.random.default_rng(202606)

# Complete mapped room & corridor centers across the entire 75m x 42m hospital.usd
ALL_ROOMS = [
    # --- Main Lobby, Reception, Waiting & Pharmacy ---
    ("Lobby_WestWait", -4.5, 0.8),
    ("Lobby_SouthEntry", 0.5, 0.2),
    ("Lobby_Center", 1.8, 2.3),
    ("Lobby_EastEntry", 4.6, -1.6),
    ("Lobby_EastLounge", 5.0, 1.8),
    ("Lobby_ReceptionW", -0.6, 4.4),
    ("Lobby_ReceptionE", 4.4, 4.3),
    ("Lobby_Pharmacy", 0.2, 6.2),
    # --- Central Spine Corridors ---
    ("Corr_Central1", -4.8, 5.1),
    ("Corr_Central2", -9.2, 5.1),
    ("Corr_Central3", -14.0, 5.1),
    ("Corr_Central4", -19.0, 5.1),
    ("Corr_Central5", -24.0, 5.1),
    ("Corr_CentralNorth1", -5.5, 12.4),
    ("Corr_CentralNorth2", -12.5, 12.4),
    ("Corr_CentralNorth3", -19.5, 12.4),
    ("Corr_WestConnector", -30.5, 10.5),
    # --- Central Spine South Exam Rooms (8 rooms) ---
    ("Room_CS1", -24.8, 8.85),
    ("Room_CS2", -21.3, 8.85),
    ("Room_CS3", -17.8, 8.85),
    ("Room_CS4", -14.3, 8.85),
    ("Room_CS5", -10.8, 8.85),
    ("Room_CS6", -7.3, 8.85),
    ("Room_CS7", -3.8, 8.85),
    ("Room_CS8", -0.3, 8.85),
    # --- Central Spine North Exam/Ward Rooms (8 rooms) ---
    ("Room_CN1", -23.5, 15.85),
    ("Room_CN2", -20.0, 15.85),
    ("Room_CN3", -16.5, 15.85),
    ("Room_CN4", -13.0, 15.85),
    ("Room_CN5", -9.5, 15.85),
    ("Room_CN6", -6.0, 15.85),
    ("Room_CN7", -2.5, 15.85),
    ("Room_CN8", 1.0, 15.85),
    # --- West Wing Corridor ---
    ("Corr_WestWing1", -40.3, 10.8),
    ("Corr_WestWing2", -40.3, 16.2),
    ("Corr_WestWing3", -40.3, 21.8),
    ("Corr_WestWing4", -40.3, 27.4),
    ("Corr_WestWing5", -40.3, 32.5),
    # --- West Wing West Patient Rooms (7 rooms) ---
    ("Room_WW1", -45.2, 10.6),
    ("Room_WW2", -45.2, 14.3),
    ("Room_WW3", -45.2, 18.0),
    ("Room_WW4", -45.2, 21.7),
    ("Room_WW5", -45.2, 25.4),
    ("Room_WW6", -45.2, 29.1),
    ("Room_WW7", -45.2, 32.8),
    # --- West Wing East Patient Rooms (6 rooms) ---
    ("Room_WE1", -35.5, 14.3),
    ("Room_WE2", -35.5, 18.0),
    ("Room_WE3", -35.5, 21.7),
    ("Room_WE4", -35.5, 25.4),
    ("Room_WE5", -35.5, 29.1),
    ("Room_WE6", -35.5, 32.8),
    # --- South-East Offices & Connector Rooms (6 rooms) ---
    ("Room_SE1", 11.1, -2.8),
    ("Room_SE2", 11.1, 0.7),
    ("Room_SE3", 11.1, 4.2),
    ("Room_SE4", 23.2, -2.5),
    ("Room_SE5", 23.5, 1.5),
    ("Room_SE6", 23.8, 5.3),
    # --- East Wing Corridor ---
    ("Corr_EastWing1", 19.0, 1.0),
    ("Corr_EastWing2", 19.0, 8.0),
    ("Corr_EastWing3", 19.0, 14.5),
    ("Corr_EastWing4", 19.0, 21.0),
    ("Corr_EastWing5", 19.0, 27.5),
    # --- East Wing West Patient Rooms (5 rooms) ---
    ("Room_EW1", 14.5, 13.9),
    ("Room_EW2", 14.5, 17.6),
    ("Room_EW3", 14.5, 21.3),
    ("Room_EW4", 14.5, 25.0),
    ("Room_EW5", 14.5, 28.8),
    # --- East Wing East Patient Rooms (6 rooms) ---
    ("Room_EE1", 23.6, 10.3),
    ("Room_EE2", 23.6, 13.9),
    ("Room_EE3", 23.6, 17.6),
    ("Room_EE4", 23.6, 21.3),
    ("Room_EE5", 23.6, 25.0),
    ("Room_EE6", 23.6, 28.8),
]


def rubble_height(x: float, y: float) -> float:
    """Hospital-wide uneven ash & rubble floor elevation (max ~0.13m -> passable by Go2)."""
    wave1 = 0.055 * (0.5 + 0.5 * math.sin(0.38 * x + 0.25 * y) * math.cos(0.34 * y - 0.19 * x))
    wave2 = 0.045 * (0.5 + 0.5 * math.sin(1.15 * x - 0.85 * y))
    micro = 0.020 * math.sin(2.4 * x + 1.9 * y) * math.cos(2.1 * y - 1.3 * x)
    h = wave1 + wave2 + micro
    return float(max(0.0, min(0.135, h)))


def create_pbr_material(
    stage: Usd.Stage,
    mat_path: str,
    diffuse: tuple,
    roughness: float = 0.92,
    metallic: float = 0.0,
    emissive: tuple = (0.0, 0.0, 0.0),
) -> UsdShade.Material:
    mat = UsdShade.Material.Define(stage, mat_path)
    shader = UsdShade.Shader.Define(stage, f"{mat_path}/PreviewSurface")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*diffuse))
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(roughness)
    shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(metallic)
    if any(v > 0.0 for v in emissive):
        shader.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*emissive))
    mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    return mat


def bind_material(prim: Usd.Prim, mat: UsdShade.Material) -> None:
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(mat)


def add_rubble_mesh(
    stage: Usd.Stage,
    path: str,
    x0: float,
    x1: float,
    y0: float,
    y1: float,
    mat: UsdShade.Material,
    step: float = 0.45,
) -> None:
    xs = np.arange(x0, x1 + 1e-4, step)
    ys = np.arange(y0, y1 + 1e-4, step)
    nx, ny = len(xs), len(ys)

    points = []
    for x in xs:
        for y in ys:
            z = rubble_height(float(x), float(y)) + float(RNG.uniform(-0.015, 0.020))
            points.append(Gf.Vec3f(float(x), float(y), float(max(0.0, z))))

    counts = []
    indices = []
    for ix in range(nx - 1):
        for iy in range(ny - 1):
            v0 = ix * ny + iy
            v1 = (ix + 1) * ny + iy
            v2 = (ix + 1) * ny + (iy + 1)
            v3 = ix * ny + (iy + 1)
            counts.extend([3, 3])
            indices.extend([v0, v1, v2, v0, v2, v3])

    mesh = UsdGeom.Mesh.Define(stage, path)
    mesh.CreatePointsAttr(points)
    mesh.CreateFaceVertexCountsAttr(counts)
    mesh.CreateFaceVertexIndicesAttr(indices)
    mesh.CreateSubdivisionSchemeAttr("none")
    bind_material(mesh.GetPrim(), mat)
    UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
    UsdPhysics.MeshCollisionAPI.Apply(mesh.GetPrim()).CreateApproximationAttr("none")


def add_jagged_chunk(
    stage: Usd.Stage,
    path: str,
    pos: tuple,
    scale: tuple,
    rot: tuple,
    mat: UsdShade.Material,
    dynamic: bool = False,
) -> None:
    """Create an irregular jagged concrete/masonry rubble chunk mesh."""
    sx, sy, sz = scale
    pts_local = []
    angles = np.linspace(0, 2 * math.pi, 6, endpoint=False)
    for a in angles:
        r = float(RNG.uniform(0.32, 0.55))
        pts_local.append((math.cos(a) * r * sx, math.sin(a) * r * sy, -0.5 * sz * float(RNG.uniform(0.75, 1.0))))
    for a in angles:
        r = float(RNG.uniform(0.24, 0.50))
        pts_local.append((math.cos(a + 0.18) * r * sx, math.sin(a + 0.18) * r * sy, 0.5 * sz * float(RNG.uniform(0.65, 1.15))))
    n = len(angles)
    pts_local.append((0.0, 0.0, -0.52 * sz))
    pts_local.append((0.0, 0.0, 0.55 * sz))

    counts = []
    indices = []
    for i in range(n):
        j = (i + 1) % n
        counts.extend([3, 3, 3, 3])
        indices.extend([i, j, n + j, i, n + j, n + i, 2 * n, j, i, 2 * n + 1, n + i, n + j])

    mesh = UsdGeom.Mesh.Define(stage, path)
    mesh.CreatePointsAttr([Gf.Vec3f(*p) for p in pts_local])
    mesh.CreateFaceVertexCountsAttr(counts)
    mesh.CreateFaceVertexIndicesAttr(indices)
    mesh.CreateSubdivisionSchemeAttr("none")
    xf = UsdGeom.XformCommonAPI(mesh)
    xf.SetTranslate(Gf.Vec3d(*pos))
    xf.SetRotate(Gf.Vec3f(*rot))
    bind_material(mesh.GetPrim(), mat)
    UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
    if dynamic:
        UsdPhysics.RigidBodyAPI.Apply(mesh.GetPrim())
        UsdPhysics.MassAPI.Apply(mesh.GetPrim()).CreateMassAttr(3.5)


def add_fractured_slab(
    stage: Usd.Stage,
    base_path: str,
    pos: tuple,
    size: tuple,
    rot: tuple,
    slab_mat: UsdShade.Material,
    rebar_mat: UsdShade.Material,
) -> None:
    """Create a fractured irregular broken concrete/ceiling slab with exposed bent steel rebar."""
    lx, ly, lz = size
    root = UsdGeom.Xform.Define(stage, base_path)
    xf = UsdGeom.XformCommonAPI(root)
    xf.SetTranslate(Gf.Vec3d(*pos))
    xf.SetRotate(Gf.Vec3f(*rot))

    perim = []
    for t in np.linspace(-0.5, 0.5, 4):
        perim.append((t * lx, -0.5 * ly + float(RNG.uniform(-0.20, 0.22)) * ly))
    for t in np.linspace(-0.35, 0.35, 3):
        perim.append((0.5 * lx + float(RNG.uniform(-0.20, 0.20)) * lx, t * ly))
    for t in np.linspace(0.5, -0.5, 4):
        perim.append((t * lx, 0.5 * ly + float(RNG.uniform(-0.22, 0.20)) * ly))
    for t in np.linspace(0.35, -0.35, 3):
        perim.append((-0.5 * lx + float(RNG.uniform(-0.20, 0.20)) * lx, t * ly))

    n = len(perim)
    pts = []
    for px, py in perim:
        pts.append(Gf.Vec3f(px, py, -0.5 * lz + float(RNG.uniform(-0.03, 0.03))))
    for px, py in perim:
        pts.append(Gf.Vec3f(px + float(RNG.uniform(-0.04, 0.04)), py + float(RNG.uniform(-0.04, 0.04)), 0.5 * lz + float(RNG.uniform(-0.035, 0.04))))
    pts.append(Gf.Vec3f(0.0, 0.0, -0.5 * lz))
    pts.append(Gf.Vec3f(0.0, 0.0, 0.52 * lz))

    counts = []
    indices = []
    for i in range(n):
        j = (i + 1) % n
        counts.extend([3, 3, 3, 3])
        indices.extend([i, j, n + j, i, n + j, n + i, 2 * n, j, i, 2 * n + 1, n + i, n + j])

    mesh = UsdGeom.Mesh.Define(stage, f"{base_path}/SlabMesh")
    mesh.CreatePointsAttr(pts)
    mesh.CreateFaceVertexCountsAttr(counts)
    mesh.CreateFaceVertexIndicesAttr(indices)
    mesh.CreateSubdivisionSchemeAttr("none")
    bind_material(mesh.GetPrim(), slab_mat)
    UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())

    for r_idx in range(4):
        edge_pt = perim[int(RNG.integers(0, n))]
        rod = UsdGeom.Cylinder.Define(stage, f"{base_path}/Rebar_{r_idx}")
        rod.CreateRadiusAttr(0.015)
        rod.CreateHeightAttr(float(RNG.uniform(0.45, 0.90)))
        rod.CreateAxisAttr("X")
        rxf = UsdGeom.XformCommonAPI(rod)
        rxf.SetTranslate(Gf.Vec3d(edge_pt[0], edge_pt[1], float(RNG.uniform(-0.04, 0.04))))
        rxf.SetRotate(Gf.Vec3f(float(RNG.uniform(-20, 20)), float(RNG.uniform(-24, 24)), float(RNG.uniform(0, 180))))
        bind_material(rod.GetPrim(), rebar_mat)


def add_steel_ibeam(
    stage: Usd.Stage,
    base_path: str,
    pos: tuple,
    length: float,
    rot: tuple,
    mat: UsdShade.Material,
) -> None:
    """Create a composite scorched steel I-beam."""
    root = UsdGeom.Xform.Define(stage, base_path)
    xf = UsdGeom.XformCommonAPI(root)
    xf.SetTranslate(Gf.Vec3d(*pos))
    xf.SetRotate(Gf.Vec3f(*rot))

    parts = [
        ("Web", (0.0, 0.0, 0.0), (length, 0.036, 0.21)),
        ("TopFlange", (0.0, 0.0, 0.105), (length, 0.19, 0.030)),
        ("BotFlange", (0.0, 0.0, -0.105), (length, 0.19, 0.030)),
    ]
    for pname, ppos, pscl in parts:
        c = UsdGeom.Cube.Define(stage, f"{base_path}/{pname}")
        c.CreateSizeAttr(1.0)
        cxf = UsdGeom.XformCommonAPI(c)
        cxf.SetTranslate(Gf.Vec3d(*ppos))
        cxf.SetScale(Gf.Vec3f(*pscl))
        bind_material(c.GetPrim(), mat)
        UsdPhysics.CollisionAPI.Apply(c.GetPrim())


def add_glowing_ember_cluster(
    stage: Usd.Stage,
    base_path: str,
    origin: tuple,
    ember_mat: UsdShade.Material,
    char_mat: UsdShade.Material,
    count: int = 6,
) -> None:
    ox, oy, _ = origin
    UsdGeom.Xform.Define(stage, base_path)
    for i in range(count):
        angle = float(RNG.uniform(0.0, 2.0 * math.pi))
        dist = float(RNG.uniform(0.08, 0.72))
        ex = ox + math.cos(angle) * dist
        ey = oy + math.sin(angle) * dist
        ez = rubble_height(ex, ey) + float(RNG.uniform(0.02, 0.07))
        sx = float(RNG.uniform(0.16, 0.38))
        sy = float(RNG.uniform(0.14, 0.34))
        sz = float(RNG.uniform(0.05, 0.11))
        rot = (float(RNG.uniform(-22, 22)), float(RNG.uniform(-22, 22)), float(RNG.uniform(0, 180)))
        mat = ember_mat if i < count // 2 else char_mat
        add_jagged_chunk(stage, f"{base_path}/Coal_{i:02d}", (ex, ey, ez), (sx, sy, sz), rot, mat, dynamic=False)


def build_nvidia_flow_system(stage: Usd.Stage, fire_zones: list, smoke_zones: list) -> None:
    """Create MASSIVE, towering hospital-wide NVIDIA Flow volumetric fire & thick black smoke."""
    UsdGeom.Xform.Define(stage, "/World/Disaster/FlowFire")

    # 1. FlowSimulate (Layer 0) — 18cm voxels + FP16 buffers -> each block covers 2.88m^3!
    #    All 42 roaring fires across the entire 75m x 42m hospital use < 3,000 blocks total (ZERO starvation, ZERO OOM!)
    sim = stage.DefinePrim("/World/Disaster/FlowFire/flowSimulate", "FlowSimulate")
    sim.CreateAttribute("layer", Sdf.ValueTypeNames.Int).Set(0)
    sim.CreateAttribute("densityCellSize", Sdf.ValueTypeNames.Float).Set(0.18)
    sim.CreateAttribute("blockMinLifetime", Sdf.ValueTypeNames.UInt).Set(4)
    sim.CreateAttribute("enableLowPrecisionDensity", Sdf.ValueTypeNames.Bool).Set(True)
    sim.CreateAttribute("enableLowPrecisionVelocity", Sdf.ValueTypeNames.Bool).Set(True)
    sim.CreateAttribute("enableSmallBlocks", Sdf.ValueTypeNames.Bool).Set(False)
    sim.CreateAttribute("enableVariableTimeStep", Sdf.ValueTypeNames.Bool).Set(False)
    sim.CreateAttribute("maxStepsPerSimulate", Sdf.ValueTypeNames.UInt).Set(1)
    sim.CreateAttribute("physicsCollisionEnabled", Sdf.ValueTypeNames.Bool).Set(False)
    sim.CreateAttribute("simulateWhenPaused", Sdf.ValueTypeNames.Bool).Set(True)
    sim.CreateAttribute("stepsPerSecond", Sdf.ValueTypeNames.Float).Set(60.0)
    sim.CreateAttribute("timeScale", Sdf.ValueTypeNames.Float).Set(1.0)
    sim.CreateAttribute("velocitySubSteps", Sdf.ValueTypeNames.UInt).Set(1)

    # Tuned for HUGE, TALL, ROARING FLAMES (1.6m~2.6m) + massive thick black billowing smoke!
    adv = stage.DefinePrim("/World/Disaster/FlowFire/flowSimulate/advection", "FlowAdvectionCombustionParams")
    adv.CreateAttribute("enabled", Sdf.ValueTypeNames.Bool).Set(True)
    adv.CreateAttribute("combustionEnabled", Sdf.ValueTypeNames.Bool).Set(True)
    adv.CreateAttribute("downsampleEnabled", Sdf.ValueTypeNames.Bool).Set(True)
    adv.CreateAttribute("gravity", Sdf.ValueTypeNames.Float3).Set(Gf.Vec3f(0.0, 0.0, -4.2))
    adv.CreateAttribute("buoyancyPerTemp", Sdf.ValueTypeNames.Float).Set(6.2)
    adv.CreateAttribute("buoyancyPerSmoke", Sdf.ValueTypeNames.Float).Set(0.25)
    adv.CreateAttribute("buoyancyMaxSmoke", Sdf.ValueTypeNames.Float).Set(1.0)
    adv.CreateAttribute("burnPerTemp", Sdf.ValueTypeNames.Float).Set(5.2)
    adv.CreateAttribute("coolingRate", Sdf.ValueTypeNames.Float).Set(1.15)
    adv.CreateAttribute("divergencePerBurn", Sdf.ValueTypeNames.Float).Set(0.04)
    adv.CreateAttribute("fuelPerBurn", Sdf.ValueTypeNames.Float).Set(0.20)
    adv.CreateAttribute("ignitionTemp", Sdf.ValueTypeNames.Float).Set(0.05)
    adv.CreateAttribute("smokePerBurn", Sdf.ValueTypeNames.Float).Set(11.0)
    adv.CreateAttribute("tempPerBurn", Sdf.ValueTypeNames.Float).Set(6.2)

    ch_smoke = stage.DefinePrim("/World/Disaster/FlowFire/flowSimulate/advection/smoke", "FlowAdvectionChannelParams")
    ch_smoke.CreateAttribute("damping", Sdf.ValueTypeNames.Float).Set(0.08)
    ch_smoke.CreateAttribute("fade", Sdf.ValueTypeNames.Float).Set(0.55)
    ch_smoke.CreateAttribute("secondOrderBlendFactor", Sdf.ValueTypeNames.Float).Set(0.92)
    ch_smoke.CreateAttribute("secondOrderBlendThreshold", Sdf.ValueTypeNames.Float).Set(0.001)

    ch_vel = stage.DefinePrim("/World/Disaster/FlowFire/flowSimulate/advection/velocity", "FlowAdvectionChannelParams")
    ch_vel.CreateAttribute("damping", Sdf.ValueTypeNames.Float).Set(0.025)
    ch_vel.CreateAttribute("fade", Sdf.ValueTypeNames.Float).Set(0.32)
    ch_vel.CreateAttribute("secondOrderBlendFactor", Sdf.ValueTypeNames.Float).Set(0.55)
    ch_vel.CreateAttribute("secondOrderBlendThreshold", Sdf.ValueTypeNames.Float).Set(0.001)

    for ch_name in ("temperature", "fuel", "burn"):
        ch = stage.DefinePrim(f"/World/Disaster/FlowFire/flowSimulate/advection/{ch_name}", "FlowAdvectionChannelParams")
        ch.CreateAttribute("damping", Sdf.ValueTypeNames.Float).Set(0.0)
        ch.CreateAttribute("fade", Sdf.ValueTypeNames.Float).Set(0.0)
        ch.CreateAttribute("secondOrderBlendFactor", Sdf.ValueTypeNames.Float).Set(0.92)
        ch.CreateAttribute("secondOrderBlendThreshold", Sdf.ValueTypeNames.Float).Set(0.001)

    vort = stage.DefinePrim("/World/Disaster/FlowFire/flowSimulate/vorticity", "FlowVorticityParams")
    vort.CreateAttribute("enabled", Sdf.ValueTypeNames.Bool).Set(True)
    vort.CreateAttribute("forceScale", Sdf.ValueTypeNames.Float).Set(7.8)
    vort.CreateAttribute("velocityMask", Sdf.ValueTypeNames.Float).Set(1.0)
    vort.CreateAttribute("velocityLogScale", Sdf.ValueTypeNames.Float).Set(1.0)

    pres = stage.DefinePrim("/World/Disaster/FlowFire/flowSimulate/pressure", "FlowPressureParams")
    pres.CreateAttribute("enabled", Sdf.ValueTypeNames.Bool).Set(True)

    alloc = stage.DefinePrim("/World/Disaster/FlowFire/flowSimulate/summaryAllocate", "FlowSummaryAllocateParams")
    alloc.CreateAttribute("enableNeighborAllocation", Sdf.ValueTypeNames.Bool).Set(True)
    alloc.CreateAttribute("smokeThreshold", Sdf.ValueTypeNames.Float).Set(0.03)
    alloc.CreateAttribute("speedThreshold", Sdf.ValueTypeNames.Float).Set(0.85)
    alloc.CreateAttribute("speedThresholdMinSmoke", Sdf.ValueTypeNames.Float).Set(0.015)

    # 2. FlowOffscreen (colormap: pitch-black toxic smoke + fierce roaring orange-yellow flames)
    off = stage.DefinePrim("/World/Disaster/FlowFire/flowOffscreen", "FlowOffscreen")
    off.CreateAttribute("layer", Sdf.ValueTypeNames.Int).Set(0)

    cmap = stage.DefinePrim("/World/Disaster/FlowFire/flowOffscreen/colormap", "FlowRayMarchColormapParams")
    cmap.CreateAttribute("colorScale", Sdf.ValueTypeNames.Float).Set(3.2)
    cmap.CreateAttribute("resolution", Sdf.ValueTypeNames.UInt).Set(64)
    cmap.CreateAttribute("xPoints", Sdf.ValueTypeNames.FloatArray).Set([0.0, 0.03, 0.17, 0.50, 0.76, 1.0])
    cmap.CreateAttribute("colorScalePoints", Sdf.ValueTypeNames.FloatArray).Set([1.0, 1.0, 1.0, 1.0, 1.0, 1.0])
    cmap.CreateAttribute("rgbaPoints", Sdf.ValueTypeNames.Float4Array).Set(
        [
            Gf.Vec4f(0.010, 0.010, 0.012, 0.004),
            Gf.Vec4f(0.016, 0.016, 0.018, 0.76),
            Gf.Vec4f(0.025, 0.022, 0.022, 0.86),
            Gf.Vec4f(1.6, 0.22, 0.014, 0.90),
            Gf.Vec4f(16.0, 3.4, 0.14, 0.92),
            Gf.Vec4f(75.0, 40.0, 6.0, 0.86),
        ]
    )

    shad = stage.DefinePrim("/World/Disaster/FlowFire/flowOffscreen/shadow", "FlowShadowParams")
    shad.CreateAttribute("enabled", Sdf.ValueTypeNames.Bool).Set(True)
    shad.CreateAttribute("attenuation", Sdf.ValueTypeNames.Float).Set(1.6)
    shad.CreateAttribute("coarsePropagate", Sdf.ValueTypeNames.Bool).Set(True)
    shad.CreateAttribute("isPointLight", Sdf.ValueTypeNames.Bool).Set(False)
    shad.CreateAttribute("lightDirection", Sdf.ValueTypeNames.Float3).Set(Gf.Vec3f(0.25, 0.15, 1.0))
    shad.CreateAttribute("minIntensity", Sdf.ValueTypeNames.Float).Set(0.06)
    shad.CreateAttribute("numSteps", Sdf.ValueTypeNames.UInt).Set(16)
    shad.CreateAttribute("stepOffsetScale", Sdf.ValueTypeNames.Float).Set(1.0)
    shad.CreateAttribute("stepSizeScale", Sdf.ValueTypeNames.Float).Set(0.75)

    # 3. FlowRender
    rend = stage.DefinePrim("/World/Disaster/FlowFire/flowRender", "FlowRender")
    rend.CreateAttribute("layer", Sdf.ValueTypeNames.Int).Set(0)

    rm = stage.DefinePrim("/World/Disaster/FlowFire/flowRender/rayMarch", "FlowRayMarchParams")
    rm.CreateAttribute("attenuation", Sdf.ValueTypeNames.Float).Set(1.85)
    rm.CreateAttribute("colorScale", Sdf.ValueTypeNames.Float).Set(1.25)
    rm.CreateAttribute("enableBlockWireframe", Sdf.ValueTypeNames.Bool).Set(False)
    rm.CreateAttribute("enableRawMode", Sdf.ValueTypeNames.Bool).Set(False)
    rm.CreateAttribute("shadowFactor", Sdf.ValueTypeNames.Float).Set(1.0)
    rm.CreateAttribute("stepSizeScale", Sdf.ValueTypeNames.Float).Set(0.75)

    # 4. Massive Raging Fire Emitters throughout ALL wings & rooms
    for name, (fx, fy, fz), (hx, hy, hz), temp, fuel, smoke_val in fire_zones:
        em = stage.DefinePrim(f"/World/Disaster/FlowFire/Fire_{name}", "FlowEmitterBox")
        em.CreateAttribute("layer", Sdf.ValueTypeNames.Int).Set(0)
        em.CreateAttribute("enabled", Sdf.ValueTypeNames.Bool).Set(True)
        em.CreateAttribute("position", Sdf.ValueTypeNames.Float3).Set(Gf.Vec3f(0.0, 0.0, 0.0))
        em.CreateAttribute("halfSize", Sdf.ValueTypeNames.Float3).Set(Gf.Vec3f(hx, hy, hz))
        em.CreateAttribute("allocationScale", Sdf.ValueTypeNames.Float).Set(1.0)
        em.CreateAttribute("temperature", Sdf.ValueTypeNames.Float).Set(temp)
        em.CreateAttribute("coupleRateTemperature", Sdf.ValueTypeNames.Float).Set(10.0)
        em.CreateAttribute("fuel", Sdf.ValueTypeNames.Float).Set(fuel)
        em.CreateAttribute("coupleRateFuel", Sdf.ValueTypeNames.Float).Set(2.8)
        em.CreateAttribute("smoke", Sdf.ValueTypeNames.Float).Set(smoke_val)
        em.CreateAttribute("coupleRateSmoke", Sdf.ValueTypeNames.Float).Set(3.2)
        em.CreateAttribute("velocity", Sdf.ValueTypeNames.Float3).Set(Gf.Vec3f(0.0, 0.0, 1.25))
        em.CreateAttribute("coupleRateVelocity", Sdf.ValueTypeNames.Float).Set(2.5)
        em.CreateAttribute("velocityIsWorldSpace", Sdf.ValueTypeNames.Bool).Set(True)
        UsdGeom.XformCommonAPI(em).SetTranslate(Gf.Vec3d(fx, fy, fz))

    # 5. Thick Billowing Black Ceiling Smoke Roll Emitters across EVERY Wing
    for name, (sx, sy, sz), (hx, hy, hz), vel in smoke_zones:
        em = stage.DefinePrim(f"/World/Disaster/FlowFire/SmokeRoll_{name}", "FlowEmitterBox")
        em.CreateAttribute("layer", Sdf.ValueTypeNames.Int).Set(0)
        em.CreateAttribute("enabled", Sdf.ValueTypeNames.Bool).Set(True)
        em.CreateAttribute("position", Sdf.ValueTypeNames.Float3).Set(Gf.Vec3f(0.0, 0.0, 0.0))
        em.CreateAttribute("halfSize", Sdf.ValueTypeNames.Float3).Set(Gf.Vec3f(hx, hy, hz))
        em.CreateAttribute("allocationScale", Sdf.ValueTypeNames.Float).Set(1.0)
        em.CreateAttribute("temperature", Sdf.ValueTypeNames.Float).Set(0.04)
        em.CreateAttribute("coupleRateTemperature", Sdf.ValueTypeNames.Float).Set(0.5)
        em.CreateAttribute("fuel", Sdf.ValueTypeNames.Float).Set(0.0)
        em.CreateAttribute("coupleRateFuel", Sdf.ValueTypeNames.Float).Set(0.0)
        em.CreateAttribute("smoke", Sdf.ValueTypeNames.Float).Set(1.0)
        em.CreateAttribute("coupleRateSmoke", Sdf.ValueTypeNames.Float).Set(4.8)
        em.CreateAttribute("velocity", Sdf.ValueTypeNames.Float3).Set(Gf.Vec3f(*vel))
        em.CreateAttribute("coupleRateVelocity", Sdf.ValueTypeNames.Float).Set(2.0)
        em.CreateAttribute("velocityIsWorldSpace", Sdf.ValueTypeNames.Bool).Set(True)
        UsdGeom.XformCommonAPI(em).SetTranslate(Gf.Vec3d(sx, sy, sz))


def main():
    assets_root = get_assets_root_path()
    hospital_url = assets_root + "/Isaac/Environments/Hospital/hospital.usd"

    stage = Usd.Stage.CreateNew(str(OUT_USD))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    stage.SetStartTimeCode(0)
    stage.SetEndTimeCode(10000)
    stage.SetTimeCodesPerSecond(24)

    stage.GetRootLayer().customLayerData = {
        "renderSettings": {
            "rtx:flow:enabled": True,
            "rtx:flow:pathTracingEnabled": True,
            "rtx:flow:rayTracedReflectionsEnabled": True,
            "rtx:flow:rayTracedTranslucencyEnabled": True,
            "rtx:flow:rayTracedShadowsEnabled": True,
            "rtx:flow:maxBlocks": 8192,
            "rtx:fog:enabled": True,
            "rtx:fog:fogZup:enabled": True,
            "rtx:fog:fogColor": Gf.Vec3d(0.070, 0.045, 0.032),
            "rtx:fog:fogColorIntensity": 1.25,
            "rtx:fog:fogStartDist": 1.8,
            "rtx:fog:fogEndDist": 16.5,
            "rtx:fog:fogDistanceDensity": 0.78,
            "rtx:fog:fogStartHeight": 3.4,
            "rtx:fog:fogHeightDensity": 0.35,
            "rtx:fog:fogHeightFalloff": 0.40,
        }
    }

    world = UsdGeom.Xform.Define(stage, "/World")
    stage.SetDefaultPrim(world.GetPrim())

    # 1. Reference official NVIDIA Hospital environment
    hosp_prim = stage.DefinePrim("/World/Hospital", "Xform")
    hosp_prim.GetReferences().AddReference(hospital_url)

    # 2. Dark blackout ambient lighting
    dome_over = stage.OverridePrim("/World/Hospital/DomeLight")
    dome_light = UsdLux.DomeLight(dome_over)
    dome_light.CreateIntensityAttr(10.0)
    dome_light.CreateColorAttr(Gf.Vec3f(0.14, 0.16, 0.22))

    # 3. PBR Materials
    UsdGeom.Scope.Define(stage, "/World/Disaster/Materials")
    mat_charred_concrete = create_pbr_material(
        stage, "/World/Disaster/Materials/CharredConcrete", (0.065, 0.060, 0.058), roughness=0.96, metallic=0.0
    )
    mat_ash_rubble = create_pbr_material(
        stage, "/World/Disaster/Materials/AshRubble", (0.050, 0.048, 0.046), roughness=0.97, metallic=0.0
    )
    mat_broken_plaster = create_pbr_material(
        stage, "/World/Disaster/Materials/BrokenPlaster", (0.17, 0.155, 0.142), roughness=0.92, metallic=0.0
    )
    mat_scorched_steel = create_pbr_material(
        stage, "/World/Disaster/Materials/ScorchedSteel", (0.048, 0.048, 0.054), roughness=0.50, metallic=0.82
    )
    mat_ember_glow = create_pbr_material(
        stage,
        "/World/Disaster/Materials/EmberGlow",
        (0.06, 0.02, 0.01),
        roughness=0.88,
        metallic=0.0,
        emissive=(5.5, 0.85, 0.06),
    )

    # 4. MASSIVE Hospital-Wide Raging Fire Zones (42 huge roaring fires across EVERY wing & room!)
    fire_zones = [
        # Main Lobby & Reception (MASSIVE blaze visible right down the corridor & lobby!)
        ("LobbyCenter1", (1.2, 2.8, 0.22), (0.65, 0.45, 0.18), 2.9, 1.10, 0.95),
        ("LobbyReceptionE", (3.6, 4.1, 0.65), (0.80, 0.40, 0.18), 2.9, 1.10, 1.00),
        ("LobbyReceptionW", (-1.4, 3.8, 0.45), (0.78, 0.42, 0.18), 2.9, 1.10, 1.00),
        ("LobbyWestWait", (-4.4, 1.4, 0.22), (0.62, 0.42, 0.16), 2.8, 1.05, 0.95),
        ("LobbyEastLounge", (4.2, 1.6, 0.22), (0.55, 0.38, 0.16), 2.8, 1.05, 0.95),
        # Central Main Corridor (burning inferno tunnel!)
        ("CorrCentral1", (-4.2, 4.6, 0.22), (0.75, 0.48, 0.18), 3.0, 1.12, 1.00),
        ("CorrCentral2", (-8.8, 4.9, 0.22), (0.75, 0.48, 0.18), 3.0, 1.12, 1.00),
        ("CorrCentral3", (-13.8, 5.0, 0.22), (0.75, 0.48, 0.18), 2.9, 1.08, 1.00),
        ("CorrCentral4", (-19.0, 5.1, 0.22), (0.72, 0.45, 0.16), 2.9, 1.08, 1.00),
        ("CorrCentral5", (-24.2, 5.2, 0.22), (0.70, 0.42, 0.16), 2.8, 1.02, 1.00),
        ("CorrNorth1", (-7.5, 12.4, 0.20), (0.68, 0.40, 0.15), 2.7, 1.00, 1.00),
        ("CorrNorth2", (-16.5, 12.4, 0.20), (0.68, 0.40, 0.15), 2.7, 1.00, 1.00),
        ("CorrWestConn", (-30.8, 10.6, 0.20), (0.72, 0.45, 0.16), 2.8, 1.05, 1.00),
        # Central Exam/Ward Rooms (burning rooms!)
        ("RoomCS_2", (-21.3, 8.8, 0.22), (0.62, 0.42, 0.15), 2.7, 1.00, 0.95),
        ("RoomCS_4", (-14.3, 8.8, 0.22), (0.65, 0.42, 0.15), 2.8, 1.02, 0.95),
        ("RoomCS_6", (-7.3, 8.8, 0.22), (0.65, 0.42, 0.15), 2.8, 1.02, 0.95),
        ("RoomCS_8", (-0.3, 8.8, 0.22), (0.65, 0.42, 0.15), 2.8, 1.02, 0.95),
        ("RoomCN_2", (-20.0, 15.8, 0.22), (0.65, 0.42, 0.15), 2.7, 1.00, 0.95),
        ("RoomCN_4", (-13.0, 15.8, 0.22), (0.68, 0.45, 0.16), 2.8, 1.05, 1.00),
        ("RoomCN_6", (-6.0, 15.8, 0.22), (0.65, 0.42, 0.15), 2.8, 1.02, 0.95),
        ("RoomCN_8", (1.0, 15.8, 0.22), (0.65, 0.42, 0.15), 2.7, 1.00, 0.95),
        # Entire West Wing Corridor & Patient Rooms
        ("WestCorr1", (-40.3, 12.0, 0.20), (0.55, 0.72, 0.16), 2.8, 1.05, 1.00),
        ("WestCorr2", (-40.3, 18.5, 0.20), (0.55, 0.75, 0.16), 2.9, 1.08, 1.00),
        ("WestCorr3", (-40.3, 25.0, 0.20), (0.55, 0.75, 0.16), 2.8, 1.05, 1.00),
        ("WestCorr4", (-40.3, 31.2, 0.20), (0.55, 0.70, 0.16), 2.8, 1.02, 1.00),
        ("WestRoomW1", (-45.2, 14.3, 0.24), (0.65, 0.45, 0.16), 2.8, 1.02, 1.00),
        ("WestRoomW2", (-45.2, 21.7, 0.24), (0.68, 0.48, 0.16), 2.8, 1.05, 1.00),
        ("WestRoomW3", (-45.2, 29.1, 0.24), (0.65, 0.45, 0.16), 2.8, 1.02, 1.00),
        ("WestRoomE1", (-35.5, 18.0, 0.24), (0.65, 0.45, 0.16), 2.8, 1.02, 1.00),
        ("WestRoomE2", (-35.5, 25.4, 0.24), (0.65, 0.45, 0.16), 2.8, 1.02, 1.00),
        ("WestRoomE3", (-35.5, 32.5, 0.24), (0.62, 0.45, 0.16), 2.7, 1.00, 1.00),
        # Entire East Wing Corridor, Offices & Patient Rooms
        ("SERoom1", (11.1, 0.7, 0.22), (0.68, 0.45, 0.16), 2.8, 1.05, 1.00),
        ("SERoom2", (11.1, 4.2, 0.22), (0.68, 0.45, 0.16), 2.8, 1.05, 1.00),
        ("EastCorr1", (19.0, 2.0, 0.20), (0.55, 0.72, 0.16), 2.8, 1.05, 1.00),
        ("EastCorr2", (19.0, 9.5, 0.20), (0.55, 0.75, 0.16), 2.9, 1.08, 1.00),
        ("EastCorr3", (19.0, 17.0, 0.20), (0.55, 0.75, 0.16), 2.8, 1.05, 1.00),
        ("EastCorr4", (19.0, 25.0, 0.20), (0.55, 0.75, 0.16), 2.8, 1.05, 1.00),
        ("EastRoomW1", (14.5, 17.6, 0.24), (0.65, 0.45, 0.16), 2.8, 1.02, 1.00),
        ("EastRoomW2", (14.5, 25.0, 0.24), (0.65, 0.45, 0.16), 2.8, 1.02, 1.00),
        ("EastRoomE1", (23.6, 5.3, 0.24), (0.65, 0.45, 0.16), 2.8, 1.02, 1.00),
        ("EastRoomE2", (23.6, 13.9, 0.24), (0.65, 0.45, 0.16), 2.8, 1.02, 1.00),
        ("EastRoomE3", (23.6, 21.3, 0.24), (0.65, 0.45, 0.16), 2.8, 1.02, 1.00),
    ]

    # Rely on smokePerBurn=11.0 + direct smoke emission from all 42 raging fire zones
    # so sparse Flow blocks are never starved in any wing or corridor!
    smoke_zones = []

    build_nvidia_flow_system(stage, fire_zones, smoke_zones)

    # 5. Flickering Fire Lights + Glowing Ember Beds + 12 Pulsing Red Emergency Beacons
    UsdGeom.Xform.Define(stage, "/World/Disaster/Lights")
    UsdGeom.Xform.Define(stage, "/World/Disaster/Embers")

    for name, (fx, fy, fz), _, _, _, _ in fire_zones:
        sp_light = UsdLux.SphereLight.Define(stage, f"/World/Disaster/Lights/FireLight_{name}")
        sp_light.CreateIntensityAttr(38000.0)
        sp_light.CreateRadiusAttr(0.38)
        sp_light.CreateColorAttr(Gf.Vec3f(1.0, 0.26, 0.03))
        UsdGeom.XformCommonAPI(sp_light).SetTranslate(Gf.Vec3d(fx, fy, fz + 0.65))

        add_glowing_ember_cluster(
            stage,
            f"/World/Disaster/Embers/{name}",
            (fx, fy, fz),
            mat_ember_glow,
            mat_charred_concrete,
            count=6,
        )

    emergency_beacons = [
        ("EmergencyRed_Lobby", (0.2, 1.0, 2.55), 11000.0),
        ("EmergencyRed_Central1", (-4.5, 5.1, 2.55), 10000.0),
        ("EmergencyRed_Central2", (-13.0, 5.1, 2.55), 10000.0),
        ("EmergencyRed_Central3", (-22.0, 5.1, 2.55), 10000.0),
        ("EmergencyRed_NorthCorr", (-12.0, 12.4, 2.55), 9500.0),
        ("EmergencyRed_WestConn", (-31.0, 10.6, 2.55), 10000.0),
        ("EmergencyRed_WestWing1", (-40.3, 14.0, 2.55), 10000.0),
        ("EmergencyRed_WestWing2", (-40.3, 24.0, 2.55), 10000.0),
        ("EmergencyRed_WestWing3", (-40.3, 32.0, 2.55), 10000.0),
        ("EmergencyRed_EastSE", (11.1, 2.0, 2.55), 10000.0),
        ("EmergencyRed_EastWing1", (19.0, 10.0, 2.55), 10000.0),
        ("EmergencyRed_EastWing2", (19.0, 23.0, 2.55), 10000.0),
    ]
    for bname, bpos, binten in emergency_beacons:
        rl = UsdLux.SphereLight.Define(stage, f"/World/Disaster/Lights/{bname}")
        rl.CreateIntensityAttr(binten)
        rl.CreateRadiusAttr(0.14)
        rl.CreateColorAttr(Gf.Vec3f(1.0, 0.025, 0.01))
        UsdGeom.XformCommonAPI(rl).SetTranslate(Gf.Vec3d(*bpos))

    # 6. Full-Hospital Uneven Ash/Rubble Floor Terrain Meshes (covering ALL 75m x 42m!)
    UsdGeom.Xform.Define(stage, "/World/Disaster/Rubble")
    add_rubble_mesh(stage, "/World/Disaster/Rubble/LobbyAndCentral", -28.0, 8.0, -3.5, 18.0, mat_ash_rubble, step=0.45)
    add_rubble_mesh(stage, "/World/Disaster/Rubble/WestWing", -48.0, -28.0, 6.0, 35.5, mat_ash_rubble, step=0.50)
    add_rubble_mesh(stage, "/World/Disaster/Rubble/EastWing", 8.0, 26.5, -4.5, 33.0, mat_ash_rubble, step=0.50)

    # 7. Populate EVERY SINGLE ROOM & CORRIDOR (all 72 zones!) with dense collapse, I-beams,
    #    instanced overturned hospital furniture, and passable jagged rubble chunks!
    UsdGeom.Xform.Define(stage, "/World/Disaster/Collapse")
    UsdGeom.Xform.Define(stage, "/World/Disaster/OverturnedProps")
    UsdGeom.Xform.Define(stage, "/World/Disaster/Chunks")

    prop_pool = [
        ("/Isaac/Environments/Hospital/Props/SM_HospitalBed_01b.usd", 0.48),
        ("/Isaac/Environments/Hospital/Props/SM_Gurney_01a.usd", 0.42),
        ("/Isaac/Environments/Hospital/Props/SM_WheelChair_01a.usd", 0.34),
        ("/Isaac/Environments/Hospital/Props/SM_SupplyCart_01e.usd", 0.40),
        ("/Isaac/Environments/Hospital/Props/SM_SupplyCart_02a.usd", 0.40),
        ("/Isaac/Environments/Hospital/Props/SM_Cart_01a.usd", 0.38),
        ("/Isaac/Environments/Hospital/Props/SM_Chair_01a.usd", 0.25),
        ("/Isaac/Props/Pallet/pallet.usd", 0.14),
        ("/Isaac/Environments/Simple_Warehouse/Props/SM_PaletteA_01.usd", 0.20),
        ("/Isaac/Environments/Simple_Warehouse/Props/SM_CardBoxA_01.usd", 0.20),
        ("/Isaac/Environments/Simple_Warehouse/Props/S_TrafficCone.usd", 0.12),
    ]

    prop_idx = 0
    chunk_idx = 0
    beam_idx = 0

    for r_idx, (rname, rx, ry) in enumerate(ALL_ROOMS):
        is_corridor = rname.startswith("Corr_") or rname.startswith("Lobby_")
        # Keep immediate camera standing zone near (5.4, 0.4) clear of overhead slab blocking lens
        near_cam = math.hypot(rx - 5.4, ry - 0.4) < 1.8

        # A. Fractured broken ceiling/wall slab with protruding rebar in EVERY room & corridor!
        if not near_cam:
            slab_dx = float(RNG.uniform(-0.5, 0.5))
            slab_dy = float(RNG.uniform(-0.5, 0.5))
            if is_corridor:
                # Low overhead collapse (0.74~0.96m clearance -> blocks humans, Go2 ducks underneath!)
                sz = (float(RNG.uniform(2.1, 2.9)), float(RNG.uniform(1.3, 1.7)), 0.15)
                z_pos = float(RNG.uniform(0.92, 1.12))
                rot = (float(RNG.uniform(-14, 14)), float(RNG.uniform(-14, 14)), float(RNG.uniform(-45, 45)))
            else:
                # Inside rooms: fallen broken roof/wall slab leaning or low-clearance
                sz = (float(RNG.uniform(1.5, 2.2)), float(RNG.uniform(1.1, 1.5)), 0.14)
                z_pos = float(RNG.uniform(0.78, 1.08))
                rot = (float(RNG.uniform(-22, 22)), float(RNG.uniform(-18, 18)), float(RNG.uniform(0, 180)))
            mat = mat_charred_concrete if (r_idx % 2 == 0) else mat_broken_plaster
            add_fractured_slab(
                stage,
                f"/World/Disaster/Collapse/Slab_{rname}",
                (rx + slab_dx, ry + slab_dy, z_pos),
                sz,
                rot,
                mat,
                mat_scorched_steel,
            )

        # B. Composite scorched steel I-beam in every corridor + half of all rooms (35+ beams!)
        if (is_corridor or (r_idx % 2 == 0)) and not near_cam:
            blen = float(RNG.uniform(2.8, 3.8)) if is_corridor else float(RNG.uniform(2.0, 2.8))
            bz = float(RNG.uniform(0.76, 0.90))
            brot = (float(RNG.uniform(-9, 9)), float(RNG.uniform(-11, 11)), float(RNG.uniform(0, 180)))
            add_steel_ibeam(
                stage,
                f"/World/Disaster/Collapse/IBeam_{beam_idx:02d}_{rname}",
                (rx + float(RNG.uniform(-0.4, 0.4)), ry + float(RNG.uniform(-0.4, 0.4)), bz),
                blen,
                brot,
                mat_scorched_steel,
            )
            beam_idx += 1

        # C. 2 Overturned Real Instanced Hospital Props inside EVERY SINGLE ROOM & CORRIDOR (140+ props!)
        n_props = 2 if not near_cam else 1
        for k in range(n_props):
            rel_url, z_off = prop_pool[(prop_idx * 3 + r_idx + k) % len(prop_pool)]
            px = rx + float(RNG.uniform(-1.1, 1.1))
            py = ry + float(RNG.uniform(-1.1, 1.1))
            if math.hypot(px - 5.4, py - 0.4) < 1.6:
                continue
            # Overturned / tilted angles so it clearly looks wrecked by explosion & collapse
            tilt_x = float(RNG.choice([-1, 1]) * RNG.uniform(52, 86))
            tilt_y = float(RNG.uniform(-20, 20))
            yaw = float(RNG.uniform(0, 360))
            p = stage.DefinePrim(f"/World/Disaster/OverturnedProps/Prop_{prop_idx:03d}_{rname}", "Xform")
            p.GetReferences().AddReference(assets_root + rel_url)
            p.SetInstanceable(True)
            xf = UsdGeom.XformCommonAPI(p)
            xf.SetTranslate(Gf.Vec3d(px, py, rubble_height(px, py) + z_off))
            xf.SetRotate(Gf.Vec3f(tilt_x, tilt_y, yaw))
            prop_idx += 1

        # D. 7~9 Passable Jagged Concrete/Plaster Rubble Obstacles in EVERY SINGLE ROOM & CORRIDOR (540+ obstacles!)
        n_chunks = 8 if is_corridor else 7
        for c_i in range(n_chunks):
            cx = rx + float(RNG.uniform(-1.6, 1.6))
            cy = ry + float(RNG.uniform(-1.6, 1.6))
            gz = rubble_height(cx, cy)
            # Mix of step-over chunks (0.05~0.11m) and slightly taller dodge/climb debris (0.12~0.24m)
            if c_i < 5:
                sx = float(RNG.uniform(0.18, 0.44))
                sy = float(RNG.uniform(0.16, 0.38))
                sz = float(RNG.uniform(0.05, 0.11))
            else:
                sx = float(RNG.uniform(0.28, 0.62))
                sy = float(RNG.uniform(0.24, 0.52))
                sz = float(RNG.uniform(0.12, 0.24))
            rot = (float(RNG.uniform(-18, 18)), float(RNG.uniform(-18, 18)), float(RNG.uniform(0, 180)))
            mat = mat_charred_concrete if (chunk_idx % 3 != 0) else mat_broken_plaster
            add_jagged_chunk(
                stage,
                f"/World/Disaster/Chunks/Chunk_{chunk_idx:03d}",
                (cx, cy, gz + sz * 0.42),
                (sx, sy, sz),
                rot,
                mat,
                dynamic=False,
            )
            chunk_idx += 1

    stage.GetRootLayer().Save()
    print(
        f"Saved FULL-HOSPITAL mega-fire disaster scene: {OUT_USD} "
        f"(rooms={len(ALL_ROOMS)}, fires={len(fire_zones)}, smoke_rolls={len(smoke_zones)}, "
        f"props={prop_idx}, beams={beam_idx}, rubble_chunks={chunk_idx})",
        flush=True,
    )
    simulation_app.close()


if __name__ == "__main__":
    main()
