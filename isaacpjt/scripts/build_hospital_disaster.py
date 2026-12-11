"""Build a realistic Fire-Damaged Hospital Disaster USD:
- Preserves the REAL hospital tile floor (NO dirt/sand/gravel carpet!).
- Localized charred wet-ash & shattered-plaster collapse mounds tapering cleanly onto the hospital floor.
- Realistic indoor fire-collapse debris covering the floor (3~10cm height -> treacherous/impassable for
  humans in heavy smoke, yet traversable rough terrain for Unitree Go2):
  * Fallen drop-ceiling acoustic tiles + bent blackened metal T-bar lattice grids
  * Collapsed sheet-metal HVAC ventilation duct segments & tangled ceiling conduit/sprinkler pipes
  * Shattered burned gypsum/drywall chunks & scorched wall plaster heaps (ash/charcoal concrete MDL)
  * Splintered charred wooden door/trim planks & burned debris hearths under active fires
  * Scattered burned cardboard boxes & wall-edge fire-damaged hospital equipment
- 2-Layer 3D Volumetric NVIDIA Flow:
  * Layer 0 (4.2cm voxels): 6 vivid dancing 3D fire plumes with rising black smoke
  * Layer 1 (26cm voxels): Heavy stratified ceiling smoke (Z=1.45~2.95m dense, lower 1.25m clear)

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

RNG = np.random.default_rng(202610)

ALL_ZONES = [
    ("Lobby_WestWait", -4.5, 0.8),
    ("Lobby_Center", 1.8, 2.0),
    ("Lobby_EastEntry", 4.6, -1.2),
    ("Lobby_ReceptionW", -0.6, 4.4),
    ("Lobby_ReceptionE", 4.2, 4.2),
    ("MainHall_1", -2.5, 1.9),
    ("MainHall_2", -6.5, 2.0),
    ("MainHall_3", -11.0, 2.0),
    ("MainHall_4", -15.5, 2.0),
    ("MainHall_5", -20.0, 2.2),
    ("Corr_Central1", -4.8, 5.1),
    ("Corr_Central2", -9.4, 5.1),
    ("Corr_Central3", -14.2, 5.1),
    ("Corr_Central4", -19.2, 5.1),
    ("Corr_Central5", -24.2, 5.1),
    ("Corr_North1", -7.5, 12.4),
    ("Corr_North2", -15.5, 12.4),
    ("Corr_WestConn", -30.5, 10.5),
    ("Room_CS1", -24.8, 8.85), ("Room_CS2", -21.3, 8.85), ("Room_CS3", -17.8, 8.85), ("Room_CS4", -14.3, 8.85),
    ("Room_CS5", -10.8, 8.85), ("Room_CS6", -7.3, 8.85), ("Room_CS7", -3.8, 8.85), ("Room_CS8", -0.3, 8.85),
    ("Room_CN1", -23.5, 15.85), ("Room_CN2", -20.0, 15.85), ("Room_CN3", -16.5, 15.85), ("Room_CN4", -13.0, 15.85),
    ("Room_CN5", -9.5, 15.85), ("Room_CN6", -6.0, 15.85), ("Room_CN7", -2.5, 15.85), ("Room_CN8", 1.0, 15.85),
    ("Corr_WestWing1", -40.3, 11.5), ("Corr_WestWing2", -40.3, 18.0), ("Corr_WestWing3", -40.3, 24.5), ("Corr_WestWing4", -40.3, 31.0),
    ("Room_WW1", -45.2, 10.6), ("Room_WW2", -45.2, 14.3), ("Room_WW3", -45.2, 18.0), ("Room_WW4", -45.2, 21.7),
    ("Room_WW5", -45.2, 25.4), ("Room_WW6", -45.2, 29.1), ("Room_WW7", -45.2, 32.8),
    ("Room_WE1", -35.5, 14.3), ("Room_WE2", -35.5, 18.0), ("Room_WE3", -35.5, 21.7),
    ("Room_WE4", -35.5, 25.4), ("Room_WE5", -35.5, 29.1), ("Room_WE6", -35.5, 32.8),
    ("Room_SE1", 11.1, -2.5), ("Room_SE2", 11.1, 0.7), ("Room_SE3", 11.1, 4.2),
    ("Corr_EastWing1", 19.0, 2.0), ("Corr_EastWing2", 19.0, 10.0), ("Corr_EastWing3", 19.0, 18.0), ("Corr_EastWing4", 19.0, 26.5),
    ("Room_EW1", 14.5, 13.9), ("Room_EW2", 14.5, 17.6), ("Room_EW3", 14.5, 21.3), ("Room_EW4", 14.5, 25.0), ("Room_EW5", 14.5, 28.8),
    ("Room_EE1", 23.6, 5.3), ("Room_EE2", 23.6, 10.3), ("Room_EE3", 23.6, 13.9), ("Room_EE4", 23.6, 17.6),
    ("Room_EE5", 23.6, 21.3), ("Room_EE6", 23.6, 25.0), ("Room_EE7", 23.6, 28.8),
]

# Localized ceiling-collapse & ash pile centers (leaves the real hospital tile floor visible everywhere else!)
COLLAPSE_PILES = [
    # (x, y, radius_x, radius_y, peak_height)
    (0.7, 1.65, 1.5, 1.3, 0.085),     # under LobbyHearth fire
    (-2.6, 1.40, 1.7, 1.4, 0.095),    # under HallwayFire1
    (-6.4, 2.35, 1.8, 1.4, 0.090),    # under HallwayFire2
    (-10.8, 1.55, 1.7, 1.4, 0.095),   # under HallwayFire3
    (-15.5, 2.25, 1.8, 1.5, 0.090),   # under HallwayFire4
    (-5.5, 5.1, 1.9, 1.3, 0.085),     # back corridor
    (-13.5, 5.1, 1.9, 1.3, 0.085),
    (-40.3, 18.0, 1.8, 2.2, 0.090),   # West Wing collapse patch
    (19.0, 14.0, 1.8, 2.2, 0.090),    # East Wing collapse patch
]


def pile_height_at(x: float, y: float) -> float:
    """Height of localized collapsed plaster/ash piles (0.0 on untouched hospital tile floor!)."""
    h = 0.0
    for px, py, rx, ry, amp in COLLAPSE_PILES:
        d2 = ((x - px) / rx) ** 2 + ((y - py) / ry) ** 2
        if d2 < 1.0:
            # Smooth bell tapering cleanly to 0 at boundary (so it merges seamlessly into the hospital tile floor!)
            t = (1.0 - d2) ** 1.6
            h = max(h, amp * t)
    return float(h)


def create_nvidia_mdl_material(
    stage: Usd.Stage,
    mat_path: str,
    mdl_url: str,
    sub_id: str,
    tint: tuple = None,
    uv_scale: tuple = (1.0, 1.0),
) -> UsdShade.Material:
    mat = UsdShade.Material.Define(stage, mat_path)
    shader = UsdShade.Shader.Define(stage, f"{mat_path}/Shader")
    shader.CreateImplementationSourceAttr(UsdShade.Tokens.sourceAsset)
    shader.SetSourceAsset(Sdf.AssetPath(mdl_url), "mdl")
    shader.SetSourceAssetSubIdentifier(sub_id, "mdl")
    if tint is not None:
        shader.CreateInput("diffuse_tint", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*tint))
    if uv_scale != (1.0, 1.0):
        shader.CreateInput("texture_scale", Sdf.ValueTypeNames.Float2).Set(Gf.Vec2f(*uv_scale))
    mat.CreateSurfaceOutput("mdl").ConnectToSource(shader.ConnectableAPI(), "out")
    mat.CreateDisplacementOutput("mdl").ConnectToSource(shader.ConnectableAPI(), "out")
    mat.CreateVolumeOutput("mdl").ConnectToSource(shader.ConnectableAPI(), "out")
    return mat


def create_ember_coal_material(stage: Usd.Stage, mat_path: str) -> UsdShade.Material:
    mat = UsdShade.Material.Define(stage, mat_path)
    pbr = UsdShade.Shader.Define(stage, f"{mat_path}/PreviewSurface")
    pbr.CreateIdAttr("UsdPreviewSurface")
    pbr.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(0.03, 0.015, 0.012))
    pbr.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.95)
    pbr.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(0.0)
    pbr.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(1.6, 0.14, 0.012))
    mat.CreateSurfaceOutput().ConnectToSource(pbr.ConnectableAPI(), "surface")
    return mat


def bind_material(prim: Usd.Prim, mat: UsdShade.Material) -> None:
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(mat)


def add_localized_ash_plaster_pile(
    stage: Usd.Stage,
    path: str,
    cx: float,
    cy: float,
    rx: float,
    ry: float,
    amp: float,
    mat: UsdShade.Material,
    step: float = 0.14,
) -> None:
    """Localized shattered-plaster & charcoal ash heap that feathers cleanly to Z=-0.004 at edges
    so the REAL hospital tile floor remains visible everywhere around it!"""
    xs = np.arange(cx - rx, cx + rx + 1e-4, step)
    ys = np.arange(cy - ry, cy + ry + 1e-4, step)
    nx, ny = len(xs), len(ys)

    points = []
    uvs = []
    for x in xs:
        for y in ys:
            d2 = ((float(x) - cx) / rx) ** 2 + ((float(y) - cy) / ry) ** 2
            if d2 >= 0.98:
                z = -0.005  # tuck cleanly below hospital floor tile edge (zero floating border!)
            else:
                t = (1.0 - d2) ** 1.5
                jagged = 0.016 * math.sin(4.2 * float(x) + 3.1 * float(y)) * math.cos(3.7 * float(y) - 2.5 * float(x))
                noise = float(RNG.uniform(-0.010, 0.014))
                z = max(-0.004, t * (amp + jagged + noise))
            points.append(Gf.Vec3f(float(x), float(y), float(z)))
            uvs.append(Gf.Vec2f(float(x) * 0.75, float(y) * 0.75))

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
    st = UsdGeom.PrimvarsAPI(mesh).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex)
    st.Set(uvs)
    bind_material(mesh.GetPrim(), mat)
    UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
    UsdPhysics.MeshCollisionAPI.Apply(mesh.GetPrim()).CreateApproximationAttr("none")


def add_broken_drywall_chunk(
    stage: Usd.Stage,
    path: str,
    pos: tuple,
    scale: tuple,
    rot: tuple,
    mat: UsdShade.Material,
    collide: bool = True,
) -> None:
    """Sharp fractured gypsum drywall / scorched concrete chunk."""
    sx, sy, sz = scale
    angles = np.linspace(0, 2 * math.pi, 7, endpoint=False)
    pts = []
    uvs = []
    for a in angles:
        r = float(RNG.uniform(0.30, 0.55))
        px, py = math.cos(a) * r * sx, math.sin(a) * r * sy
        pts.append(Gf.Vec3f(px, py, -0.5 * sz))
        uvs.append(Gf.Vec2f(px * 1.4, py * 1.4))
    for a in angles:
        r = float(RNG.uniform(0.24, 0.48))
        px, py = math.cos(a + 0.18) * r * sx, math.sin(a + 0.18) * r * sy
        pts.append(Gf.Vec3f(px, py, 0.5 * sz * float(RNG.uniform(0.7, 1.15))))
        uvs.append(Gf.Vec2f(px * 1.4 + 0.25, py * 1.4 + 0.25))
    n = len(angles)
    pts.append(Gf.Vec3f(0.0, 0.0, -0.5 * sz))
    uvs.append(Gf.Vec2f(0.0, 0.0))
    pts.append(Gf.Vec3f(0.0, 0.0, 0.54 * sz))
    uvs.append(Gf.Vec2f(0.5, 0.5))

    counts = []
    indices = []
    for i in range(n):
        j = (i + 1) % n
        counts.extend([3, 3, 3, 3])
        indices.extend([i, j, n + j, i, n + j, n + i, 2 * n, j, i, 2 * n + 1, n + i, n + j])

    mesh = UsdGeom.Mesh.Define(stage, path)
    mesh.CreatePointsAttr(pts)
    mesh.CreateFaceVertexCountsAttr(counts)
    mesh.CreateFaceVertexIndicesAttr(indices)
    mesh.CreateSubdivisionSchemeAttr("none")
    st = UsdGeom.PrimvarsAPI(mesh).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex)
    st.Set(uvs)
    xf = UsdGeom.XformCommonAPI(mesh)
    xf.SetTranslate(Gf.Vec3d(*pos))
    xf.SetRotate(Gf.Vec3f(*rot))
    bind_material(mesh.GetPrim(), mat)
    if collide:
        UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())


def add_drop_ceiling_grid_collapse(
    stage: Usd.Stage,
    base_path: str,
    pos: tuple,
    rot: tuple,
    mat_tile: UsdShade.Material,
    mat_metal: UsdShade.Material,
    collide: bool = True,
) -> None:
    """Realistic collapsed hospital drop-ceiling section: scorched acoustic tiles + bent aluminum/iron T-bar lattice!"""
    root = UsdGeom.Xform.Define(stage, base_path)
    xf = UsdGeom.XformCommonAPI(root)
    xf.SetTranslate(Gf.Vec3d(*pos))
    xf.SetRotate(Gf.Vec3f(*rot))

    # 2 overlapping broken acoustic ceiling tiles (60cm x 60cm hospital tiles, snapped & scorched!)
    add_broken_drywall_chunk(
        stage, f"{base_path}/TileA", (-0.18, 0.05, 0.015), (0.62, 0.58, 0.024), (2.0, -2.5, 12.0), mat_tile, collide=collide
    )
    add_broken_drywall_chunk(
        stage, f"{base_path}/TileB", (0.28, -0.10, 0.026), (0.55, 0.48, 0.022), (-3.0, 3.0, -24.0), mat_tile, collide=collide
    )
    # Bent drop-ceiling T-bar lattice frame (3 crossed thin metal strips — huge human tripping hazard!
    # Thin bendable aluminum strips are visual-only so they never snag Go2's foot like a rigid wire;
    # the acoustic tiles, drywall slabs, crushed HVAC ducts, charred planks & ash heaps give real PhysX rough terrain!)
    bars = [
        ("MainRail1", (0.0, -0.28, 0.024), (1.35, 0.028, 0.022), (0.0, 4.0, 5.0)),
        ("MainRail2", (0.05, 0.26, 0.032), (1.28, 0.028, 0.022), (2.0, -5.0, -8.0)),
        ("CrossTee1", (-0.25, 0.0, 0.028), (0.026, 0.68, 0.022), (4.0, 0.0, 14.0)),
        ("CrossTee2", (0.32, 0.02, 0.035), (0.026, 0.64, 0.022), (-5.0, 2.0, -10.0)),
    ]
    for bname, bpos, bscl, brot in bars:
        c = UsdGeom.Cube.Define(stage, f"{base_path}/{bname}")
        c.CreateSizeAttr(1.0)
        cxf = UsdGeom.XformCommonAPI(c)
        cxf.SetTranslate(Gf.Vec3d(*bpos))
        cxf.SetRotate(Gf.Vec3f(*brot))
        cxf.SetScale(Gf.Vec3f(*bscl))
        bind_material(c.GetPrim(), mat_metal)


def add_collapsed_hvac_duct(
    stage: Usd.Stage,
    base_path: str,
    pos: tuple,
    rot: tuple,
    mat_duct: UsdShade.Material,
    collide: bool = True,
) -> None:
    """Crushed blackened sheet-metal ceiling ventilation duct fallen onto the hospital floor (~4~5.8cm tall -> Go2 climbs over!)."""
    c = UsdGeom.Cube.Define(stage, base_path)
    c.CreateSizeAttr(1.0)
    xf = UsdGeom.XformCommonAPI(c)
    xf.SetTranslate(Gf.Vec3d(*pos))
    xf.SetRotate(Gf.Vec3f(*rot))
    xf.SetScale(Gf.Vec3f(float(RNG.uniform(0.95, 1.55)), float(RNG.uniform(0.28, 0.42)), float(RNG.uniform(0.038, 0.058))))
    bind_material(c.GetPrim(), mat_duct)
    if collide:
        UsdPhysics.CollisionAPI.Apply(c.GetPrim())


def add_charred_plank(
    stage: Usd.Stage,
    path: str,
    pos: tuple,
    size: tuple,
    rot: tuple,
    mat: UsdShade.Material,
    collide: bool = True,
) -> None:
    c = UsdGeom.Cube.Define(stage, path)
    c.CreateSizeAttr(1.0)
    xf = UsdGeom.XformCommonAPI(c)
    xf.SetTranslate(Gf.Vec3d(*pos))
    xf.SetRotate(Gf.Vec3f(*rot))
    xf.SetScale(Gf.Vec3f(*size))
    bind_material(c.GetPrim(), mat)
    if collide:
        UsdPhysics.CollisionAPI.Apply(c.GetPrim())


def add_tangled_conduit_bundle(
    stage: Usd.Stage,
    base_path: str,
    pos: tuple,
    rot_z: float,
    mat_iron: UsdShade.Material,
    collide: bool = True,
) -> None:
    """Fallen ceiling electrical conduit / sprinkler pipe bundle lying across the hospital tile floor."""
    root = UsdGeom.Xform.Define(stage, base_path)
    xf = UsdGeom.XformCommonAPI(root)
    xf.SetTranslate(Gf.Vec3d(*pos))
    xf.SetRotate(Gf.Vec3f(0.0, 0.0, rot_z))
    for i in range(3):
        cyl = UsdGeom.Cylinder.Define(stage, f"{base_path}/Pipe_{i}")
        cyl.CreateRadiusAttr(0.018 + i * 0.004)
        cyl.CreateHeightAttr(float(RNG.uniform(1.1, 1.8)))
        cyl.CreateAxisAttr("X")
        cxf = UsdGeom.XformCommonAPI(cyl)
        cxf.SetTranslate(Gf.Vec3d(float(RNG.uniform(-0.15, 0.15)), (i - 1) * 0.09, 0.022 + i * 0.008))
        cxf.SetRotate(Gf.Vec3f(0.0, float(RNG.uniform(-3, 3)), float(RNG.uniform(-14, 14))))
        bind_material(cyl.GetPrim(), mat_iron)
        if collide:
            UsdPhysics.CollisionAPI.Apply(cyl.GetPrim())


def add_burning_debris_hearth(
    stage: Usd.Stage,
    base_path: str,
    origin: tuple,
    mat_char_wood: UsdShade.Material,
    mat_ember: UsdShade.Material,
    mat_plaster: UsdShade.Material,
) -> None:
    """Charred ceiling framing, splintered door/wood panels, and deep crimson embers under each fire."""
    ox, oy, oz = origin
    UsdGeom.Xform.Define(stage, base_path)
    for i in range(5):
        ang = i * 38.0 + float(RNG.uniform(-12, 12))
        dx = float(RNG.uniform(-0.18, 0.18))
        dy = float(RNG.uniform(-0.18, 0.18))
        add_charred_plank(
            stage,
            f"{base_path}/BurnedWood_{i}",
            (ox + dx, oy + dy, oz + 0.028 + i * 0.014),
            (float(RNG.uniform(0.50, 0.90)), float(RNG.uniform(0.08, 0.14)), float(RNG.uniform(0.035, 0.060))),
            (float(RNG.uniform(-12, 12)), float(RNG.uniform(-16, 16)), ang),
            mat_char_wood,
            collide=False,
        )
    for j in range(4):
        ex = ox + float(RNG.uniform(-0.24, 0.24))
        ey = oy + float(RNG.uniform(-0.24, 0.24))
        add_broken_drywall_chunk(
            stage,
            f"{base_path}/Coal_{j}",
            (ex, ey, oz + 0.022),
            (float(RNG.uniform(0.09, 0.16)), float(RNG.uniform(0.08, 0.14)), float(RNG.uniform(0.025, 0.045))),
            (0.0, 0.0, float(RNG.uniform(0, 180))),
            mat_ember if j < 3 else mat_plaster,
            collide=False,
        )


def build_realistic_two_layer_flow(stage: Usd.Stage, fire_sites: list, ceiling_smoke_zones: list) -> None:
    """2-Layer 3D Volumetric NVIDIA Flow:
    - Layer 0 (4.2cm voxels): Crisp dancing 3D crimson->orange->gold flames + rising dark smoke.
    - Layer 1 (26cm voxels): Heavy stratified ceiling smoke canopy (Z=1.45~2.95m dense, lower 1.25m clear).
    """
    UsdGeom.Xform.Define(stage, "/World/Disaster/FlowFire")

    # LAYER 0: SHARP 4.2cm REALISTIC LICKING FLAMES + RISING BLACK SMOKE
    sim0 = stage.DefinePrim("/World/Disaster/FlowFire/flowSimulate_Fire", "FlowSimulate")
    sim0.CreateAttribute("layer", Sdf.ValueTypeNames.Int).Set(0)
    sim0.CreateAttribute("densityCellSize", Sdf.ValueTypeNames.Float).Set(0.042)
    sim0.CreateAttribute("blockMinLifetime", Sdf.ValueTypeNames.UInt).Set(5)
    sim0.CreateAttribute("enableLowPrecisionDensity", Sdf.ValueTypeNames.Bool).Set(True)
    sim0.CreateAttribute("enableLowPrecisionVelocity", Sdf.ValueTypeNames.Bool).Set(True)
    sim0.CreateAttribute("maxStepsPerSimulate", Sdf.ValueTypeNames.UInt).Set(1)
    sim0.CreateAttribute("physicsCollisionEnabled", Sdf.ValueTypeNames.Bool).Set(False)
    sim0.CreateAttribute("simulateWhenPaused", Sdf.ValueTypeNames.Bool).Set(True)
    sim0.CreateAttribute("stepsPerSecond", Sdf.ValueTypeNames.Float).Set(60.0)
    sim0.CreateAttribute("timeScale", Sdf.ValueTypeNames.Float).Set(1.0)

    adv0 = stage.DefinePrim("/World/Disaster/FlowFire/flowSimulate_Fire/advection", "FlowAdvectionCombustionParams")
    adv0.CreateAttribute("enabled", Sdf.ValueTypeNames.Bool).Set(True)
    adv0.CreateAttribute("combustionEnabled", Sdf.ValueTypeNames.Bool).Set(True)
    adv0.CreateAttribute("downsampleEnabled", Sdf.ValueTypeNames.Bool).Set(True)
    adv0.CreateAttribute("gravity", Sdf.ValueTypeNames.Float3).Set(Gf.Vec3f(0.0, 0.0, -5.8))
    adv0.CreateAttribute("buoyancyPerTemp", Sdf.ValueTypeNames.Float).Set(6.8)
    adv0.CreateAttribute("buoyancyPerSmoke", Sdf.ValueTypeNames.Float).Set(0.35)
    adv0.CreateAttribute("buoyancyMaxSmoke", Sdf.ValueTypeNames.Float).Set(1.0)
    adv0.CreateAttribute("burnPerTemp", Sdf.ValueTypeNames.Float).Set(4.5)
    adv0.CreateAttribute("coolingRate", Sdf.ValueTypeNames.Float).Set(2.25)
    adv0.CreateAttribute("divergencePerBurn", Sdf.ValueTypeNames.Float).Set(0.02)
    adv0.CreateAttribute("fuelPerBurn", Sdf.ValueTypeNames.Float).Set(0.30)
    adv0.CreateAttribute("ignitionTemp", Sdf.ValueTypeNames.Float).Set(0.08)
    adv0.CreateAttribute("smokePerBurn", Sdf.ValueTypeNames.Float).Set(12.5)
    adv0.CreateAttribute("tempPerBurn", Sdf.ValueTypeNames.Float).Set(4.8)

    ch_s0 = stage.DefinePrim("/World/Disaster/FlowFire/flowSimulate_Fire/advection/smoke", "FlowAdvectionChannelParams")
    ch_s0.CreateAttribute("damping", Sdf.ValueTypeNames.Float).Set(0.06)
    ch_s0.CreateAttribute("fade", Sdf.ValueTypeNames.Float).Set(0.28)
    ch_s0.CreateAttribute("secondOrderBlendFactor", Sdf.ValueTypeNames.Float).Set(0.92)

    ch_v0 = stage.DefinePrim("/World/Disaster/FlowFire/flowSimulate_Fire/advection/velocity", "FlowAdvectionChannelParams")
    ch_v0.CreateAttribute("damping", Sdf.ValueTypeNames.Float).Set(0.02)
    ch_v0.CreateAttribute("fade", Sdf.ValueTypeNames.Float).Set(0.35)

    vort0 = stage.DefinePrim("/World/Disaster/FlowFire/flowSimulate_Fire/vorticity", "FlowVorticityParams")
    vort0.CreateAttribute("enabled", Sdf.ValueTypeNames.Bool).Set(True)
    vort0.CreateAttribute("forceScale", Sdf.ValueTypeNames.Float).Set(8.8)
    vort0.CreateAttribute("velocityMask", Sdf.ValueTypeNames.Float).Set(1.0)
    vort0.CreateAttribute("velocityLogScale", Sdf.ValueTypeNames.Float).Set(1.0)

    pres0 = stage.DefinePrim("/World/Disaster/FlowFire/flowSimulate_Fire/pressure", "FlowPressureParams")
    pres0.CreateAttribute("enabled", Sdf.ValueTypeNames.Bool).Set(True)

    off0 = stage.DefinePrim("/World/Disaster/FlowFire/flowOffscreen_Fire", "FlowOffscreen")
    off0.CreateAttribute("layer", Sdf.ValueTypeNames.Int).Set(0)
    cmap0 = stage.DefinePrim("/World/Disaster/FlowFire/flowOffscreen_Fire/colormap", "FlowRayMarchColormapParams")
    cmap0.CreateAttribute("colorScale", Sdf.ValueTypeNames.Float).Set(1.65)
    cmap0.CreateAttribute("resolution", Sdf.ValueTypeNames.UInt).Set(64)
    cmap0.CreateAttribute("xPoints", Sdf.ValueTypeNames.FloatArray).Set([0.0, 0.04, 0.24, 0.48, 0.74, 1.0])
    cmap0.CreateAttribute("colorScalePoints", Sdf.ValueTypeNames.FloatArray).Set([1.0, 1.0, 1.0, 1.0, 1.0, 1.0])
    cmap0.CreateAttribute("rgbaPoints", Sdf.ValueTypeNames.Float4Array).Set(
        [
            Gf.Vec4f(0.02, 0.02, 0.024, 0.002),
            Gf.Vec4f(0.14, 0.125, 0.120, 0.72),
            Gf.Vec4f(0.065, 0.058, 0.060, 0.88),
            Gf.Vec4f(2.20, 0.22, 0.015, 0.90),
            Gf.Vec4f(9.50, 1.85, 0.070, 0.92),
            Gf.Vec4f(22.0, 7.80, 0.750, 0.88),
        ]
    )
    shad0 = stage.DefinePrim("/World/Disaster/FlowFire/flowOffscreen_Fire/shadow", "FlowShadowParams")
    shad0.CreateAttribute("enabled", Sdf.ValueTypeNames.Bool).Set(True)
    shad0.CreateAttribute("attenuation", Sdf.ValueTypeNames.Float).Set(1.9)

    rend0 = stage.DefinePrim("/World/Disaster/FlowFire/flowRender_Fire", "FlowRender")
    rend0.CreateAttribute("layer", Sdf.ValueTypeNames.Int).Set(0)
    rm0 = stage.DefinePrim("/World/Disaster/FlowFire/flowRender_Fire/rayMarch", "FlowRayMarchParams")
    rm0.CreateAttribute("attenuation", Sdf.ValueTypeNames.Float).Set(2.15)
    rm0.CreateAttribute("colorScale", Sdf.ValueTypeNames.Float).Set(1.05)
    rm0.CreateAttribute("shadowFactor", Sdf.ValueTypeNames.Float).Set(1.0)
    rm0.CreateAttribute("stepSizeScale", Sdf.ValueTypeNames.Float).Set(0.65)

    offsets = [(-0.18, -0.06, 0.0), (0.0, 0.05, 0.03), (0.19, -0.04, 0.0)]
    radii = [0.15, 0.18, 0.14]
    for name, (fx, fy, fz) in fire_sites:
        for k, ((ox, oy, oz), rad) in enumerate(zip(offsets, radii)):
            em = stage.DefinePrim(f"/World/Disaster/FlowFire/Fire_{name}_{k}", "FlowEmitterSphere")
            em.CreateAttribute("layer", Sdf.ValueTypeNames.Int).Set(0)
            em.CreateAttribute("enabled", Sdf.ValueTypeNames.Bool).Set(True)
            em.CreateAttribute("position", Sdf.ValueTypeNames.Float3).Set(Gf.Vec3f(fx + ox, fy + oy, fz + oz))
            em.CreateAttribute("radius", Sdf.ValueTypeNames.Float).Set(rad)
            em.CreateAttribute("radiusIsWorldSpace", Sdf.ValueTypeNames.Bool).Set(True)
            em.CreateAttribute("allocationScale", Sdf.ValueTypeNames.Float).Set(1.0)
            em.CreateAttribute("temperature", Sdf.ValueTypeNames.Float).Set(2.1)
            em.CreateAttribute("coupleRateTemperature", Sdf.ValueTypeNames.Float).Set(9.0)
            em.CreateAttribute("fuel", Sdf.ValueTypeNames.Float).Set(0.82)
            em.CreateAttribute("coupleRateFuel", Sdf.ValueTypeNames.Float).Set(2.2)
            em.CreateAttribute("smoke", Sdf.ValueTypeNames.Float).Set(0.95)
            em.CreateAttribute("coupleRateSmoke", Sdf.ValueTypeNames.Float).Set(3.2)
            em.CreateAttribute("velocity", Sdf.ValueTypeNames.Float3).Set(Gf.Vec3f(0.0, 0.0, 0.85))
            em.CreateAttribute("coupleRateVelocity", Sdf.ValueTypeNames.Float).Set(2.0)
            em.CreateAttribute("velocityIsWorldSpace", Sdf.ValueTypeNames.Bool).Set(True)

    # LAYER 1: HEAVY STRATIFIED 3D VOLUMETRIC CEILING SMOKE CANOPY
    sim1 = stage.DefinePrim("/World/Disaster/FlowFire/flowSimulate_CeilingSmoke", "FlowSimulate")
    sim1.CreateAttribute("layer", Sdf.ValueTypeNames.Int).Set(1)
    sim1.CreateAttribute("densityCellSize", Sdf.ValueTypeNames.Float).Set(0.26)
    sim1.CreateAttribute("blockMinLifetime", Sdf.ValueTypeNames.UInt).Set(6)
    sim1.CreateAttribute("enableLowPrecisionDensity", Sdf.ValueTypeNames.Bool).Set(True)
    sim1.CreateAttribute("enableLowPrecisionVelocity", Sdf.ValueTypeNames.Bool).Set(True)
    sim1.CreateAttribute("maxStepsPerSimulate", Sdf.ValueTypeNames.UInt).Set(1)
    sim1.CreateAttribute("physicsCollisionEnabled", Sdf.ValueTypeNames.Bool).Set(False)
    sim1.CreateAttribute("simulateWhenPaused", Sdf.ValueTypeNames.Bool).Set(True)
    sim1.CreateAttribute("stepsPerSecond", Sdf.ValueTypeNames.Float).Set(60.0)
    sim1.CreateAttribute("timeScale", Sdf.ValueTypeNames.Float).Set(0.85)

    adv1 = stage.DefinePrim("/World/Disaster/FlowFire/flowSimulate_CeilingSmoke/advection", "FlowAdvectionCombustionParams")
    adv1.CreateAttribute("enabled", Sdf.ValueTypeNames.Bool).Set(True)
    adv1.CreateAttribute("combustionEnabled", Sdf.ValueTypeNames.Bool).Set(False)
    adv1.CreateAttribute("downsampleEnabled", Sdf.ValueTypeNames.Bool).Set(True)
    adv1.CreateAttribute("gravity", Sdf.ValueTypeNames.Float3).Set(Gf.Vec3f(0.0, 0.0, -0.35))
    adv1.CreateAttribute("buoyancyPerTemp", Sdf.ValueTypeNames.Float).Set(0.0)
    adv1.CreateAttribute("buoyancyPerSmoke", Sdf.ValueTypeNames.Float).Set(0.08)

    ch_s1 = stage.DefinePrim("/World/Disaster/FlowFire/flowSimulate_CeilingSmoke/advection/smoke", "FlowAdvectionChannelParams")
    ch_s1.CreateAttribute("damping", Sdf.ValueTypeNames.Float).Set(0.06)
    ch_s1.CreateAttribute("fade", Sdf.ValueTypeNames.Float).Set(0.14)

    ch_v1 = stage.DefinePrim("/World/Disaster/FlowFire/flowSimulate_CeilingSmoke/advection/velocity", "FlowAdvectionChannelParams")
    ch_v1.CreateAttribute("damping", Sdf.ValueTypeNames.Float).Set(0.08)
    ch_v1.CreateAttribute("fade", Sdf.ValueTypeNames.Float).Set(0.35)

    vort1 = stage.DefinePrim("/World/Disaster/FlowFire/flowSimulate_CeilingSmoke/vorticity", "FlowVorticityParams")
    vort1.CreateAttribute("enabled", Sdf.ValueTypeNames.Bool).Set(True)
    vort1.CreateAttribute("forceScale", Sdf.ValueTypeNames.Float).Set(5.6)
    vort1.CreateAttribute("velocityMask", Sdf.ValueTypeNames.Float).Set(1.0)

    pres1 = stage.DefinePrim("/World/Disaster/FlowFire/flowSimulate_CeilingSmoke/pressure", "FlowPressureParams")
    pres1.CreateAttribute("enabled", Sdf.ValueTypeNames.Bool).Set(True)

    off1 = stage.DefinePrim("/World/Disaster/FlowFire/flowOffscreen_CeilingSmoke", "FlowOffscreen")
    off1.CreateAttribute("layer", Sdf.ValueTypeNames.Int).Set(1)
    cmap1 = stage.DefinePrim("/World/Disaster/FlowFire/flowOffscreen_CeilingSmoke/colormap", "FlowRayMarchColormapParams")
    cmap1.CreateAttribute("colorScale", Sdf.ValueTypeNames.Float).Set(2.6)
    cmap1.CreateAttribute("resolution", Sdf.ValueTypeNames.UInt).Set(32)
    cmap1.CreateAttribute("xPoints", Sdf.ValueTypeNames.FloatArray).Set([0.0, 0.05, 0.22, 0.55, 1.0])
    cmap1.CreateAttribute("colorScalePoints", Sdf.ValueTypeNames.FloatArray).Set([1.0, 1.0, 1.0, 1.0, 1.0])
    cmap1.CreateAttribute("rgbaPoints", Sdf.ValueTypeNames.Float4Array).Set(
        [
            Gf.Vec4f(0.28, 0.24, 0.22, 0.0),
            Gf.Vec4f(0.34, 0.29, 0.27, 0.58),
            Gf.Vec4f(0.20, 0.18, 0.18, 0.86),
            Gf.Vec4f(0.10, 0.095, 0.10, 0.94),
            Gf.Vec4f(0.04, 0.04, 0.045, 0.98),
        ]
    )
    shad1 = stage.DefinePrim("/World/Disaster/FlowFire/flowOffscreen_CeilingSmoke/shadow", "FlowShadowParams")
    shad1.CreateAttribute("enabled", Sdf.ValueTypeNames.Bool).Set(True)
    shad1.CreateAttribute("attenuation", Sdf.ValueTypeNames.Float).Set(2.4)
    shad1.CreateAttribute("lightDirection", Sdf.ValueTypeNames.Float3).Set(Gf.Vec3f(0.2, 0.1, -1.0))

    rend1 = stage.DefinePrim("/World/Disaster/FlowFire/flowRender_CeilingSmoke", "FlowRender")
    rend1.CreateAttribute("layer", Sdf.ValueTypeNames.Int).Set(1)
    rm1 = stage.DefinePrim("/World/Disaster/FlowFire/flowRender_CeilingSmoke/rayMarch", "FlowRayMarchParams")
    rm1.CreateAttribute("attenuation", Sdf.ValueTypeNames.Float).Set(5.2)
    rm1.CreateAttribute("colorScale", Sdf.ValueTypeNames.Float).Set(1.8)
    rm1.CreateAttribute("shadowFactor", Sdf.ValueTypeNames.Float).Set(1.0)
    rm1.CreateAttribute("stepSizeScale", Sdf.ValueTypeNames.Float).Set(0.75)

    for name, (sx, sy, sz), (hx, hy, hz), vel in ceiling_smoke_zones:
        em = stage.DefinePrim(f"/World/Disaster/FlowFire/CeilingSmoke_{name}", "FlowEmitterBox")
        em.CreateAttribute("layer", Sdf.ValueTypeNames.Int).Set(1)
        em.CreateAttribute("enabled", Sdf.ValueTypeNames.Bool).Set(True)
        em.CreateAttribute("position", Sdf.ValueTypeNames.Float3).Set(Gf.Vec3f(sx, sy, sz))
        em.CreateAttribute("halfSize", Sdf.ValueTypeNames.Float3).Set(Gf.Vec3f(hx, hy, hz))
        em.CreateAttribute("allocationScale", Sdf.ValueTypeNames.Float).Set(1.0)
        em.CreateAttribute("temperature", Sdf.ValueTypeNames.Float).Set(0.0)
        em.CreateAttribute("coupleRateTemperature", Sdf.ValueTypeNames.Float).Set(0.0)
        em.CreateAttribute("fuel", Sdf.ValueTypeNames.Float).Set(0.0)
        em.CreateAttribute("coupleRateFuel", Sdf.ValueTypeNames.Float).Set(0.0)
        em.CreateAttribute("smoke", Sdf.ValueTypeNames.Float).Set(1.75)
        em.CreateAttribute("coupleRateSmoke", Sdf.ValueTypeNames.Float).Set(6.0)
        em.CreateAttribute("velocity", Sdf.ValueTypeNames.Float3).Set(Gf.Vec3f(*vel))
        em.CreateAttribute("coupleRateVelocity", Sdf.ValueTypeNames.Float).Set(2.0)
        em.CreateAttribute("velocityIsWorldSpace", Sdf.ValueTypeNames.Bool).Set(True)


def main():
    assets_root = get_assets_root_path()
    hospital_url = assets_root + "/Isaac/Environments/Hospital/hospital.usd"
    mdl_base = assets_root + "/NVIDIA/Materials/Base/"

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
            "rtx:fog:fogColor": Gf.Vec3d(0.04, 0.035, 0.035),
            "rtx:fog:fogColorIntensity": 0.80,
            "rtx:fog:fogStartDist": 12.0,
            "rtx:fog:fogEndDist": 45.0,
            "rtx:fog:fogDistanceDensity": 0.35,
            "rtx:fog:fogStartHeight": 0.0,
            "rtx:fog:fogHeightDensity": 0.0,
            "rtx:fog:fogHeightFalloff": 1.0,
        }
    }

    world = UsdGeom.Xform.Define(stage, "/World")
    stage.SetDefaultPrim(world.GetPrim())

    # 1. Original NVIDIA Hospital (keeping its REAL indoor hospital tile floor!)
    hosp_prim = stage.DefinePrim("/World/Hospital", "Xform")
    hosp_prim.GetReferences().AddReference(hospital_url)

    dome_over = stage.OverridePrim("/World/Hospital/DomeLight")
    dome_light = UsdLux.DomeLight(dome_over)
    dome_light.CreateIntensityAttr(36.0)
    dome_light.CreateColorAttr(Gf.Vec3f(0.28, 0.26, 0.25))

    # ==================== INDOOR FIRE-DAMAGE MDL MATERIALS (NO SAND/DIRT/GRAVEL!) ====================
    UsdGeom.Scope.Define(stage, "/World/Disaster/Materials")
    # Dark wet-ash / soot concrete for localized ceiling-collapse heaps (cool charcoal-gray, NOT brown dirt!)
    mat_charred_ash = create_nvidia_mdl_material(
        stage, "/World/Disaster/Materials/CharredAshConcrete", mdl_base + "Masonry/Concrete_Rough.mdl", "Concrete_Rough",
        tint=(0.14, 0.14, 0.15), uv_scale=(1.6, 1.6),
    )
    # Scorched off-white/gray hospital ceiling acoustic tile & broken drywall plaster
    mat_ceiling_tile = create_nvidia_mdl_material(
        stage, "/World/Disaster/Materials/ScorchedCeilingTile", mdl_base + "Masonry/Stucco.mdl", "Stucco",
        tint=(0.38, 0.36, 0.34),
    )
    # Fractured dark concrete / masonry chunks
    mat_concrete = create_nvidia_mdl_material(
        stage, "/World/Disaster/Materials/BrokenConcrete", mdl_base + "Masonry/Concrete_Rough.mdl", "Concrete_Rough",
        tint=(0.32, 0.31, 0.31),
    )
    # Blackened/scorched aluminum/iron for drop-ceiling T-bar grids, conduit pipes, and HVAC ducts
    mat_scorched_metal = create_nvidia_mdl_material(
        stage, "/World/Disaster/Materials/ScorchedMetal", mdl_base + "Metals/Iron.mdl", "Iron",
        tint=(0.24, 0.24, 0.26),
    )
    # Burned galvanized sheet-metal HVAC duct
    mat_hvac_duct = create_nvidia_mdl_material(
        stage, "/World/Disaster/Materials/BurnedDuct", mdl_base + "Metals/Aluminum_Anodized.mdl", "Aluminum_Anodized",
        tint=(0.34, 0.33, 0.33),
    )
    # Charred wooden door/cabinet/trim planks
    mat_char_wood = create_nvidia_mdl_material(
        stage, "/World/Disaster/Materials/CharredWood", mdl_base + "Wood/Timber.mdl", "Timber",
        tint=(0.18, 0.14, 0.12),
    )
    mat_ember = create_ember_coal_material(stage, "/World/Disaster/Materials/DeepEmberCoal")

    # ==================== 1. SHARP 4.2cm 3D FLOW FIRES + HEAVY STRATIFIED CEILING SMOKE ====================
    fire_sites = [
        ("LobbyHearth", (0.7, 1.65, 0.14)),
        ("ReceptionTop", (1.2, 2.35, 1.38)),
        ("HallwayFire1", (-2.6, 1.25, 0.14)),
        ("HallwayFire2", (-6.4, 2.45, 0.14)),
        ("HallwayFire3", (-10.8, 1.35, 0.14)),
        ("HallwayFire4", (-15.5, 2.35, 0.14)),
    ]

    ceiling_smoke_zones = [
        ("Lobby", (1.2, 1.8, 2.32), (6.5, 3.8, 0.58), (-0.50, 0.14, -0.26)),
        ("MainHall1", (-8.5, 2.0, 2.32), (7.8, 2.8, 0.58), (0.42, -0.06, -0.26)),
        ("MainHall2", (-19.0, 2.8, 2.32), (7.5, 3.0, 0.58), (0.35, 0.06, -0.26)),
        ("CentralRooms", (-12.0, 11.0, 2.35), (12.0, 5.5, 0.55), (0.28, -0.05, -0.22)),
        ("WestWing", (-40.3, 21.0, 2.35), (6.5, 11.5, 0.55), (0.18, 0.28, -0.22)),
        ("EastWing", (18.5, 14.5, 2.35), (6.5, 13.0, 0.55), (-0.18, 0.28, -0.22)),
    ]
    build_realistic_two_layer_flow(stage, fire_sites, ceiling_smoke_zones)

    # ==================== 2. CHARRED DEBRIS HEARTHS + POINT FIRELIGHTS ====================
    UsdGeom.Xform.Define(stage, "/World/Disaster/Lights")
    UsdGeom.Xform.Define(stage, "/World/Disaster/FireHearths")

    for fname, (fx, fy, fz) in fire_sites:
        add_burning_debris_hearth(
            stage, f"/World/Disaster/FireHearths/{fname}", (fx, fy, fz - 0.04), mat_char_wood, mat_ember, mat_ceiling_tile
        )
        sl = UsdLux.SphereLight.Define(stage, f"/World/Disaster/Lights/FireLight_{fname}")
        sl.CreateIntensityAttr(420000.0)
        sl.CreateRadiusAttr(0.05)
        sl.CreateTreatAsPointAttr(True)
        sl.CreateColorAttr(Gf.Vec3f(1.0, 0.36, 0.06))
        UsdGeom.XformCommonAPI(sl).SetTranslate(Gf.Vec3d(fx, fy, fz + 0.65))

    wing_fire_lights = [
        ("LobbyFillWarm", (2.8, 1.5, 1.55), 320000.0, (1.0, 0.56, 0.24)),
        ("CorrFillWarm1", (-4.5, 2.2, 1.55), 260000.0, (1.0, 0.45, 0.14)),
        ("CorrFillWarm2", (-11.5, 2.2, 1.55), 260000.0, (1.0, 0.45, 0.14)),
        ("WestWing1", (-40.3, 14.0, 1.2), 320000.0, (1.0, 0.36, 0.06)),
        ("WestWing2", (-40.3, 24.0, 1.2), 320000.0, (1.0, 0.36, 0.06)),
        ("EastWing1", (19.0, 8.0, 1.2), 320000.0, (1.0, 0.36, 0.06)),
        ("EastWing2", (19.0, 20.0, 1.2), 320000.0, (1.0, 0.36, 0.06)),
    ]
    for wname, wpos, winten, wcol in wing_fire_lights:
        sl = UsdLux.SphereLight.Define(stage, f"/World/Disaster/Lights/FireLight_{wname}")
        sl.CreateIntensityAttr(winten)
        sl.CreateRadiusAttr(0.05)
        sl.CreateTreatAsPointAttr(True)
        sl.CreateColorAttr(Gf.Vec3f(*wcol))
        UsdGeom.XformCommonAPI(sl).SetTranslate(Gf.Vec3d(*wpos))

    emergency_beacons = [
        ("EmergencyRed_Lobby", (1.2, 0.5, 1.55), 85000.0),
        ("EmergencyRed_MainHall1", (-4.8, 2.1, 1.55), 85000.0),
        ("EmergencyRed_MainHall2", (-13.5, 2.1, 1.55), 85000.0),
        ("EmergencyRed_WestWing", (-40.3, 18.0, 1.55), 85000.0),
        ("EmergencyRed_EastWing", (19.0, 14.0, 1.55), 85000.0),
    ]
    for bname, bpos, binten in emergency_beacons:
        rl = UsdLux.SphereLight.Define(stage, f"/World/Disaster/Lights/{bname}")
        rl.CreateIntensityAttr(binten)
        rl.CreateRadiusAttr(0.04)
        rl.CreateTreatAsPointAttr(True)
        rl.CreateColorAttr(Gf.Vec3f(1.0, 0.03, 0.01))
        UsdGeom.XformCommonAPI(rl).SetTranslate(Gf.Vec3d(*bpos))

    # ==================== 3. LOCALIZED CHARRED ASH & SHATTERED PLASTER COLLAPSE PILES ====================
    # Leaves the REAL hospital tile floor clearly visible everywhere between fire/collapse heaps!
    UsdGeom.Xform.Define(stage, "/World/Disaster/AshCollapsePiles")
    for idx, (px, py, rx, ry, amp) in enumerate(COLLAPSE_PILES):
        add_localized_ash_plaster_pile(
            stage,
            f"/World/Disaster/AshCollapsePiles/AshPile_{idx:02d}",
            px,
            py,
            rx,
            ry,
            amp,
            mat_charred_ash,
            step=0.14,
        )

    # ==================== 4. REALISTIC INDOOR HOSPITAL FIRE-COLLAPSE FLOOR DEBRIS ====================
    # Fallen drop-ceiling acoustic tiles + bent T-bar lattices, crushed sheet-metal HVAC ducts,
    # tangled electrical conduit/sprinkler pipes, shattered drywall heaps, charred door/trim planks!
    # Treacherous for humans to walk through in smoke, 100% passable rough terrain for Go2!
    UsdGeom.Xform.Define(stage, "/World/Disaster/CeilingCollapse")
    UsdGeom.Xform.Define(stage, "/World/Disaster/HospitalFireDebris")

    debris_idx = 0
    for z_idx, (zname, zx, zy) in enumerate(ALL_ZONES):
        is_primary = (-21.0 <= zx <= 5.5 and -1.0 <= zy <= 5.5)
        is_hall = zname.startswith("MainHall_") or zname.startswith("Corr_") or zname.startswith("Lobby_")

        # A. Sagging burnt drop-ceiling grid panel hanging overhead from ceiling smoke (Z=1.85~2.35m)
        if z_idx % 2 == 0:
            add_drop_ceiling_grid_collapse(
                stage,
                f"/World/Disaster/CeilingCollapse/HangingGrid_{zname}",
                (zx + float(RNG.uniform(-0.8, 0.8)), zy + float(RNG.uniform(-0.8, 0.8)), float(RNG.uniform(1.85, 2.35))),
                (float(RNG.uniform(-38, 38)), float(RNG.uniform(-28, 28)), float(RNG.uniform(0, 180))),
                mat_ceiling_tile,
                mat_scorched_metal,
                collide=False,
            )

        # B. Dense indoor fire-collapse debris on the REAL hospital floor (3~9.5cm height -> Go2 rough terrain!)
        n_items = 12 if is_primary else (6 if is_hall else 4)
        for p_i in range(n_items):
            cx = zx + float(RNG.uniform(-1.6, 1.6))
            cy = zy + float(RNG.uniform(-1.3, 1.3))
            if math.hypot(cx - 3.5, cy - 1.4) < 1.15:
                continue
            gz = pile_height_at(cx, cy)

            kind = p_i % 5
            if kind == 0:
                # Collapsed drop-ceiling tile + bent metal T-bar lattice flat on the hospital floor!
                add_drop_ceiling_grid_collapse(
                    stage,
                    f"/World/Disaster/HospitalFireDebris/FallenCeilingGrid_{debris_idx:03d}",
                    (cx, cy, gz + 0.008),
                    (float(RNG.uniform(-5, 5)), float(RNG.uniform(-5, 5)), float(RNG.uniform(0, 180))),
                    mat_ceiling_tile,
                    mat_scorched_metal,
                    collide=True,
                )
            elif kind == 1:
                # Tangled fallen ceiling electrical conduit / sprinkler pipe bundle (visual tripping hazard; no foot-wedging gap)
                add_tangled_conduit_bundle(
                    stage,
                    f"/World/Disaster/HospitalFireDebris/ConduitBundle_{debris_idx:03d}",
                    (cx, cy, gz),
                    float(RNG.uniform(0, 180)),
                    mat_scorched_metal,
                    collide=False,
                )
            elif kind == 2:
                # Shattered drywall & scorched concrete/plaster chunks (2.8~5.4cm -> real rough terrain for Go2!)
                add_broken_drywall_chunk(
                    stage,
                    f"/World/Disaster/HospitalFireDebris/DrywallChunk_{debris_idx:03d}",
                    (cx, cy, gz + 0.020),
                    (float(RNG.uniform(0.24, 0.58)), float(RNG.uniform(0.20, 0.46)), float(RNG.uniform(0.028, 0.054))),
                    (float(RNG.uniform(-8, 8)), float(RNG.uniform(-8, 8)), float(RNG.uniform(0, 180))),
                    mat_ceiling_tile if (debris_idx % 2 == 0) else mat_concrete,
                    collide=True,
                )
            elif kind == 3 and (is_primary or p_i == 3):
                # Crushed fallen sheet-metal HVAC ventilation duct segment (~4~5.8cm tall)
                add_collapsed_hvac_duct(
                    stage,
                    f"/World/Disaster/HospitalFireDebris/HVACDuct_{debris_idx:03d}",
                    (cx, cy, gz + 0.024),
                    (float(RNG.uniform(-3, 3)), float(RNG.uniform(-3, 3)), float(RNG.uniform(0, 180))),
                    mat_hvac_duct,
                    collide=True,
                )
            else:
                # Splintered charred wooden door/trim plank (3~5cm thick)
                add_charred_plank(
                    stage,
                    f"/World/Disaster/HospitalFireDebris/CharTrim_{debris_idx:03d}",
                    (cx, cy, gz + 0.022),
                    (float(RNG.uniform(0.55, 1.25)), float(RNG.uniform(0.08, 0.16)), float(RNG.uniform(0.028, 0.048))),
                    (float(RNG.uniform(-5, 5)), float(RNG.uniform(-6, 6)), float(RNG.uniform(0, 180))),
                    mat_char_wood,
                    collide=True,
                )
            debris_idx += 1

    # ==================== 5. EVACUATION / FIRE-DAMAGED HOSPITAL ITEMS ALONG EDGES ====================
    UsdGeom.Xform.Define(stage, "/World/Disaster/EdgeProps")
    edge_props = [
        ("SpilledBox_Lobby1", "/Isaac/Environments/Simple_Warehouse/Props/SM_CardBoxA_01.usd", (-1.1, 0.15, 0.16), (18.0, -10.0, 28.0)),
        ("SpilledBox_Hall1", "/Isaac/Environments/Simple_Warehouse/Props/SM_CardBoxA_01.usd", (-4.8, 3.05, 0.16), (-14.0, 12.0, -35.0)),
        ("FallenChair_Hall2", "/Isaac/Environments/Hospital/Props/SM_Chair_01a.usd", (-8.5, 0.55, 0.24), (80.0, -12.0, 55.0)),
        ("BurnedCart_CorrEdge1", "/Isaac/Environments/Hospital/Props/SM_SupplyCart_01e.usd", (-6.2, 6.2, 0.36), (14.0, 8.0, 15.0)),
        ("BurnedWheelchair_CorrEdge2", "/Isaac/Environments/Hospital/Props/SM_WheelChair_01a.usd", (-11.0, 3.8, 0.28), (62.0, -10.0, -40.0)),
        ("BurnedCart_WestWing", "/Isaac/Environments/Hospital/Props/SM_SupplyCart_02a.usd", (-41.5, 16.5, 0.35), (20.0, -8.0, 80.0)),
        ("BurnedWheelchair_EastWing", "/Isaac/Environments/Hospital/Props/SM_WheelChair_01a.usd", (20.2, 12.5, 0.28), (68.0, 12.0, -25.0)),
    ]
    for pname, rel_url, (px, py, pz), rot in edge_props:
        p = stage.DefinePrim(f"/World/Disaster/EdgeProps/{pname}", "Xform")
        p.GetReferences().AddReference(assets_root + rel_url)
        p.SetInstanceable(True)
        xf = UsdGeom.XformCommonAPI(p)
        xf.SetTranslate(Gf.Vec3d(px, py, pile_height_at(px, py) + pz))
        xf.SetRotate(Gf.Vec3f(*rot))

    stage.GetRootLayer().Save()
    print(
        f"Saved Realistic Hospital-Tile Fire-Collapse USD (NO dirt/sand!): {OUT_USD} "
        f"(zones={len(ALL_ZONES)}, ash_piles={len(COLLAPSE_PILES)}, fire_debris={debris_idx})",
        flush=True,
    )
    simulation_app.close()


if __name__ == "__main__":
    main()
