"""Integrate NVIDIA Particles_NVD@10010 (textured 8x8 fire flipbooks + Flow volumetric smoke)
into hospital_fire_disaster.usd for realistic, crisp, non-blurry flames.

Usage:
  ~/isaacsim/python.sh isaacpjt/scripts/integrate_nvd_fire.py
"""

import math
from pathlib import Path

from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": True})

import numpy as np
from PIL import Image
from isaacsim.core.utils.extensions import enable_extension
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdShade

enable_extension("omni.flowusd")
simulation_app.update()

ISAACPJT_DIR = Path(__file__).resolve().parent.parent
NVD_DIR = ISAACPJT_DIR / "assets" / "Particles_NVD@10010"
TEX_SRC_DIR = NVD_DIR / "Assets" / "Particles" / "textures"
TEX_OUT_DIR = NVD_DIR / "textures_colored"
TEX_OUT_DIR.mkdir(parents=True, exist_ok=True)
OUT_FIRE_ASSET_USDA = NVD_DIR / "hospital_nvd_fire.usda"
HOSPITAL_USD = ISAACPJT_DIR / "scenes" / "hospital_fire_disaster.usd"

FLOW_LAYER = 2
RNG = np.random.default_rng(20261215)

# Fire zones: (name, center_xyz, spread_xy, flow_count, card_count, card_w_range, card_h_range)
FIRE_ZONES = [
    ("ReceptionInferno", (1.15, 2.42, 1.18), (0.95, 0.22), 5, 10, (0.65, 1.10), (0.95, 1.55)),
    ("LobbyHearth", (0.65, 1.70, 0.04), (0.55, 0.36), 4, 8, (0.60, 1.00), (0.95, 1.50)),
    ("HallwayFire1", (-2.65, 1.25, 0.04), (0.75, 0.28), 4, 8, (0.65, 1.05), (1.00, 1.60)),
    ("HallwayFire2", (-6.35, 2.50, 0.04), (0.80, 0.30), 4, 8, (0.65, 1.05), (1.00, 1.60)),
    ("HallwayFire3", (-10.80, 1.35, 0.04), (0.75, 0.28), 3, 6, (0.65, 1.05), (0.95, 1.55)),
    ("HallwayFire4", (-15.40, 2.35, 0.04), (0.80, 0.30), 3, 6, (0.65, 1.05), (0.95, 1.55)),
    ("SideRoomFire", (-8.50, 4.80, 0.04), (0.70, 0.38), 3, 6, (0.65, 1.05), (0.95, 1.50)),
]


def colorize_fire_flipbook(src_name: str, dst_name: str) -> Path:
    """Convert NVD grayscale/alpha 8x8 fire flipbook into vivid blackbody-colored RGBA flipbook."""
    src_path = TEX_SRC_DIR / src_name
    dst_path = TEX_OUT_DIR / dst_name
    arr = np.array(Image.open(src_path).convert("RGBA")).astype(np.float32) / 255.0
    rgb_luma = arr[..., :3].mean(axis=-1)
    alpha = arr[..., 3]

    # Combine luminance & alpha for flame heat map [0, 1]
    heat = np.clip(alpha * 0.65 + (rgb_luma * alpha) * 0.55, 0.0, 1.0)
    heat = np.power(heat, 0.78)

    # Blackbody fire color ramp: pure black (0,0,0) outside flame -> crimson -> orange -> gold -> hot core
    r = np.interp(heat, [0.0, 0.06, 0.22, 0.48, 0.76, 1.0], [0.00, 0.00, 0.85, 1.00, 1.00, 1.00])
    g = np.interp(heat, [0.0, 0.06, 0.22, 0.48, 0.76, 1.0], [0.00, 0.00, 0.06, 0.34, 0.76, 0.95])
    b = np.interp(heat, [0.0, 0.06, 0.22, 0.48, 0.76, 1.0], [0.00, 0.00, 0.00, 0.03, 0.14, 0.55])

    # Crisp feathered alpha with hard zero outside flame so zero card borders appear
    out_alpha = np.clip(np.power(alpha, 0.85) * 1.25, 0.0, 1.0)
    out_alpha[alpha < 0.04] = 0.0
    # Premultiply RGB by alpha so transparent texels have zero emissive bleed
    r *= out_alpha
    g *= out_alpha
    b *= out_alpha
    out = np.stack([r, g, b, out_alpha], axis=-1)
    out_u8 = np.clip(out * 255.0, 0, 255).astype(np.uint8)
    Image.fromarray(out_u8).save(dst_path)
    print(f"[TEX] Saved colorized fire flipbook: {dst_path}")
    return dst_path


def create_flipbook_material(stage: Usd.Stage, mat_path: str, tex_rel_path: str, frame_idx: int) -> UsdShade.Material:
    """Create emissive alpha-blended flipbook material for an 8x8 fire sprite sheet."""
    mat = UsdShade.Material.Define(stage, mat_path)
    pbr = UsdShade.Shader.Define(stage, f"{mat_path}/PreviewSurface")
    pbr.CreateIdAttr("UsdPreviewSurface")
    pbr.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(0.0, 0.0, 0.0))
    pbr.CreateInput("useSpecularWorkflow", Sdf.ValueTypeNames.Int).Set(1)
    pbr.CreateInput("specularColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(0.0, 0.0, 0.0))
    pbr.CreateInput("ior", Sdf.ValueTypeNames.Float).Set(1.0)
    pbr.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(1.0)
    pbr.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(0.0)
    pbr.CreateInput("opacityThreshold", Sdf.ValueTypeNames.Float).Set(0.04)

    st_reader = UsdShade.Shader.Define(stage, f"{mat_path}/PrimvarST")
    st_reader.CreateIdAttr("UsdPrimvarReader_float2")
    st_reader.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("st")

    col = frame_idx % 8
    row = (frame_idx // 8) % 8
    xform2d = UsdShade.Shader.Define(stage, f"{mat_path}/FlipbookUV")
    xform2d.CreateIdAttr("UsdTransform2d")
    xform2d.CreateInput("in", Sdf.ValueTypeNames.Float2).ConnectToSource(st_reader.ConnectableAPI(), "result")
    xform2d.CreateInput("scale", Sdf.ValueTypeNames.Float2).Set(Gf.Vec2f(1.0 / 8.0, 1.0 / 8.0))
    xform2d.CreateInput("translation", Sdf.ValueTypeNames.Float2).Set(Gf.Vec2f(col / 8.0, (7 - row) / 8.0))

    tex = UsdShade.Shader.Define(stage, f"{mat_path}/FireTex")
    tex.CreateIdAttr("UsdUVTexture")
    tex.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath(tex_rel_path))
    tex.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(xform2d.ConnectableAPI(), "result")
    tex.CreateInput("wrapS", Sdf.ValueTypeNames.Token).Set("clamp")
    tex.CreateInput("wrapT", Sdf.ValueTypeNames.Token).Set("clamp")
    # Boost emissive brightness so fire glows vividly in dark smoky hospital
    tex.CreateInput("scale", Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(3.2, 2.8, 2.4, 1.0))

    pbr.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(tex.ConnectableAPI(), "rgb")
    pbr.CreateInput("opacity", Sdf.ValueTypeNames.Float).ConnectToSource(tex.ConnectableAPI(), "a")

    mat.CreateSurfaceOutput().ConnectToSource(pbr.ConnectableAPI(), "surface")
    return mat


def add_crossed_flame_card(stage: Usd.Stage, path: str, pos: tuple, width: float, height: float, yaw_deg: float, mat: UsdShade.Material) -> None:
    """Create 2 intersecting vertical quads (X-shape) so the textured flame is 3D from all angles."""
    xf = UsdGeom.Xform.Define(stage, path)
    UsdGeom.XformCommonAPI(xf).SetTranslate(Gf.Vec3d(*pos))
    UsdGeom.XformCommonAPI(xf).SetRotate(Gf.Vec3f(0.0, 0.0, yaw_deg))

    hw = width * 0.5
    for k, ang in enumerate((0.0, 65.0)):
        rad = math.radians(ang)
        c, s = math.cos(rad), math.sin(rad)
        mesh = UsdGeom.Mesh.Define(stage, f"{path}/Card_{k}")
        pts = [
            Gf.Vec3f(-hw * c, -hw * s, 0.0),
            Gf.Vec3f(hw * c, hw * s, 0.0),
            Gf.Vec3f(hw * c, hw * s, height),
            Gf.Vec3f(-hw * c, -hw * s, height),
        ]
        mesh.CreatePointsAttr(pts)
        mesh.CreateFaceVertexCountsAttr([4])
        mesh.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
        mesh.CreateDoubleSidedAttr(True)
        mesh.CreateExtentAttr([Gf.Vec3f(-hw, -hw, 0.0), Gf.Vec3f(hw, hw, height)])
        st = UsdGeom.PrimvarsAPI(mesh).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.faceVarying)
        st.Set([Gf.Vec2f(0.0, 0.0), Gf.Vec2f(1.0, 0.0), Gf.Vec2f(1.0, 1.0), Gf.Vec2f(0.0, 1.0)])
        UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(mat)


def add_smoke_fire_emitter(stage: Usd.Stage, path: str, pos: tuple, radius: float, vel: tuple, layer: int) -> None:
    em = stage.DefinePrim(path, "FlowEmitterSphere")
    em.CreateAttribute("enabled", Sdf.ValueTypeNames.Bool).Set(True)
    em.CreateAttribute("layer", Sdf.ValueTypeNames.Int).Set(layer)
    em.CreateAttribute("position", Sdf.ValueTypeNames.Float3).Set(Gf.Vec3f(*pos))
    em.CreateAttribute("radius", Sdf.ValueTypeNames.Float).Set(float(radius))
    em.CreateAttribute("radiusIsWorldSpace", Sdf.ValueTypeNames.Bool).Set(True)
    em.CreateAttribute("allocationScale", Sdf.ValueTypeNames.Float).Set(1.0)
    em.CreateAttribute("temperature", Sdf.ValueTypeNames.Float).Set(1.9)
    em.CreateAttribute("coupleRateTemperature", Sdf.ValueTypeNames.Float).Set(7.0)
    em.CreateAttribute("fuel", Sdf.ValueTypeNames.Float).Set(0.70)
    em.CreateAttribute("coupleRateFuel", Sdf.ValueTypeNames.Float).Set(2.0)
    em.CreateAttribute("smoke", Sdf.ValueTypeNames.Float).Set(1.30)
    em.CreateAttribute("coupleRateSmoke", Sdf.ValueTypeNames.Float).Set(4.5)
    em.CreateAttribute("velocity", Sdf.ValueTypeNames.Float3).Set(Gf.Vec3f(*vel))
    em.CreateAttribute("coupleRateVelocity", Sdf.ValueTypeNames.Float).Set(2.0)
    em.CreateAttribute("velocityIsWorldSpace", Sdf.ValueTypeNames.Bool).Set(True)


def build_localized_fire_asset() -> None:
    colorize_fire_flipbook("fire_chaos3.png", "fire_chaos3_color.png")
    colorize_fire_flipbook("fire4a_64_BW.png", "fire4a_color.png")

    if OUT_FIRE_ASSET_USDA.exists():
        OUT_FIRE_ASSET_USDA.unlink()
    stage = Usd.Stage.CreateNew(str(OUT_FIRE_ASSET_USDA))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)

    root = UsdGeom.Xform.Define(stage, "/NVD_Fire")
    stage.SetDefaultPrim(root.GetPrim())

    # 8 phase-offset animated fire flipbook materials (alternating fire_chaos3 & fire4a)
    UsdGeom.Scope.Define(stage, "/NVD_Fire/Looks")
    for idx in range(8):
        tex_name = "fire_chaos3_color.png" if idx % 2 == 0 else "fire4a_color.png"
        create_flipbook_material(stage, f"/NVD_Fire/Looks/FireMat_{idx}", f"./textures_colored/{tex_name}", idx * 8)

    # Subtle NVIDIA Flow layer for real 3D billowing black smoke + warm core around the textured flames
    sim = stage.DefinePrim("/NVD_Fire/flowSimulate", "FlowSimulate")
    sim.CreateAttribute("layer", Sdf.ValueTypeNames.Int).Set(FLOW_LAYER)
    sim.CreateAttribute("densityCellSize", Sdf.ValueTypeNames.Float).Set(0.045)
    sim.CreateAttribute("blockMinLifetime", Sdf.ValueTypeNames.UInt).Set(5)
    sim.CreateAttribute("enableLowPrecisionDensity", Sdf.ValueTypeNames.Bool).Set(True)
    sim.CreateAttribute("enableLowPrecisionVelocity", Sdf.ValueTypeNames.Bool).Set(True)
    sim.CreateAttribute("forceSimulate", Sdf.ValueTypeNames.Bool).Set(True)
    sim.CreateAttribute("simulateWhenPaused", Sdf.ValueTypeNames.Bool).Set(True)
    sim.CreateAttribute("physicsCollisionEnabled", Sdf.ValueTypeNames.Bool).Set(False)
    sim.CreateAttribute("stepsPerSecond", Sdf.ValueTypeNames.Float).Set(60.0)
    sim.CreateAttribute("timeScale", Sdf.ValueTypeNames.Float).Set(1.1)
    sim.CreateAttribute("velocitySubSteps", Sdf.ValueTypeNames.UInt).Set(2)
    sim.CreateAttribute("maxStepsPerSimulate", Sdf.ValueTypeNames.UInt).Set(1)

    adv = stage.DefinePrim("/NVD_Fire/flowSimulate/advection", "FlowAdvectionCombustionParams")
    adv.CreateAttribute("enabled", Sdf.ValueTypeNames.Bool).Set(True)
    adv.CreateAttribute("combustionEnabled", Sdf.ValueTypeNames.Bool).Set(True)
    adv.CreateAttribute("downsampleEnabled", Sdf.ValueTypeNames.Bool).Set(True)
    adv.CreateAttribute("gravity", Sdf.ValueTypeNames.Float3).Set(Gf.Vec3f(0.0, 0.0, -5.0))
    adv.CreateAttribute("buoyancyPerTemp", Sdf.ValueTypeNames.Float).Set(6.5)
    adv.CreateAttribute("buoyancyPerSmoke", Sdf.ValueTypeNames.Float).Set(0.45)
    adv.CreateAttribute("buoyancyMaxSmoke", Sdf.ValueTypeNames.Float).Set(1.5)
    adv.CreateAttribute("burnPerTemp", Sdf.ValueTypeNames.Float).Set(4.0)
    adv.CreateAttribute("coolingRate", Sdf.ValueTypeNames.Float).Set(2.8)
    adv.CreateAttribute("divergencePerBurn", Sdf.ValueTypeNames.Float).Set(0.05)
    adv.CreateAttribute("fuelPerBurn", Sdf.ValueTypeNames.Float).Set(0.32)
    adv.CreateAttribute("ignitionTemp", Sdf.ValueTypeNames.Float).Set(0.08)
    adv.CreateAttribute("smokePerBurn", Sdf.ValueTypeNames.Float).Set(15.0)
    adv.CreateAttribute("tempPerBurn", Sdf.ValueTypeNames.Float).Set(4.0)

    for ch_name, damping, fade, blend in (
        ("smoke", 0.06, 0.25, 0.92),
        ("velocity", 0.02, 0.35, 0.50),
        ("divergence", 0.02, 0.35, 0.50),
        ("temperature", 0.0, 0.0, 0.90),
        ("fuel", 0.0, 0.0, 0.90),
        ("burn", 0.0, 0.0, 0.90),
    ):
        ch = stage.DefinePrim(f"/NVD_Fire/flowSimulate/advection/{ch_name}", "FlowAdvectionChannelParams")
        ch.CreateAttribute("damping", Sdf.ValueTypeNames.Float).Set(damping)
        ch.CreateAttribute("fade", Sdf.ValueTypeNames.Float).Set(fade)
        ch.CreateAttribute("secondOrderBlendFactor", Sdf.ValueTypeNames.Float).Set(blend)

    vort = stage.DefinePrim("/NVD_Fire/flowSimulate/vorticity", "FlowVorticityParams")
    vort.CreateAttribute("enabled", Sdf.ValueTypeNames.Bool).Set(True)
    vort.CreateAttribute("forceScale", Sdf.ValueTypeNames.Float).Set(9.0)
    vort.CreateAttribute("velocityMask", Sdf.ValueTypeNames.Float).Set(1.0)
    vort.CreateAttribute("velocityLogScale", Sdf.ValueTypeNames.Float).Set(1.0)

    pres = stage.DefinePrim("/NVD_Fire/flowSimulate/pressure", "FlowPressureParams")
    pres.CreateAttribute("enabled", Sdf.ValueTypeNames.Bool).Set(True)

    # Low flame alpha + strong black smoke so the crisp textured flame cards stay in front!
    off = stage.DefinePrim("/NVD_Fire/flowOffscreen", "FlowOffscreen")
    off.CreateAttribute("layer", Sdf.ValueTypeNames.Int).Set(FLOW_LAYER)
    cmap = stage.DefinePrim("/NVD_Fire/flowOffscreen/colormap", "FlowRayMarchColormapParams")
    cmap.CreateAttribute("colorScale", Sdf.ValueTypeNames.Float).Set(0.85)
    cmap.CreateAttribute("colorScalePoints", Sdf.ValueTypeNames.FloatArray).Set([1.0, 1.0, 1.0, 1.0, 1.0, 1.0])
    cmap.CreateAttribute("resolution", Sdf.ValueTypeNames.UInt).Set(64)
    cmap.CreateAttribute("xPoints", Sdf.ValueTypeNames.FloatArray).Set([0.0, 0.04, 0.25, 0.55, 0.78, 1.0])
    cmap.CreateAttribute("rgbaPoints", Sdf.ValueTypeNames.Float4Array).Set([
        Gf.Vec4f(0.02, 0.02, 0.024, 0.002),
        Gf.Vec4f(0.08, 0.075, 0.075, 0.75),
        Gf.Vec4f(0.035, 0.030, 0.032, 0.88),
        Gf.Vec4f(1.80, 0.16, 0.012, 0.35),
        Gf.Vec4f(6.50, 1.20, 0.050, 0.40),
        Gf.Vec4f(14.0, 4.20, 0.350, 0.40),
    ])

    shad = stage.DefinePrim("/NVD_Fire/flowOffscreen/shadow", "FlowShadowParams")
    shad.CreateAttribute("enabled", Sdf.ValueTypeNames.Bool).Set(True)
    shad.CreateAttribute("attenuation", Sdf.ValueTypeNames.Float).Set(1.9)
    shad.CreateAttribute("coarsePropagate", Sdf.ValueTypeNames.Bool).Set(True)
    shad.CreateAttribute("minIntensity", Sdf.ValueTypeNames.Float).Set(0.10)
    shad.CreateAttribute("numSteps", Sdf.ValueTypeNames.UInt).Set(16)
    shad.CreateAttribute("stepSizeScale", Sdf.ValueTypeNames.Float).Set(0.75)

    rend = stage.DefinePrim("/NVD_Fire/flowRender", "FlowRender")
    rend.CreateAttribute("layer", Sdf.ValueTypeNames.Int).Set(FLOW_LAYER)
    rm = stage.DefinePrim("/NVD_Fire/flowRender/rayMarch", "FlowRayMarchParams")
    rm.CreateAttribute("attenuation", Sdf.ValueTypeNames.Float).Set(1.85)
    rm.CreateAttribute("colorScale", Sdf.ValueTypeNames.Float).Set(0.95)
    rm.CreateAttribute("shadowFactor", Sdf.ValueTypeNames.Float).Set(1.0)
    rm.CreateAttribute("stepSizeScale", Sdf.ValueTypeNames.Float).Set(0.70)

    add_smoke_fire_emitter(stage, "/NVD_Fire/flowEmitterBase", (0.0, 0.0, 0.1), 0.15, (0.0, 0.0, 0.9), FLOW_LAYER)

    stage.GetRootLayer().Save()
    print(f"[NVD_FIRE] Saved textured fire + smoke asset: {OUT_FIRE_ASSET_USDA}")


def integrate_into_hospital() -> None:
    stage = Usd.Stage.Open(str(HOSPITAL_USD))
    if stage is None:
        raise RuntimeError(f"Could not open {HOSPITAL_USD}")

    disaster = stage.GetPrimAtPath("/World/Disaster")
    if not disaster or not disaster.IsValid():
        UsdGeom.Xform.Define(stage, "/World/Disaster")

    nvd_root_path = "/World/Disaster/NVD_ParticlesFire"
    if stage.GetPrimAtPath(nvd_root_path):
        stage.RemovePrim(nvd_root_path)

    nvd_root = UsdGeom.Xform.Define(stage, nvd_root_path)
    nvd_root.GetPrim().GetReferences().AddReference("../assets/Particles_NVD@10010/hospital_nvd_fire.usda")

    mats = [UsdShade.Material(stage.GetPrimAtPath(f"{nvd_root_path}/Looks/FireMat_{i}")) for i in range(8)]

    UsdGeom.Xform.Define(stage, f"{nvd_root_path}/Sites")
    UsdGeom.Xform.Define(stage, f"{nvd_root_path}/FlameCards")
    first_done = False
    total_flow = 0
    total_cards = 0

    for zname, (cx, cy, cz), (sx, sy), flow_cnt, card_cnt, (w0, w1), (h0, h1) in FIRE_ZONES:
        # 1. Volumetric smoke/glow emitters
        for idx in range(flow_cnt):
            px = cx + float(RNG.uniform(-sx, sx))
            py = cy + float(RNG.uniform(-sy, sy))
            pz = cz + float(RNG.uniform(0.04, 0.12))
            rad = float(RNG.uniform(0.13, 0.19))
            vel = (float(RNG.uniform(-0.15, 0.15)), float(RNG.uniform(-0.15, 0.15)), float(RNG.uniform(0.8, 1.2)))
            if not first_done:
                add_smoke_fire_emitter(stage, f"{nvd_root_path}/flowEmitterBase", (px, py, pz), rad, vel, FLOW_LAYER)
                first_done = True
            else:
                add_smoke_fire_emitter(stage, f"{nvd_root_path}/Sites/{zname}_{idx}", (px, py, pz), rad, vel, FLOW_LAYER)
            total_flow += 1

        # 2. High-detail textured 3D crossed flame cards (using fire_chaos3 & fire4a)
        for cidx in range(card_cnt):
            px = cx + float(RNG.uniform(-sx * 0.95, sx * 0.95))
            py = cy + float(RNG.uniform(-sy * 0.95, sy * 0.95))
            pz = cz + float(RNG.uniform(-0.02, 0.04))
            w = float(RNG.uniform(w0, w1))
            h = float(RNG.uniform(h0, h1))
            yaw = float(RNG.uniform(0.0, 180.0))
            mat = mats[(total_cards) % 8]
            add_crossed_flame_card(stage, f"{nvd_root_path}/FlameCards/{zname}_Card_{cidx}", (px, py, pz), w, h, yaw, mat)
            total_cards += 1

    stage.GetRootLayer().Save()
    print(f"[HOSPITAL] Integrated {total_cards} textured 3D flame cards + {total_flow} smoke/glow emitters into {HOSPITAL_USD}")


def main():
    build_localized_fire_asset()
    integrate_into_hospital()
    simulation_app.close()


if __name__ == "__main__":
    main()
