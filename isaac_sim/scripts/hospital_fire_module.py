"""Modular Level 3 Volumetric Fire controller for ARES Hospital Disaster (Isaac Sim 5.1).

Uses NVIDIA Omniverse Flow (omni.flowusd) official Fire preset parameters adapted to Z-up meters,
driven by isaac_sim/config/hospital_fire_config.json. Pure 3D volumetric fire & smoke (no 2D cards/MP4).
"""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any

import carb.settings
from isaacsim.core.utils.extensions import enable_extension
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux

DEFAULT_CONFIG_PATH = Path(__file__).resolve().parent.parent / "config" / "hospital_fire_config.json"
FIRE_ROOT_PATH = "/World/Disaster/Level3FlowFire"


def load_fire_config(config_path: str | Path | None = None) -> dict[str, Any]:
    path = Path(config_path) if config_path else DEFAULT_CONFIG_PATH
    with open(path, "r", encoding="utf-8") as f:
        return json.load(f)


def apply_flow_rtx_settings(config: dict[str, Any]) -> None:
    """Configure RTX Flow & atmospheric fog settings according to fire config."""
    settings = carb.settings.get_settings()
    enabled = bool(config.get("enabled", True))
    flow_cfg = config.get("flow", {})
    light_cfg = config.get("lighting", {})

    settings.set("/rtx/flow/enabled", enabled)
    settings.set("/rtx/flow/pathTracingEnabled", enabled)
    settings.set("/rtx/flow/rayTracedReflectionsEnabled", enabled)
    settings.set("/rtx/flow/rayTracedTranslucencyEnabled", enabled)
    settings.set("/rtx/flow/rayTracedShadowsEnabled", enabled)
    settings.set("/rtx/flow/maxBlocks", int(flow_cfg.get("max_blocks", 8192)))

    if enabled and light_cfg.get("enable_fog", True):
        settings.set("/rtx/fog/enabled", True)
        settings.set("/rtx/fog/fogZup/enabled", True)
        settings.set_float_array("/rtx/fog/fogColor", list(light_cfg.get("fog_color", [0.035, 0.030, 0.028])))
        settings.set("/rtx/fog/fogColorIntensity", 0.85)
        settings.set("/rtx/fog/fogStartDist", 8.0)
        settings.set("/rtx/fog/fogEndDist", 40.0)
        settings.set("/rtx/fog/fogDistanceDensity", float(light_cfg.get("fog_distance_density", 0.32)))


def dim_hospital_ceiling_lights(stage: Usd.Stage, scale: float = 0.04) -> int:
    """Dim bright original hospital ceiling lights so firelight & smoke contrast realistically."""
    dimmed = 0
    for prim in stage.Traverse():
        pstr = str(prim.GetPath())
        if not pstr.startswith("/World/Hospital/"):
            continue
        pname = prim.GetName().lower()
        if "geo_m_light" in pname or "light_test" in pname:
            UsdGeom.Imageable(prim).MakeInvisible()
            dimmed += 1
        elif prim.IsA(UsdLux.LightAPI) or "Light" in prim.GetTypeName():
            inten = prim.GetAttribute("inputs:intensity") or prim.GetAttribute("intensity")
            if inten and inten.IsValid():
                val = inten.Get()
                if isinstance(val, (int, float)) and val > 15.0:
                    inten.Set(float(val) * float(scale))
                    dimmed += 1
    return dimmed


def _remove_if_exists(stage: Usd.Stage, prim_path: str) -> None:
    prim = stage.GetPrimAtPath(prim_path)
    if prim and prim.IsValid():
        stage.RemovePrim(prim_path)


def _create_flow_pipeline(stage: Usd.Stage, root_path: str, flow_cfg: dict[str, Any]) -> None:
    """Build NVIDIA Flow Simulate + Offscreen + Render prims based on official Fire.usda preset."""
    layer = int(flow_cfg.get("layer", 2))

    sim = stage.DefinePrim(f"{root_path}/flowSimulate", "FlowSimulate")
    sim.CreateAttribute("layer", Sdf.ValueTypeNames.Int).Set(layer)
    sim.CreateAttribute("densityCellSize", Sdf.ValueTypeNames.Float).Set(float(flow_cfg.get("density_cell_size", 0.055)))
    sim.CreateAttribute("blockMinLifetime", Sdf.ValueTypeNames.UInt).Set(5)
    sim.CreateAttribute("enableLowPrecisionDensity", Sdf.ValueTypeNames.Bool).Set(True)
    sim.CreateAttribute("enableLowPrecisionVelocity", Sdf.ValueTypeNames.Bool).Set(True)
    sim.CreateAttribute("forceSimulate", Sdf.ValueTypeNames.Bool).Set(True)
    sim.CreateAttribute("simulateWhenPaused", Sdf.ValueTypeNames.Bool).Set(True)
    sim.CreateAttribute("physicsCollisionEnabled", Sdf.ValueTypeNames.Bool).Set(False)
    sim.CreateAttribute("stepsPerSecond", Sdf.ValueTypeNames.Float).Set(float(flow_cfg.get("steps_per_second", 60.0)))
    sim.CreateAttribute("timeScale", Sdf.ValueTypeNames.Float).Set(float(flow_cfg.get("time_scale", 1.15)))
    sim.CreateAttribute("velocitySubSteps", Sdf.ValueTypeNames.UInt).Set(2)
    sim.CreateAttribute("maxStepsPerSimulate", Sdf.ValueTypeNames.UInt).Set(1)

    adv = stage.DefinePrim(f"{root_path}/flowSimulate/advection", "FlowAdvectionCombustionParams")
    adv.CreateAttribute("enabled", Sdf.ValueTypeNames.Bool).Set(True)
    adv.CreateAttribute("combustionEnabled", Sdf.ValueTypeNames.Bool).Set(True)
    adv.CreateAttribute("downsampleEnabled", Sdf.ValueTypeNames.Bool).Set(True)
    adv.CreateAttribute("gravity", Sdf.ValueTypeNames.Float3).Set(Gf.Vec3f(0.0, 0.0, -5.2))
    adv.CreateAttribute("buoyancyPerTemp", Sdf.ValueTypeNames.Float).Set(float(flow_cfg.get("buoyancy_per_temp", 7.5)))
    adv.CreateAttribute("buoyancyPerSmoke", Sdf.ValueTypeNames.Float).Set(float(flow_cfg.get("buoyancy_per_smoke", 0.45)))
    adv.CreateAttribute("buoyancyMaxSmoke", Sdf.ValueTypeNames.Float).Set(1.5)
    adv.CreateAttribute("burnPerTemp", Sdf.ValueTypeNames.Float).Set(4.6)
    adv.CreateAttribute("coolingRate", Sdf.ValueTypeNames.Float).Set(float(flow_cfg.get("cooling_rate", 1.35)))
    adv.CreateAttribute("divergencePerBurn", Sdf.ValueTypeNames.Float).Set(float(flow_cfg.get("divergence_per_burn", 0.12)))
    adv.CreateAttribute("fuelPerBurn", Sdf.ValueTypeNames.Float).Set(float(flow_cfg.get("fuel_per_burn", 0.25)))
    adv.CreateAttribute("ignitionTemp", Sdf.ValueTypeNames.Float).Set(0.05)
    adv.CreateAttribute("smokePerBurn", Sdf.ValueTypeNames.Float).Set(float(flow_cfg.get("smoke_per_burn", 9.5)))
    adv.CreateAttribute("tempPerBurn", Sdf.ValueTypeNames.Float).Set(float(flow_cfg.get("temp_per_burn", 5.2)))

    smoke_fade = float(flow_cfg.get("smoke_fade", 0.28))
    for ch_name, damping, fade, blend in (
        ("smoke", 0.08, smoke_fade, 0.90),
        ("velocity", 0.01, 0.45, 0.50),
        ("divergence", 0.01, 0.45, 0.50),
        ("temperature", 0.0, 0.0, 0.90),
        ("fuel", 0.0, 0.0, 0.90),
        ("burn", 0.0, 0.0, 0.90),
    ):
        ch = stage.DefinePrim(f"{root_path}/flowSimulate/advection/{ch_name}", "FlowAdvectionChannelParams")
        ch.CreateAttribute("damping", Sdf.ValueTypeNames.Float).Set(damping)
        ch.CreateAttribute("fade", Sdf.ValueTypeNames.Float).Set(fade)
        ch.CreateAttribute("secondOrderBlendFactor", Sdf.ValueTypeNames.Float).Set(blend)

    vort = stage.DefinePrim(f"{root_path}/flowSimulate/vorticity", "FlowVorticityParams")
    vort.CreateAttribute("enabled", Sdf.ValueTypeNames.Bool).Set(True)
    vort.CreateAttribute("forceScale", Sdf.ValueTypeNames.Float).Set(float(flow_cfg.get("vorticity_force_scale", 7.5)))
    vort.CreateAttribute("velocityMask", Sdf.ValueTypeNames.Float).Set(1.0)
    vort.CreateAttribute("velocityLogScale", Sdf.ValueTypeNames.Float).Set(1.0)

    pres = stage.DefinePrim(f"{root_path}/flowSimulate/pressure", "FlowPressureParams")
    pres.CreateAttribute("enabled", Sdf.ValueTypeNames.Bool).Set(True)

    # Official Fire.usda colormap tuned for red-orange-gold flames + thick dark smoke
    off = stage.DefinePrim(f"{root_path}/flowOffscreen", "FlowOffscreen")
    off.CreateAttribute("layer", Sdf.ValueTypeNames.Int).Set(layer)
    cmap = stage.DefinePrim(f"{root_path}/flowOffscreen/colormap", "FlowRayMarchColormapParams")
    cmap.CreateAttribute("colorScale", Sdf.ValueTypeNames.Float).Set(float(flow_cfg.get("color_scale", 1.65)))
    cmap.CreateAttribute("colorScalePoints", Sdf.ValueTypeNames.FloatArray).Set([1.0, 1.0, 1.0, 1.0, 1.0, 1.0])
    cmap.CreateAttribute("resolution", Sdf.ValueTypeNames.UInt).Set(64)
    cmap.CreateAttribute("xPoints", Sdf.ValueTypeNames.FloatArray).Set([0.0, 0.04, 0.24, 0.48, 0.74, 1.0])
    cmap.CreateAttribute("rgbaPoints", Sdf.ValueTypeNames.Float4Array).Set([
        Gf.Vec4f(0.015, 0.015, 0.018, 0.002),
        Gf.Vec4f(0.035, 0.030, 0.032, 0.78),
        Gf.Vec4f(0.025, 0.022, 0.024, 0.92),
        Gf.Vec4f(2.40, 0.20, 0.012, 0.92),
        Gf.Vec4f(10.5, 1.90, 0.070, 0.94),
        Gf.Vec4f(24.0, 7.80, 0.750, 0.90),
    ])

    shad = stage.DefinePrim(f"{root_path}/flowOffscreen/shadow", "FlowShadowParams")
    shad.CreateAttribute("enabled", Sdf.ValueTypeNames.Bool).Set(True)
    shad.CreateAttribute("attenuation", Sdf.ValueTypeNames.Float).Set(float(flow_cfg.get("shadow_attenuation", 1.4)))
    shad.CreateAttribute("coarsePropagate", Sdf.ValueTypeNames.Bool).Set(True)
    shad.CreateAttribute("minIntensity", Sdf.ValueTypeNames.Float).Set(0.10)
    shad.CreateAttribute("numSteps", Sdf.ValueTypeNames.UInt).Set(16)
    shad.CreateAttribute("stepSizeScale", Sdf.ValueTypeNames.Float).Set(0.75)

    rend = stage.DefinePrim(f"{root_path}/flowRender", "FlowRender")
    rend.CreateAttribute("layer", Sdf.ValueTypeNames.Int).Set(layer)
    rm = stage.DefinePrim(f"{root_path}/flowRender/rayMarch", "FlowRayMarchParams")
    rm.CreateAttribute("attenuation", Sdf.ValueTypeNames.Float).Set(float(flow_cfg.get("ray_march_attenuation", 0.55)))
    rm.CreateAttribute("colorScale", Sdf.ValueTypeNames.Float).Set(1.0)
    rm.CreateAttribute("shadowFactor", Sdf.ValueTypeNames.Float).Set(1.0)
    rm.CreateAttribute("stepSizeScale", Sdf.ValueTypeNames.Float).Set(0.70)


def apply_level3_fire(
    stage: Usd.Stage,
    config: dict[str, Any] | None = None,
    config_path: str | Path | None = None,
    force_enabled: bool | None = None,
    preserve_base_flow: bool = False,
) -> dict[str, Any]:
    """Apply or disable Level 3 NVIDIA Flow fire on the given hospital USD stage."""
    cfg = dict(config if config is not None else load_fire_config(config_path))
    if force_enabled is not None:
        cfg["enabled"] = bool(force_enabled)

    # Clean up any legacy NVD_ParticlesFire / 2D card prims
    _remove_if_exists(stage, "/World/Disaster/NVD_ParticlesFire")
    _remove_if_exists(stage, FIRE_ROOT_PATH)

    if not cfg.get("enabled", True):
        # Also ensure base FlowFire is deactivated when fire is disabled
        base_flow = stage.GetPrimAtPath("/World/Disaster/FlowFire")
        if not preserve_base_flow and base_flow and base_flow.IsValid():
            base_flow.SetActive(False)
        apply_flow_rtx_settings(cfg)
        return {"enabled": False, "zones": 0, "emitters": 0}

    enable_extension("omni.flowusd")
    apply_flow_rtx_settings(cfg)

    # Deactivate original layer 0/1 FlowFire so only our optimized Level 3 Flow layer runs
    base_flow = stage.GetPrimAtPath("/World/Disaster/FlowFire")
    if not preserve_base_flow and base_flow and base_flow.IsValid():
        base_flow.SetActive(False)

    flow_cfg = cfg.get("flow", {})
    light_cfg = cfg.get("lighting", {})
    layer = int(flow_cfg.get("layer", 2))

    if light_cfg.get("dim_hospital_lights", True):
        dim_hospital_ceiling_lights(stage, float(light_cfg.get("hospital_light_scale", 0.04)))

    if not stage.GetPrimAtPath("/World/Disaster"):
        UsdGeom.Xform.Define(stage, "/World/Disaster")
    UsdGeom.Xform.Define(stage, FIRE_ROOT_PATH)
    _create_flow_pipeline(stage, FIRE_ROOT_PATH, flow_cfg)

    UsdGeom.Xform.Define(stage, f"{FIRE_ROOT_PATH}/Zones")
    UsdGeom.Xform.Define(stage, f"{FIRE_ROOT_PATH}/Lights")

    active_zones = 0
    total_emitters = 0
    fire_col = light_cfg.get("fire_light_color", [1.0, 0.30, 0.04])
    fire_inten = float(light_cfg.get("fire_light_intensity", 360000.0))

    for zone in cfg.get("zones", []):
        if not zone.get("enabled", True):
            continue
        zname = zone["name"]
        emitters = zone.get("emitters", [])
        if not emitters:
            continue
        active_zones += 1
        UsdGeom.Xform.Define(stage, f"{FIRE_ROOT_PATH}/Zones/{zname}")
        for idx, em_cfg in enumerate(emitters):
            em = stage.DefinePrim(f"{FIRE_ROOT_PATH}/Zones/{zname}/Emitter_{idx}", "FlowEmitterSphere")
            em.CreateAttribute("enabled", Sdf.ValueTypeNames.Bool).Set(True)
            em.CreateAttribute("layer", Sdf.ValueTypeNames.Int).Set(layer)
            em.CreateAttribute("position", Sdf.ValueTypeNames.Float3).Set(Gf.Vec3f(*em_cfg["pos"]))
            em.CreateAttribute("radius", Sdf.ValueTypeNames.Float).Set(float(em_cfg["radius"]))
            em.CreateAttribute("radiusIsWorldSpace", Sdf.ValueTypeNames.Bool).Set(True)
            em.CreateAttribute("allocationScale", Sdf.ValueTypeNames.Float).Set(1.0)
            em.CreateAttribute("temperature", Sdf.ValueTypeNames.Float).Set(2.8)
            em.CreateAttribute("coupleRateTemperature", Sdf.ValueTypeNames.Float).Set(14.0)
            em.CreateAttribute("fuel", Sdf.ValueTypeNames.Float).Set(1.20)
            em.CreateAttribute("coupleRateFuel", Sdf.ValueTypeNames.Float).Set(4.5)
            em.CreateAttribute("smoke", Sdf.ValueTypeNames.Float).Set(1.25)
            em.CreateAttribute("coupleRateSmoke", Sdf.ValueTypeNames.Float).Set(4.2)
            em.CreateAttribute("velocity", Sdf.ValueTypeNames.Float3).Set(Gf.Vec3f(*em_cfg.get("vel", [0.0, 0.0, 1.35])))
            em.CreateAttribute("coupleRateVelocity", Sdf.ValueTypeNames.Float).Set(2.2)
            em.CreateAttribute("velocityIsWorldSpace", Sdf.ValueTypeNames.Bool).Set(True)
            total_emitters += 1

        # Add dynamic firelight at the center of this zone
        cx = sum(e["pos"][0] for e in emitters) / len(emitters)
        cy = sum(e["pos"][1] for e in emitters) / len(emitters)
        cz = sum(e["pos"][2] for e in emitters) / len(emitters) + 0.75
        sl = UsdLux.SphereLight.Define(stage, f"{FIRE_ROOT_PATH}/Lights/FireLight_{zname}")
        sl.CreateIntensityAttr(fire_inten)
        sl.CreateRadiusAttr(0.08)
        sl.CreateTreatAsPointAttr(True)
        sl.CreateColorAttr(Gf.Vec3f(*fire_col))
        UsdGeom.XformCommonAPI(sl).SetTranslate(Gf.Vec3d(cx, cy, cz))

    return {"enabled": True, "zones": active_zones, "emitters": total_emitters}


def collect_fire_lights(stage: Usd.Stage) -> list[tuple[Usd.Attribute, float, float]]:
    """Collect Level 3 firelight attributes for flickering animation."""
    lights: list[tuple[Usd.Attribute, float, float]] = []
    root = stage.GetPrimAtPath(f"{FIRE_ROOT_PATH}/Lights")
    if not root or not root.IsValid():
        return lights
    for idx, child in enumerate(root.GetChildren()):
        attr = UsdLux.SphereLight(child).GetIntensityAttr()
        if attr and attr.IsValid():
            lights.append((attr, float(attr.Get() or 360000.0), idx * 1.43))
    return lights


def update_fire_lights(lights: list[tuple[Usd.Attribute, float, float]], t: float) -> None:
    """Apply subtle natural flickering to Level 3 firelights."""
    for attr, base, phase in lights:
        flicker = 1.0 + 0.18 * math.sin(7.3 * t + phase) + 0.10 * math.sin(15.1 * t + phase * 1.7)
        attr.Set(base * flicker)
