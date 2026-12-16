"""Open the Fire-Damaged Hospital Disaster USD in Isaac Sim GUI (without robot).

Features:
- Blackout of original bright hospital ceiling lights & fixtures
- Live drifting 7-layer stratified ceiling smoke canopy (dense black above, clear below)
- High-resolution NVIDIA Flow volumetric fire plumes + flickering firelight + red emergency beacons

Usage:
  ~/isaacsim/python.sh ~/ares/isaacpjt/scripts/view_hospital_disaster.py
"""

import math
import os
import time
from pathlib import Path

from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": False})

import carb.settings
import numpy as np
import omni.timeline
import omni.usd
from isaacsim.core.utils.extensions import enable_extension
from isaacsim.core.utils.viewports import set_camera_view
from pxr import Gf, UsdGeom, UsdLux

ISAACPJT_DIR = Path(__file__).resolve().parent.parent
USD_PATH = str(ISAACPJT_DIR / "scenes" / "hospital_fire_disaster.usd")
SNAP_PATH = os.environ.get("HOSPITAL_SNAPSHOT_PATH", "")

enable_extension("omni.flowusd")
simulation_app.update()

settings = carb.settings.get_settings()


def apply_rtx_disaster_settings():
    settings.set("/rtx/flow/enabled", True)
    settings.set("/rtx/flow/pathTracingEnabled", True)
    settings.set("/rtx/flow/rayTracedReflectionsEnabled", True)
    settings.set("/rtx/flow/rayTracedTranslucencyEnabled", True)
    settings.set("/rtx/flow/rayTracedShadowsEnabled", True)
    settings.set("/rtx/flow/maxBlocks", 8192)

    settings.set("/rtx/fog/enabled", True)
    settings.set("/rtx/fog/fogZup/enabled", True)
    settings.set_float_array("/rtx/fog/fogColor", [0.04, 0.035, 0.035])
    settings.set("/rtx/fog/fogColorIntensity", 0.80)
    settings.set("/rtx/fog/fogStartDist", 12.0)
    settings.set("/rtx/fog/fogEndDist", 45.0)
    settings.set("/rtx/fog/fogDistanceDensity", 0.35)
    settings.set("/rtx/fog/fogStartHeight", 0.0)
    settings.set("/rtx/fog/fogHeightDensity", 0.0)
    settings.set("/rtx/fog/fogHeightFalloff", 1.0)


apply_rtx_disaster_settings()

ctx = omni.usd.get_context()
ctx.open_stage(USD_PATH)
for _ in range(5):
    simulation_app.update()

apply_rtx_disaster_settings()

# Blackout original hospital bright ceiling lights & fixtures
stage = ctx.get_stage()
if stage:
    for prim in stage.Traverse():
        pstr = str(prim.GetPath())
        if not pstr.startswith("/World/Hospital/"):
            continue
        pname = prim.GetName().lower()
        if "geo_m_light" in pname or "light_test" in pname:
            UsdGeom.Imageable(prim).MakeInvisible()
        elif prim.IsA(UsdLux.LightAPI) or "Light" in prim.GetTypeName():
            inten = prim.GetAttribute("inputs:intensity") or prim.GetAttribute("intensity")
            if inten and inten.IsValid():
                val = inten.Get()
                if isinstance(val, (int, float)) and val > 15.0:
                    inten.Set(float(val) * 0.04)

# Eye-level lobby view showing dense black ceiling smoke above, clear lower air, roaring Flow fires & rough terrain!
set_camera_view(
    eye=np.array([5.1, 0.4, 1.25]),
    target=np.array([-3.0, 4.2, 1.05]),
)

# Collect fire lights, emergency beacons, and ceiling smoke canopy layers for live animation
fire_lights = []
emergency_lights = []
smoke_layers = []
if stage:
    lights_root = stage.GetPrimAtPath("/World/Disaster/Lights")
    if lights_root and lights_root.IsValid():
        for idx, child in enumerate(lights_root.GetChildren()):
            light = UsdLux.SphereLight(child)
            inten_attr = light.GetIntensityAttr()
            if not inten_attr or not inten_attr.IsValid():
                continue
            base_val = float(inten_attr.Get() or 24000.0)
            if child.GetName().startswith("FireLight_"):
                fire_lights.append((inten_attr, base_val, idx * 1.37))
            elif child.GetName().startswith("EmergencyRed_"):
                emergency_lights.append((inten_attr, base_val, idx * 0.9))

    canopy_root = stage.GetPrimAtPath("/World/Disaster/SmokeCanopy")
    if canopy_root and canopy_root.IsValid():
        for idx, child in enumerate(canopy_root.GetChildren()):
            xf = UsdGeom.XformCommonAPI(child)
            speed_x = 0.22 * (1.0 if idx % 2 == 0 else -0.8) * (1.0 + 0.1 * idx)
            speed_y = 0.14 * (-1.0 if idx % 3 == 0 else 0.7)
            smoke_layers.append((xf, speed_x, speed_y))

    import hospital_fire_module
    _fe = False if os.environ.get("HOSPITAL_FIRE_ENABLED") == "0" else None
    fire_info = hospital_fire_module.apply_level3_fire(stage, force_enabled=_fe)
    print(f"[VIEW] Level3FlowFire: {fire_info}", flush=True)
    level3_lights = hospital_fire_module.collect_fire_lights(stage)

timeline = omni.timeline.get_timeline_interface()
timeline.play()

t0 = time.monotonic()
frame = 0
captured = False

while simulation_app.is_running():
    t = time.monotonic() - t0
    if frame % 2 == 0:
        hospital_fire_module.update_fire_lights(level3_lights, t)
        for attr, base, phase in fire_lights:
            flicker = 1.0 + 0.22 * math.sin(7.0 * t + phase) + 0.14 * math.sin(14.3 * t + phase * 1.9)
            attr.Set(base * flicker)
        for attr, base, phase in emergency_lights:
            pulse = 0.20 + 0.80 * (0.5 + 0.5 * math.sin(4.0 * t + phase))
            attr.Set(base * pulse)
        for xf, sx, sy in smoke_layers:
            dx = 1.6 * math.sin(0.18 * t * sx)
            dy = 1.4 * math.cos(0.16 * t * sy)
            xf.SetTranslate(Gf.Vec3d(dx, dy, 0.0))

    simulation_app.update()
    frame += 1

    if SNAP_PATH and not captured and frame == 140:
        try:
            from omni.kit.viewport.utility import capture_viewport_to_file, get_active_viewport

            vp = get_active_viewport()
            if vp is not None:
                capture_viewport_to_file(vp, SNAP_PATH)
                print(f"[SNAPSHOT] Captured viewport to {SNAP_PATH}", flush=True)
        except Exception as exc:
            print(f"[SNAPSHOT] Failed: {exc}", flush=True)
        captured = True

simulation_app.close()
