"""Open the large-scale NVIDIA Flow fire-damaged Hospital disaster USD in Isaac Sim GUI.

Enables NVIDIA Flow (omni.flowusd) real-time volumetric fire & thick billowing black smoke,
dims original bright hospital lights for blackout realism, applies dark smoky RTX fog,
and runs dynamic fire-light flickering + pulsing red emergency beacons.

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
from pxr import UsdLux

ISAACPJT_DIR = Path(__file__).resolve().parent.parent
USD_PATH = str(ISAACPJT_DIR / "scenes" / "hospital_fire_disaster.usd")
SNAP_PATH = os.environ.get("HOSPITAL_SNAPSHOT_PATH", "")

# 1. Enable NVIDIA Flow volumetric simulation & rendering extension
enable_extension("omni.flowusd")
simulation_app.update()

# 2. Configure RTX Flow & RTX Smoky Fog settings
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
    settings.set_float_array("/rtx/fog/fogColor", [0.070, 0.045, 0.032])
    settings.set("/rtx/fog/fogColorIntensity", 1.25)
    settings.set("/rtx/fog/fogStartDist", 1.8)
    settings.set("/rtx/fog/fogEndDist", 16.5)
    settings.set("/rtx/fog/fogDistanceDensity", 0.78)
    settings.set("/rtx/fog/fogStartHeight", 3.4)
    settings.set("/rtx/fog/fogHeightDensity", 0.35)
    settings.set("/rtx/fog/fogHeightFalloff", 0.40)


apply_rtx_disaster_settings()

# 3. Open the disaster hospital stage
ctx = omni.usd.get_context()
ctx.open_stage(USD_PATH)
for _ in range(5):
    simulation_app.update()

apply_rtx_disaster_settings()

# 4. Dim original bright lights inside /World/Hospital (e.g., vending machines / ceiling lights)
stage = ctx.get_stage()
if stage:
    hosp_root = stage.GetPrimAtPath("/World/Hospital")
    if hosp_root and hosp_root.IsValid():
        for prim in stage.Traverse():
            if not str(prim.GetPath()).startswith("/World/Hospital/"):
                continue
            if prim.IsA(UsdLux.LightAPI) or "Light" in prim.GetTypeName():
                inten = prim.GetAttribute("inputs:intensity") or prim.GetAttribute("intensity")
                if inten and inten.IsValid():
                    val = inten.Get()
                    if isinstance(val, (int, float)) and val > 25.0:
                        inten.Set(float(val) * 0.06)

# 5. Dramatic unobstructed wide view looking straight down the burning, collapsed corridor & lobby
set_camera_view(
    eye=np.array([4.9, 1.1, 1.50]),
    target=np.array([-7.5, 4.8, 1.00]),
)

# 6. Collect fire & emergency lights for subtle live flicker
fire_lights = []
emergency_lights = []
if stage:
    lights_root = stage.GetPrimAtPath("/World/Disaster/Lights")
    if lights_root and lights_root.IsValid():
        for idx, child in enumerate(lights_root.GetChildren()):
            light = UsdLux.SphereLight(child)
            inten_attr = light.GetIntensityAttr()
            if not inten_attr or not inten_attr.IsValid():
                continue
            base_val = float(inten_attr.Get() or 28000.0)
            if child.GetName().startswith("FireLight_"):
                fire_lights.append((inten_attr, base_val, idx * 1.37))
            elif child.GetName().startswith("EmergencyRed_"):
                emergency_lights.append((inten_attr, base_val, idx * 0.9))

# 7. Start timeline so NVIDIA Flow fire & billowing smoke simulate continuously
timeline = omni.timeline.get_timeline_interface()
timeline.play()

t0 = time.monotonic()
frame = 0
captured = False

while simulation_app.is_running():
    t = time.monotonic() - t0
    if frame % 2 == 0:
        for attr, base, phase in fire_lights:
            flicker = 1.0 + 0.22 * math.sin(7.0 * t + phase) + 0.14 * math.sin(14.3 * t + phase * 1.9)
            attr.Set(base * flicker)
        for attr, base, phase in emergency_lights:
            pulse = 0.20 + 0.80 * (0.5 + 0.5 * math.sin(4.0 * t + phase))
            attr.Set(base * pulse)

    simulation_app.update()
    frame += 1

    if SNAP_PATH and not captured and frame == 160:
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
