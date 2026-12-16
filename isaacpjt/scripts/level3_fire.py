"""Runtime-only NVIDIA Flow fire. Call update with simulation seconds."""

from math import cos, sin

import carb
import numpy as np
from fetch_wispy_fire import ensure_preset
from pxr import Gf, UsdGeom, UsdLux, Vt

ROOT = "/World/ARESLevel3"


class Level3Fire:
    def __init__(self, stage, cfg):

        self.plumes = []
        self.lights = []
        if not cfg["enabled"]:
            return
        self.root = cfg.get("root", ROOT)
        preset = ensure_preset()
        settings = carb.settings.get_settings()
        settings.set("/rtx/flow/enabled", True)
        settings.set("/rtx/flow/maxBlocks", cfg["max_blocks"])
        UsdGeom.Xform.Define(stage, self.root)

        def ref(name, src):
            prim = stage.DefinePrim(self.root + "/" + name)
            prim.GetReferences().AddReference(str(preset), "/WispyFire/" + src)
            prim.GetAttribute("layer").Set(3)
            return prim

        x, y, z = cfg["position"]
        self.surface = None
        if cfg.get("attach_to"):
            from bed_surface import BedSurface

            self.surface = BedSurface(stage, cfg["attach_to"])
            x, y, z = map(
                float,
                self.surface.project(np.array([[0.0, 0.0, -0.19]]), np.zeros(3))[0],
            )
        width = cfg["width_m"]
        self.height = min(cfg["height_m"], cfg["ceiling_z"] - z)
        self.smoke = cfg["smoke"]
        if self.height <= 0 or width <= 0 or self.smoke < 0:
            raise ValueError("Check height_m, width_m, ceiling_z, position and smoke")
        self.power = cfg["light"]
        sim = ref("Simulation", "flowSimulate")
        sim.GetAttribute("densityCellSize").Set(max(0.012, cfg["cell_m"]))
        for name in ["enableLowPrecisionDensity", "enableLowPrecisionVelocity"]:
            sim.GetAttribute(name).Set(True)
        adv = sim.GetChild("advection")
        adv.GetAttribute("gravity").Set(Gf.Vec3f(0, 0, -1.8))
        adv.GetAttribute("coolingRate").Set(5.2 / self.height)
        adv.GetAttribute("smokePerBurn").Set(9 * self.smoke)
        adv.GetChild("smoke").GetAttribute("fade").Set(0.6)
        sim.GetChild("vorticity").GetAttribute("forceScale").Set(1.2)
        off = ref("Offscreen", "flowOffscreen")
        color = off.GetChild("colormap")
        color.GetAttribute("colorScale").Set(2.1)
        color.GetAttribute("xPoints").Set([0, 0.04, 0.16, 0.25, 0.40, 0.60, 1])
        color.GetAttribute("rgbaPoints").Set(
            [
                Gf.Vec4f(*c)
                for c in [
                    (0.0, 0.0, 0.0, 0.18),
                    (0.001, 0.006, 0.04, 0.50),
                    (0.0, 0.05, 0.35, 0.90),
                    (0.0, 0.35, 1.5, 1.0),
                    (2, 0.075, 0.004, 0.95),
                    (13, 2.2, 0.05, 0.96),
                    (42, 13, 1.3, 0.93),
                ]
            ]
        )
        ray = ref("Render", "flowRender").GetChild("rayMarch")
        ray.GetAttribute("attenuation").Set(5.8)
        self.strands = stage.DefinePrim(self.root + "/RisingStrands", "FlowEmitterPoint")
        for key, value in {
            "layer": 3,
            "coupleRateSmoke": 65.0,
            "coupleRateTemperature": 120.0,
            "coupleRateFuel": 0.0,
            "fuel": 0.0,
            "smoke": 3.1 * self.smoke,
            "velocity": Gf.Vec3f(0, 0, 1.05),
            "coupleRateVelocity": 35.0,
        }.items():
            self.strands.GetAttribute(key).Set(value)
        self.origin = (x, y, z)
        self.width = width
        # Each cross section follows a folded strip in world space.
        self.index = np.arange(12, dtype="f")[:, None, None]
        self.h = np.linspace(0, 1, 155, dtype="f")[None, :, None]
        self.edge = np.linspace(-1, 1, 23, dtype="f")[None, None, :]
        rng = np.random.default_rng(76)
        self.edge = self.edge + rng.uniform(-0.044, 0.044, (12, 155, 23)).astype("f")
        self.seam = np.linspace(-0.46, 0.46, 2400, dtype="f")
        self.offset = rng.uniform(-0.08, 0.08, self.seam.shape).astype("f")
        for i in range(5):
            em = ref(f"Plume{i}", "flowEmitterSphere")
            em.GetAttribute("fuel").Set(0.0)
            em.GetAttribute("coupleRateFuel").Set(0.0)
            em.GetAttribute("coupleRateSmoke").Set(14.0)
            em.GetAttribute("smoke").Set(6 * self.smoke)
            em.GetAttribute("temperature").Set(0.155)
            em.GetAttribute("velocity").Set(Gf.Vec3f(-0.4, 0, 0.6))
            self.plumes.append(
                (em, x + (i - 2) * width * 0.21, y - 0.18, cfg["ceiling_z"])
            )
        from pxr import Sdf

        cap = stage.DefinePrim(self.root + "/UpperSmoke", "FlowEmitterBox")
        types = Sdf.ValueTypeNames
        for key, ty, value in [
            ("layer", types.Int, 3),
            ("position", types.Float3, Gf.Vec3f(x, y, cfg["ceiling_z"] - 0.55)),
            ("halfSize", types.Float3, Gf.Vec3f(width * 0.49, 0.42, 0.31)),
            ("smoke", types.Float, 7 * self.smoke),
            ("coupleRateSmoke", types.Float, 6.0),
            ("temperature", types.Float, 0.11),
            ("coupleRateTemperature", types.Float, 6.0),
            ("fuel", types.Float, 0.0),
            ("velocity", types.Float3, Gf.Vec3f(0.6, 0.05, 0.1)),
            ("coupleRateVelocity", types.Float, 3.0),
        ]:
            cap.CreateAttribute(key, ty).Set(value)
        fill = UsdLux.SphereLight.Define(stage, self.root + "/Bounce")
        fill.AddTranslateOp().Set(Gf.Vec3d(x, y + 0.85, cfg["ceiling_z"] - 0.6))
        fill.CreateRadiusAttr(0.18)
        fill.CreateTreatAsPointAttr(True)
        fill.CreateColorAttr(Gf.Vec3f(1, 0.44, 0.15))
        fill.CreateIntensityAttr(0.27 * self.power)
        for i in [-1, 1]:
            light = UsdLux.SphereLight.Define(
                stage, self.root + ("/Left" if i < 0 else "/Right")
            )
            light.AddTranslateOp().Set(
                Gf.Vec3d(x + i * width * 0.27, y - 0.25, z + 0.64)
            )
            light.CreateRadiusAttr(0.18)
            light.CreateColorAttr(Gf.Vec3f(1, 0.22, 0.035))
            light.CreateTreatAsPointAttr(True)
            self.lights.append(light.CreateIntensityAttr())
        if self.surface:
            # Warm bounce on the outer rail, outside the mattress occlusion.
            rail = UsdLux.SphereLight.Define(stage, self.root + "/RailBounce")
            rail.AddTranslateOp().Set(Gf.Vec3d(x, y - 1.18, z + 0.12))
            rail.CreateRadiusAttr(0.22)
            rail.CreateTreatAsPointAttr(True)
            rail.CreateColorAttr(Gf.Vec3f(1, 0.44, 0.2))
            rail.CreateIntensityAttr(cfg["rail_bounce"])
            self.initial_pose = self.surface.matrix.copy()
            self.previous_pose = self.initial_pose.copy()
            self.ceiling = cap.GetAttribute("position")
            self.ceiling_origin = self.ceiling.Get()
            self.anchors = []
            for child in stage.GetPrimAtPath(self.root).GetChildren():
                if child.IsA(UsdLux.SphereLight):
                    attr = child.GetAttribute("xformOp:translate")
                    self.anchors.append((attr, attr.Get()))
            self.plume_origins = self.plumes.copy()
        self.update(0)

    def _follow_bed(self):
        self.surface.refresh()
        if np.array_equal(self.previous_pose, self.surface.matrix):
            return
        delta = np.linalg.inv(self.initial_pose) @ self.surface.matrix

        def moved(x, y, z):
            return tuple(map(float, (np.array([x, y, z, 1]) @ delta)[:3]))

        for attr, point in self.anchors:
            attr.Set(Gf.Vec3d(*moved(*point)))
        cx, cy, cz = self.ceiling_origin
        self.ceiling.Set(Gf.Vec3f(*moved(cx, cy, cz)[:2], cz))
        self.plumes = [
            (em, *moved(x, y, top)[:2], top) for em, x, y, top in self.plume_origins
        ]
        self.previous_pose = self.surface.matrix.copy()

    def _rise(self, t):
        x, y, z = self.origin
        i, h, q = self.index, self.h, self.edge
        phase = 2.4 * i + 3.8 * t
        length = (
            0.52
            + 0.19 * np.sin(phase)
            + 0.14 * np.cos(5.3 * t + i * 4.1)
            + 0.07 * np.sin(i * 1.5)
        )
        wave = h * 8 - 6.4 * t + i * 1.72
        # Long waves move upward. The two edges roll in opposite directions.
        turn = wave + 0.52 * np.sin(wave * 1.61 + i)
        drift = (
            (0.03 + 0.107 * h) * np.sin(turn)
            + 0.042 * np.cos(wave * 0.62 + i)
            + 0.12 * h * np.sin(phase * 0.57)
        )
        fold = q * 2.15 + 1.3 * np.sin(turn)
        radius = (
            self.width * 0.048 * (1 - h**1.65) * (0.88 + 0.24 * np.sin(wave * 1.72))
        )
        tip = h**5
        u = (
            x
            + self.width * (i / 11 - 0.5) * 0.86
            + drift
            + radius * np.sin(fold)
            + 0.18 * tip * np.cos(phase + 6 * h)
        )
        v = (
            y
            + 0.103 * np.sin(i * 4.35)
            + 0.065 * np.cos(wave * 0.82)
            + radius * np.cos(fold)
        )
        w = (
            z
            - 0.19
            + h * self.height * length * (1 - 0.18 * q * q)
            + 0.053 * q * np.sin(turn)
            + tip * 0.11 * np.sin(phase + 6 * h)
        )
        pts = np.stack((u, v, w), axis=-1).astype("f")
        heat = (
            1.16
            - 0.48 * h
            + 0.39 * q * q
            + 0.15 * np.sin(wave * 1.3 + q)
            + 0.10 * np.sin(phase - h * 14)
        )
        blue_base = np.clip((0.42 - h) / 0.10, 0, 1)
        heat = heat * (1 - blue_base) + 0.23 * blue_base
        # A low undulating bed of embers joins the roots of adjacent flames.
        a = self.seam
        base = np.column_stack(
            (
                x + a * self.width,
                y + self.offset + 0.052 * np.sin(27 * a + 4 * t),
                z
                - 0.18
                + 0.025 * np.cos(a * 35 + t * 7)
                + 0.022 * np.sin(a * 51 + 4 * t),
            )
        )
        pts = np.concatenate((pts.reshape(-1, 3), base))
        if self.surface:
            self._follow_bed()
            pts = self.surface.project(pts, np.asarray(self.origin, dtype="f"))
        heat = np.concatenate((heat.ravel(), 0.23 + 0.02 * np.cos(42 * a - 6 * t)))
        self.strands.GetAttribute("pointPositions").Set(
            Vt.Vec3fArray.FromNumpy(pts.reshape(-1, 3))
        )
        self.strands.GetAttribute("pointTemperatures").Set(
            Vt.FloatArray.FromNumpy(heat.astype("f").ravel())
        )

    def update(self, t):
        tick = int(t * 30)
        if getattr(self, "last_tick", None) == tick:
            return
        self.last_tick = tick
        self._rise(t)
        for i, (em, x, y, top) in enumerate(self.plumes):
            a = sin(3.7 * t + i * 4)
            em.GetAttribute("position").Set(
                Gf.Vec3f(x + 0.15 * cos(3 * t + i), y, top - 0.84 + 0.22 * a)
            )
            em.GetAttribute("radius").Set(0.38 + 0.095 * a)
        for i, attr in enumerate(self.lights):
            attr.Set(self.power * (1 + 0.17 * sin(12 * t + i) + 0.09 * cos(27 * t - i)))
