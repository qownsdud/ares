"""Shared NVIDIA Flow WispyFire layer with moving flame points on selected beds."""

from __future__ import annotations

from math import cos, sin

import carb.settings
import numpy as np
from bed_surface import BedSurface
from pxr import Gf, Sdf, UsdGeom, UsdLux, Vt

from bedside_fire_utils import choose_bed_paths

ROOT = "/World/Disaster/FlowFire/BedsideWispyFire"
BED_MESH_NAME = "Section1"
BED_ASSET_NAME = "SM_HospitalBed_01b"


def discover_bed_paths(stage):
    from pxr import Usd

    paths = set()
    traversal = Usd.PrimRange(
        stage.GetPseudoRoot(), Usd.TraverseInstanceProxies()
    )
    for prim in traversal:
        if prim.GetName() != BED_MESH_NAME or prim.GetParent().GetName() != BED_ASSET_NAME:
            continue
        paths.add(str(prim.GetParent().GetParent().GetPath()))
    return sorted(paths)


class BedsideWispyFire:
    def __init__(self, stage, bed_paths, *, seed=None, world_positions=()):
        if not bed_paths and not world_positions:
            raise RuntimeError("No bed or world-position fire placements were provided")
        if stage.GetPrimAtPath(ROOT).IsValid():
            stage.RemovePrim(ROOT)
        UsdGeom.Xform.Define(stage, "/World/Disaster")

        settings = carb.settings.get_settings()
        settings.set("/rtx/flow/enabled", True)
        settings.set("/rtx/flow/maxBlocks", 12288)

        flow_root = stage.GetPrimAtPath("/World/Disaster/FlowFire")
        if not flow_root or not flow_root.IsValid():
            raise RuntimeError("The hospital USD has no original NVIDIA Flow pipeline")
        flow_root.SetActive(True)
        UsdGeom.Xform.Define(stage, ROOT)
        off = stage.GetPrimAtPath(
            "/World/Disaster/FlowFire/flowOffscreen_Fire"
        )
        if not off or not off.IsValid():
            raise RuntimeError("The original NVIDIA Flow offscreen pipeline is missing")
        color = off.GetChild("colormap")
        color.GetAttribute("colorScale").Set(2.1)
        color.GetAttribute("xPoints").Set([0, 0.04, 0.16, 0.25, 0.40, 0.60, 1])
        color.GetAttribute("rgbaPoints").Set(
            [
                Gf.Vec4f(*values)
                for values in (
                    (0.0, 0.0, 0.0, 0.18),
                    (0.001, 0.006, 0.04, 0.50),
                    (0.0, 0.05, 0.35, 0.90),
                    (0.0, 0.35, 1.5, 1.0),
                    (2, 0.075, 0.004, 0.95),
                    (13, 2.2, 0.05, 0.96),
                    (42, 13, 1.3, 0.93),
                )
            ]
        )
        ray = stage.GetPrimAtPath(
            "/World/Disaster/FlowFire/flowRender_Fire/rayMarch"
        )
        ray.GetAttribute("attenuation").Set(5.8)

        rng = np.random.default_rng(seed)
        self.effects = [
            self._create_effect(stage, path, index, rng)
            for index, path in enumerate(bed_paths)
        ]
        self.effects.extend(
            self._create_effect(stage, None, len(bed_paths) + index, rng, position)
            for index, position in enumerate(world_positions)
        )
        self.last_tick = None
        self.update(0.0)

    def _create_effect(self, stage, bed_path, index, rng, world_position=None):
        root = f"{ROOT}/Sources/Placement_{index + 1:02d}"
        UsdGeom.Xform.Define(stage, f"{ROOT}/Sources")
        UsdGeom.Xform.Define(stage, root)
        if bed_path is not None:
            surface = BedSurface(stage, bed_path)
            origin = surface.project(
                np.array([[0.0, 0.0, -0.19]]), np.zeros(3)
            )[0]
        else:
            surface = None
            origin = np.asarray(world_position, dtype="f")
            if origin.shape != (3,) or not np.isfinite(origin).all():
                raise ValueError("world fire positions must be finite x,y,z values")
            origin = origin + np.array([0.0, 0.0, 0.19], dtype="f")
        width = 1.28
        ceiling = 2.75
        height = min(1.15, ceiling - float(origin[2]) - 0.45)
        if height <= 0.25:
            raise RuntimeError(
                f"Insufficient clearance above fire placement {index + 1}: "
                f"surface z={origin[2]:.3f}, ceiling z={ceiling:.3f}"
            )
        smoke = 0.08

        strands = stage.DefinePrim(f"{root}/RisingStrands", "FlowEmitterPoint")
        for key, value in {
            "enabled": True,
            "allocateMask": True,
            "layer": 0,
            "coupleRateSmoke": 1.5,
            "coupleRateTemperature": 120.0,
            "coupleRateFuel": 4.5,
            "fuel": 1.2,
            "smoke": 0.15,
            "velocity": Gf.Vec3f(0, 0, 1.05),
            "coupleRateVelocity": 35.0,
        }.items():
            strands.GetAttribute(key).Set(value)

        index_grid = np.arange(6, dtype="f")[:, None, None]
        height_grid = np.linspace(0, 1, 45, dtype="f")[None, :, None]
        edge = np.linspace(-1, 1, 9, dtype="f")[None, None, :]
        edge = edge + rng.uniform(-0.044, 0.044, (6, 45, 9)).astype("f")
        seam = np.linspace(-0.46, 0.46, 160, dtype="f")
        offset = rng.uniform(-0.08, 0.08, seam.shape).astype("f")

        plumes = []
        top = float(origin[2]) + height
        for plume_index in range(3):
            emitter = stage.DefinePrim(
                f"{root}/Plume_{plume_index + 1}", "FlowEmitterSphere"
            )
            for key, value in {
                "enabled": True,
                "layer": 0,
                "radius": 0.23,
                "radiusIsWorldSpace": True,
                "allocationScale": 1.0,
                "temperature": 2.8,
                "coupleRateTemperature": 14.0,
                "fuel": 1.2,
                "coupleRateFuel": 4.5,
                "smoke": 0.2,
                "coupleRateSmoke": 1.0,
                "velocity": Gf.Vec3f(0, 0, 0.6),
                "coupleRateVelocity": 2.2,
                "velocityIsWorldSpace": True,
            }.items():
                emitter.GetAttribute(key).Set(value)
            plumes.append(
                (emitter, float(origin[0]) + (plume_index - 1) * width * 0.28, float(origin[1]), top)
            )

        cap = stage.DefinePrim(f"{root}/UpperSmoke", "FlowEmitterBox")
        for key, ty, value in [
            ("layer", Sdf.ValueTypeNames.Int, 0),
            (
                "position",
                Sdf.ValueTypeNames.Float3,
                Gf.Vec3f(float(origin[0]), float(origin[1]), top + 0.12),
            ),
            ("halfSize", Sdf.ValueTypeNames.Float3, Gf.Vec3f(width * 0.40, 0.28, 0.22)),
            ("smoke", Sdf.ValueTypeNames.Float, 0.35),
            ("coupleRateSmoke", Sdf.ValueTypeNames.Float, 0.5),
            ("temperature", Sdf.ValueTypeNames.Float, 0.11),
            ("coupleRateTemperature", Sdf.ValueTypeNames.Float, 6.0),
            ("fuel", Sdf.ValueTypeNames.Float, 0.0),
            ("velocity", Sdf.ValueTypeNames.Float3, Gf.Vec3f(0.25, 0.05, 0.1)),
            ("coupleRateVelocity", Sdf.ValueTypeNames.Float, 3.0),
        ]:
            cap.CreateAttribute(key, ty).Set(value)

        lights = []
        for light_index, (dx, intensity) in enumerate(
            ((-0.33, 900.0), (0.0, 1400.0), (0.33, 900.0))
        ):
            light = UsdLux.SphereLight.Define(stage, f"{root}/FireLight_{light_index}")
            light.AddTranslateOp().Set(
                Gf.Vec3d(
                    float(origin[0]) + dx,
                    float(origin[1]) - 0.18,
                    float(origin[2]) + 0.65,
                )
            )
            light.CreateRadiusAttr(0.18)
            light.CreateTreatAsPointAttr(True)
            light.CreateColorAttr(Gf.Vec3f(1, 0.30, 0.08))
            lights.append((light.CreateIntensityAttr(intensity), intensity))

        return {
            "surface": surface,
            "origin": np.asarray(origin, dtype="f"),
            "width": width,
            "height": height,
            "smoke": smoke,
            "strands": strands,
            "index": index_grid,
            "height_grid": height_grid,
            "edge": edge,
            "seam": seam,
            "offset": offset,
            "plumes": plumes,
            "lights": lights,
        }

    def _update_effect(self, effect, t):
        x, y, z = effect["origin"]
        width, height = effect["width"], effect["height"]
        index, h, q = effect["index"], effect["height_grid"], effect["edge"]
        phase = 2.4 * index + 3.8 * t
        length = (
            0.52
            + 0.19 * np.sin(phase)
            + 0.14 * np.cos(5.3 * t + index * 4.1)
            + 0.07 * np.sin(index * 1.5)
        )
        wave = h * 8 - 6.4 * t + index * 1.72
        turn = wave + 0.52 * np.sin(wave * 1.61 + index)
        drift = (
            (0.03 + 0.107 * h) * np.sin(turn)
            + 0.042 * np.cos(wave * 0.62 + index)
            + 0.12 * h * np.sin(phase * 0.57)
        )
        fold = q * 2.15 + 1.3 * np.sin(turn)
        radius = width * 0.048 * (1 - h**1.65) * (
            0.88 + 0.24 * np.sin(wave * 1.72)
        )
        tip = h**5
        u = (
            x
            + width * (index / 5 - 0.5) * 0.86
            + drift
            + radius * np.sin(fold)
            + 0.12 * tip * np.cos(phase + 6 * h)
        )
        v = y + 0.065 * np.cos(wave * 0.82) + radius * np.cos(fold)
        w = (
            z
            - 0.19
            + h * height * length * (1 - 0.18 * q * q)
            + 0.053 * q * np.sin(turn)
            + tip * 0.11 * np.sin(phase + 6 * h)
        )
        points = np.stack((u, v, w), axis=-1).astype("f").reshape(-1, 3)
        seam = effect["seam"]
        base = np.column_stack(
            (
                x + seam * width,
                y + effect["offset"] + 0.052 * np.sin(27 * seam + 4 * t),
                z - 0.18 + 0.025 * np.cos(seam * 35 + t * 7),
            )
        )
        points = np.concatenate((points, base))
        surface = effect["surface"]
        if surface is not None:
            surface.refresh()
            points = surface.project(points, effect["origin"])

        heat = (
            1.16
            - 0.48 * h
            + 0.39 * q * q
            + 0.15 * np.sin(wave * 1.3 + q)
            + 0.10 * np.sin(phase - h * 14)
        )
        blue_base = np.clip((0.42 - h) / 0.10, 0, 1)
        heat = heat * (1 - blue_base) + 0.23 * blue_base
        heat = np.concatenate(
            (heat.ravel(), 0.23 + 0.02 * np.cos(42 * seam - 6 * t))
        )
        effect["strands"].GetAttribute("pointPositions").Set(
            Vt.Vec3fArray.FromNumpy(points)
        )
        effect["strands"].GetAttribute("pointTemperatures").Set(
            Vt.FloatArray.FromNumpy(heat.astype("f"))
        )

        for plume_index, (emitter, px, py, top) in enumerate(effect["plumes"]):
            wobble = sin(3.7 * t + plume_index * 4)
            emitter.GetAttribute("position").Set(
                Gf.Vec3f(
                    px + 0.10 * cos(3 * t + plume_index),
                    py,
                    top - 0.45 + 0.16 * wobble,
                )
            )
            emitter.GetAttribute("radius").Set(0.26 + 0.06 * wobble)
        for light_index, (intensity, base_intensity) in enumerate(effect["lights"]):
            # Gentle glow (max +-6.5%, ~0.8/1.8 Hz). Strong fast pulses made the
            # walls strobe and kept resetting the RTX denoiser.
            flicker = 1 + 0.045 * sin(5 * t + light_index) + 0.02 * cos(
                11 * t - light_index
            )
            intensity.Set(base_intensity * flicker)

    def update(self, t):
        # Update on every rendered step. A fixed 30 Hz tick against 50 Hz
        # rendering froze the flame on an irregular 2-of-5 frame cadence.
        if self.last_tick == t:
            return
        self.last_tick = t
        for effect in self.effects:
            self._update_effect(effect, t)


def apply_bedside_fire(stage, count=5, seed=None, world_positions=()):
    if count < 0:
        raise ValueError("bed fire count must be non-negative")
    bed_paths = discover_bed_paths(stage) if count else []
    if count and not bed_paths:
        from pxr import Usd

        bed_candidates = [
            str(prim.GetPath())
            for prim in Usd.PrimRange(
                stage.GetPseudoRoot(), Usd.TraverseInstanceProxies()
            )
            if BED_ASSET_NAME.lower() in str(prim.GetPath()).lower()
        ][:20]
        raise RuntimeError(
            "No hospital bed meshes found; expected "
            "SM_HospitalBed_01b/Section1 meshes in the loaded USD stage; "
            f"bed-like prim paths: {bed_candidates}"
        )
    selected = choose_bed_paths(bed_paths, count, seed) if bed_paths else []
    if not selected and not world_positions:
        return None, []
    fire = BedsideWispyFire(
        stage, selected, seed=seed, world_positions=world_positions
    )
    return fire, selected
