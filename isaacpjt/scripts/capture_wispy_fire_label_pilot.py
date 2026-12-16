#!/usr/bin/env python3
"""Capture a small lighting/occlusion pilot with explicitly unverified fire-mask proposals."""

from __future__ import annotations

import argparse
import json
import math
from datetime import datetime
from pathlib import Path

import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parents[2]
ISAACPJT_DIR = PROJECT_ROOT / "isaacpjt"
HOSPITAL_USD = ISAACPJT_DIR / "scenes" / "hospital_fire_disaster.usd"
GO2_USD = ISAACPJT_DIR / "assets" / "go2" / "go2_from_urdf.usd"
FIRE_POSITION = (0.7, 1.65, 0.33)
IMAGE_SIZE = (640, 480)
POINT_GRID = (12, 155, 23)

VIEWS = (
    ("front", (3.4, 1.25), 0.0),
    ("oblique_left", (3.2, 2.1), -0.10),
    ("oblique_right", (3.6, 0.4), 0.10),
    ("partial_occlusion", (4.0, 0.4), 0.22),
)


def _candidate_mask(cv2, points, depth, camera_prim, width, height):
    from pxr import Gf, UsdGeom

    grid_count = math.prod(POINT_GRID)
    if len(points) < grid_count:
        raise RuntimeError(f"Expected at least {grid_count} fire points, got {len(points)}")

    points = np.asarray(points[:grid_count], dtype=np.float32).reshape(*POINT_GRID, 3)
    world_to_camera = UsdGeom.XformCache().GetLocalToWorldTransform(camera_prim).GetInverse()
    fx = 16.0 / 24.0 * width
    fy = 16.0 / 18.0 * height
    mask = np.zeros((height, width), dtype=np.uint8)

    for plume in points:
        for row in plume:
            camera_points = np.asarray(
                [
                    tuple(world_to_camera.Transform(Gf.Vec3d(*map(float, point))))
                    for point in row
                ],
                dtype=np.float32,
            )
            z_camera = -camera_points[:, 2]
            in_front = z_camera > 0.05
            if np.count_nonzero(in_front) < 3:
                continue
            camera_points = camera_points[in_front]
            z_camera = z_camera[in_front]
            pixels = np.column_stack(
                (
                    width / 2 + fx * camera_points[:, 0] / z_camera,
                    height / 2 - fy * camera_points[:, 1] / z_camera,
                )
            )
            inside = (
                (pixels[:, 0] >= 0)
                & (pixels[:, 0] < width)
                & (pixels[:, 1] >= 0)
                & (pixels[:, 1] < height)
            )
            if np.count_nonzero(inside) < 3:
                continue
            hull = cv2.convexHull(np.rint(pixels[inside]).astype(np.int32))
            band = np.zeros_like(mask)
            cv2.fillConvexPoly(band, hull, 1)
            distance = float(np.mean(np.linalg.norm(camera_points, axis=1)))
            visible = (band > 0) & (~np.isfinite(depth) | (depth >= distance - 0.10))
            mask[visible] = 1

    mask = cv2.morphologyEx(
        mask, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
    )
    return mask


def _configure_flow(settings) -> None:
    for key in (
        "/rtx/flow/enabled",
        "/rtx/flow/pathTracingEnabled",
        "/rtx/flow/rayTracedReflectionsEnabled",
        "/rtx/flow/rayTracedTranslucencyEnabled",
        "/rtx/flow/rayTracedShadowsEnabled",
    ):
        settings.set(key, True)
    settings.set("/rtx/flow/maxBlocks", 8192)


def _capture(output: Path) -> None:
    from isaacsim import SimulationApp

    print("[PILOT] Starting Isaac Sim", flush=True)
    app = SimulationApp(
        {"headless": False, "width": IMAGE_SIZE[0], "height": IMAGE_SIZE[1]}
    )
    try:
        import carb.settings
        import cv2
        import omni.replicator.core as rep
        import omni.timeline
        import omni.usd
        from isaacsim.core.api import World
        from isaacsim.core.prims import SingleArticulation
        from isaacsim.core.utils.extensions import enable_extension
        from isaacsim.core.utils.stage import add_reference_to_stage
        from omni.kit.viewport.utility import get_active_viewport
        from pxr import Gf, UsdGeom, UsdLux

        from level3_fire import Level3Fire

        settings = carb.settings.get_settings()
        _configure_flow(settings)
        enable_extension("omni.flowusd")
        app.update()
        context = omni.usd.get_context()
        context.open_stage(str(HOSPITAL_USD))
        for _ in range(5):
            app.update()
        print("[PILOT] Hospital stage loaded", flush=True)
        stage = context.get_stage()
        if not stage:
            raise RuntimeError(f"Could not open hospital stage: {HOSPITAL_USD}")
        stage.SetEditTarget(stage.GetSessionLayer())
        _configure_flow(settings)

        for path in (
            "/World/Disaster/FlowFire",
            "/World/Disaster/FireHearths",
            "/World/Disaster/SmokeCanopy",
        ):
            prim = stage.GetPrimAtPath(path)
            if prim.IsValid():
                prim.SetActive(False)

        scene_lights = []
        for prim in stage.Traverse():
            if prim.IsA(UsdLux.LightAPI):
                attr = UsdLux.LightAPI(prim).GetIntensityAttr()
                if attr and attr.IsValid():
                    scene_lights.append((attr, float(attr.Get() or 0.0)))

        world = World(
            stage_units_in_meters=1.0,
            physics_dt=1.0 / 200.0,
            rendering_dt=1.0 / 50.0,
        )
        add_reference_to_stage(str(GO2_USD), "/World/Go2")
        robot = SingleArticulation(
            prim_path="/World/Go2",
            name="go2",
            position=np.array([0.0, 0.0, 0.33], dtype=np.float32),
            orientation=np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float32),
        )
        world.scene.add(robot)
        world.reset()
        print("[PILOT] Go2 articulation initialized", flush=True)

        camera_mount = stage.GetPrimAtPath("/World/Go2/front_camera")
        if not camera_mount.IsValid():
            raise RuntimeError("The Go2 USD has no front_camera link")
        camera = UsdGeom.Camera.Define(
            stage, camera_mount.GetPath().AppendChild("WispyPilotRGB")
        )
        pitch = math.radians(17.0)
        c, s = math.cos(pitch), math.sin(pitch)
        camera.AddTransformOp().Set(
            Gf.Matrix4d(
                0, -1, 0, 0,
                -s, 0, c, 0,
                -c, 0, -s, 0,
                0, 0, 0, 1,
            )
        )
        camera.CreateFocalLengthAttr(16.0)
        camera.CreateHorizontalApertureAttr(24.0)
        camera.CreateVerticalApertureAttr(18.0)
        camera.CreateClippingRangeAttr(Gf.Vec2f(0.05, 30.0))

        fire = Level3Fire(
            stage,
            {
                "enabled": True,
                "root": "/World/WispyFirePilot",
                "position": list(FIRE_POSITION),
                "width_m": 0.95,
                "height_m": 1.25,
                "ceiling_z": 2.95,
                "smoke": 0.22,
                "cell_m": 0.02,
                "max_blocks": 4096,
                "light": 1300.0,
                "rail_bounce": 0.0,
            },
        )
        scene_roots = []
        for prim in stage.GetPrimAtPath("/World").GetChildren():
            path = str(prim.GetPath())
            if path in ("/World/Go2", "/World/WispyFirePilot"):
                continue
            if not prim.IsA(UsdGeom.Imageable):
                continue
            imageable = UsdGeom.Imageable(prim)
            visibility = imageable.GetVisibilityAttr()
            scene_roots.append(
                (
                    imageable,
                    visibility.Get()
                    if visibility.IsValid()
                    else UsdGeom.Tokens.inherited,
                )
            )

        viewport = get_active_viewport()
        if viewport is None:
            raise RuntimeError("No active Isaac Sim viewport")
        viewport.camera_path = camera.GetPath()
        viewport.resolution = IMAGE_SIZE
        render_product = viewport.get_render_product_path()
        rgb_annotator = rep.AnnotatorRegistry.get_annotator("rgb")
        depth_annotator = rep.AnnotatorRegistry.get_annotator("distance_to_camera")
        rgb_annotator.attach(render_product)
        depth_annotator.attach(render_product)

        timeline = omni.timeline.get_timeline_interface()
        world.play()
        for _ in range(150):
            fire.update(timeline.get_current_time())
            world.step(render=True)
        print("[PILOT] Flow warm-up complete", flush=True)

        output.mkdir(parents=True)
        records = []

        for condition in ("dark", "orange_lighting"):
            is_dark = condition == "dark"
            for attr, original_intensity in scene_lights:
                attr.Set(0.0 if is_dark else original_intensity)
            for imageable, original_visibility in scene_roots:
                if is_dark:
                    imageable.MakeInvisible()
                else:
                    imageable.GetVisibilityAttr().Set(original_visibility)
            for view_name, (robot_x, robot_y), yaw_offset in VIEWS:
                target_yaw = math.atan2(
                    FIRE_POSITION[1] - robot_y, FIRE_POSITION[0] - robot_x
                ) + yaw_offset
                robot.set_world_pose(
                    position=np.array([robot_x, robot_y, 0.33], dtype=np.float32),
                    orientation=np.array(
                        [
                            math.cos(target_yaw / 2.0),
                            0.0,
                            0.0,
                            math.sin(target_yaw / 2.0),
                        ],
                        dtype=np.float32,
                    ),
                )
                for _ in range(4):
                    fire.update(timeline.get_current_time())
                    world.step(render=True)

                rgba = np.asarray(rgb_annotator.get_data())
                if rgba.shape[:2] != (IMAGE_SIZE[1], IMAGE_SIZE[0]) or rgba.shape[2] < 3:
                    raise RuntimeError(f"Unexpected RGB frame shape: {rgba.shape}")
                rgb = rgba[:, :, :3].copy()
                depth = np.asarray(depth_annotator.get_data())
                points = fire.strands.GetAttribute("pointPositions").Get()
                mask = _candidate_mask(
                    cv2, points, depth, camera.GetPrim(), *IMAGE_SIZE
                )
                if not mask.any():
                    raise RuntimeError(f"Empty proposal mask for {condition}/{view_name}")

                frame_name = f"{condition}_{view_name}"
                rgb_dir = output / "rgb" / condition
                mask_dir = output / "proposal_masks" / condition
                overlay_dir = output / "overlays" / condition
                for directory in (rgb_dir, mask_dir, overlay_dir):
                    directory.mkdir(parents=True, exist_ok=True)

                bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
                overlay = rgb.copy()
                selected = mask.astype(bool)
                overlay[selected] = (
                    (
                        overlay[selected].astype(np.uint16)
                        + np.array([0, 255, 0], dtype=np.uint16)
                    )
                    // 2
                ).astype(np.uint8)
                overlay = cv2.cvtColor(overlay, cv2.COLOR_RGB2BGR)
                cv2.putText(
                    overlay,
                    "PROPOSAL ONLY - VERIFY MANUALLY",
                    (10, 28),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.58,
                    (0, 255, 255),
                    2,
                    cv2.LINE_AA,
                )
                if not cv2.imwrite(str(rgb_dir / f"{frame_name}.png"), bgr):
                    raise RuntimeError(f"Could not save RGB frame {frame_name}")
                if not cv2.imwrite(
                    str(mask_dir / f"{frame_name}.png"), mask * 255
                ):
                    raise RuntimeError(f"Could not save proposal mask {frame_name}")
                if not cv2.imwrite(
                    str(overlay_dir / f"{frame_name}.png"), overlay
                ):
                    raise RuntimeError(f"Could not save overlay {frame_name}")

                records.append(
                    {
                        "condition": condition,
                        "view": view_name,
                        "robot_xy_m": [robot_x, robot_y],
                        "yaw_deg": round(math.degrees(target_yaw), 2),
                        "candidate_mask_pixels": int(mask.sum()),
                        "rgb": f"rgb/{condition}/{frame_name}.png",
                        "proposal_mask": f"proposal_masks/{condition}/{frame_name}.png",
                        "overlay": f"overlays/{condition}/{frame_name}.png",
                    }
                )
                print(
                    f"[PILOT] {condition}/{view_name}: proposal_pixels={int(mask.sum())}",
                    flush=True,
                )

        manifest = {
            "purpose": "Small visual review pilot; not a training dataset.",
            "source_scene": str(HOSPITAL_USD),
            "fire_position_world_m": FIRE_POSITION,
            "camera": "Go2 front_camera RGB, 640x480",
            "conditions": {
                "dark": "Scene lights disabled; only WispyFire's local orange light sources remain.",
                "orange_lighting": "Original hospital and disaster scene restored.",
            },
            "label_method": "Projected FlowEmitterPoint geometry with approximate depth clipping.",
            "label_status": "UNVERIFIED PROPOSAL ONLY; do not merge or train from these masks.",
            "frames": records,
        }
        (output / "pilot.json").write_text(
            json.dumps(manifest, indent=2) + "\n", encoding="utf-8"
        )
        print(f"[PILOT] Complete: {output}", flush=True)
    finally:
        app.close()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--output",
        type=Path,
        default=ISAACPJT_DIR
        / "runs"
        / f"wispy_fire_label_pilot_{datetime.now().strftime('%Y%m%d_%H%M%S')}",
    )
    args = parser.parse_args()
    output = args.output.expanduser().resolve()
    if output.exists():
        parser.error(f"Pilot output already exists: {output}")
    _capture(output)


if __name__ == "__main__":
    main()
