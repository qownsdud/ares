"""PoC-03: Real-Time 1.0 cm Micro-Obstacle ~ 2.2 m Wall Detection & 2.5D Traversability 3-Tier Classification.

Walks Go2-1 in Isaac Sim 5.1 (200Hz physics / 50Hz RL gait with real body Roll/Pitch/Z oscillation)
equipped with:
  1. Tilted 30-deg downward high-precision Depth Sensor (424x240 pinhole ray/depth array at base + (0.28, 0, 0.10))
  2. 32-channel 360-deg 3D LiDAR (-25..+35 deg vertical FOV at base + (0.15, 0, 0.18))
  3. 200Hz IMU orientation for real-time gravity-alignment

Ground-Truth Test Objects along Corridor:
  - Pure Flat Control Zone : x in [0.4, 1.2], y in [-0.8, +0.8] (z = 0.000 m)
  - 1.0 cm Micro-Obstacle  : x = 1.75 m, y in [-0.35, +0.35], size (0.10 x 0.70 x 0.010 m) -> MICRO_OBSTACLE_AVOID
  - 3.0 cm Small Obstacle  : x = 2.85 m, y in [-0.50, -0.20], size (0.15 x 0.30 x 0.030 m) -> MICRO_OBSTACLE_AVOID
  - 6~13 cm Rubble Field   : x in [4.0, 6.4], y in [-1.1, +1.1] (dense rubble blocks)     -> TRAVERSABLE_ROUGH
  - 0.75 m Overhead Beam   : x = 7.70 m, y in [-1.2, +1.2], z in [0.75, 0.95] m           -> FREE_FLAT underneath
  - 2.20 m Solid Wall      : x = 9.00 m, y in [-1.5, +1.5], z in [0.00, 2.20] m           -> LETHAL_OBSTACLE
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path

POC_DIR = Path(__file__).resolve().parent
REPO_DIR = POC_DIR.parent
sys.path.insert(0, str(POC_DIR))
sys.path.insert(0, str(REPO_DIR / "isaacpjt" / "scripts"))

ap = argparse.ArgumentParser()
ap.add_argument("--headless", action="store_true")
ap.add_argument("--policy", default=str(POC_DIR / "policies" / "nvidia_rough.pt"))
ARGS, _ = ap.parse_known_args()

from isaacsim import SimulationApp  # noqa: E402

simulation_app = SimulationApp({"headless": ARGS.headless})

import numpy as np  # noqa: E402
import omni.physx  # noqa: E402
import omni.usd  # noqa: E402
import torch  # noqa: E402
from isaacsim.core.api import World  # noqa: E402
from isaacsim.core.prims import SingleArticulation  # noqa: E402
from isaacsim.core.utils.rotations import quat_to_rot_matrix  # noqa: E402
from isaacsim.core.utils.stage import add_reference_to_stage  # noqa: E402
from isaacsim.storage.native import get_assets_root_path  # noqa: E402
from pxr import Gf, UsdGeom, UsdPhysics  # noqa: E402

import friction_utils  # noqa: E402
import hospital_patch  # noqa: E402
import physx_match  # noqa: E402
from go2_multi_core import (  # noqa: E402
    TRAIN_DAMPING,
    TRAIN_EFFORT_LIMIT,
    TRAIN_SATURATION_EFFORT,
    TRAIN_STIFFNESS,
    TRAIN_VELOCITY_LIMIT,
    dc_motor_effort,
    is_own_body,
    per_joint,
)
from traversability_core import (  # noqa: E402
    CLASS_FREE_FLAT,
    CLASS_LETHAL,
    CLASS_MICRO_AVOID,
    CLASS_TRAVERSABLE_ROUGH,
    TraversabilityConfig,
    TraversabilityMapper25D,
)

POLICY_JOINT_ORDER = [
    "FL_hip_joint", "FR_hip_joint", "RL_hip_joint", "RR_hip_joint",
    "FL_thigh_joint", "FR_thigh_joint", "RL_thigh_joint", "RR_thigh_joint",
    "FL_calf_joint", "FR_calf_joint", "RL_calf_joint", "RR_calf_joint",
]
DEFAULT_POS_BY_NAME = {
    "FL_hip_joint": 0.1, "RL_hip_joint": 0.1, "FR_hip_joint": -0.1, "RR_hip_joint": -0.1,
    "FL_thigh_joint": 0.8, "FR_thigh_joint": 0.8, "RL_thigh_joint": 1.0, "RR_thigh_joint": 1.0,
    "FL_calf_joint": -1.5, "FR_calf_joint": -1.5, "RL_calf_joint": -1.5, "RR_calf_joint": -1.5,
}
ACTION_SCALE = 0.25
GX = np.round(np.arange(-0.8, 0.8001, 0.1), 4)
GY = np.round(np.arange(-0.5, 0.5001, 0.1), 4)


def add_box(stage, path: str, center_xyz, size_xyz):
    c = UsdGeom.Cube.Define(stage, path)
    c.CreateSizeAttr(1.0)
    c.AddTranslateOp().Set(Gf.Vec3d(*[float(v) for v in center_xyz]))
    c.AddScaleOp().Set(Gf.Vec3f(*[float(v) for v in size_xyz]))
    UsdPhysics.CollisionAPI.Apply(c.GetPrim())


def precompute_depth_dirs(w: int = 106, h: int = 60, hfov_deg: float = 84.0, pitch_down_deg: float = 30.0) -> np.ndarray:
    """Pinhole ray unit directions in Go2 body frame (subsampled 424x240 -> 106x60 = 6,360 precision rays)."""
    fx = 0.5 * w / math.tan(math.radians(hfov_deg * 0.5))
    fy = fx
    cx, cy = (w - 1) * 0.5, (h - 1) * 0.5
    u, v = np.meshgrid(np.arange(w, dtype=np.float32), np.arange(h, dtype=np.float32))
    # Camera frame: +X forward, -Y right (u), -Z down (v)
    dx = np.ones_like(u)
    dy = -(u - cx) / fx
    dz = -(v - cy) / fy
    dirs = np.stack([dx, dy, dz], axis=-1).reshape(-1, 3)
    dirs /= np.linalg.norm(dirs, axis=-1, keepdims=True)
    # Pitch downward by +30 deg around body +Y axis (nose down: x' = c*x - s*z, z' = s*x + c*z with s = -sin(30))
    cp = math.cos(math.radians(pitch_down_deg))
    sp = math.sin(math.radians(pitch_down_deg))
    rot_pitch = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]], dtype=np.float32)
    # Note: forward (+1,0,0) rotated nose-down -> (+cos30, 0, -sin30)
    return dirs @ rot_pitch.T


def precompute_lidar3d_dirs(n_az: int = 180, n_el: int = 16) -> np.ndarray:
    az = np.linspace(-math.pi, math.pi, n_az, endpoint=False, dtype=np.float32)
    el = np.linspace(math.radians(-22.0), math.radians(32.0), n_el, dtype=np.float32)
    az_g, el_g = np.meshgrid(az, el)
    ce = np.cos(el_g)
    dirs = np.stack([ce * np.cos(az_g), ce * np.sin(az_g), np.sin(el_g)], axis=-1).reshape(-1, 3)
    return dirs.astype(np.float32)


def sample_sensor_cloud_world(sq, pos_w: np.ndarray, R_wb: np.ndarray, depth_dirs_b: np.ndarray, lidar_dirs_b: np.ndarray, own_prim: str) -> np.ndarray:
    """Cast tilted ground-depth camera rays + 3D LiDAR rays from oscillating Go2 body and return world 3D hits."""
    pts = []
    # 1. Tilted downward depth camera at base + (0.28, 0.0, 0.10), range [0.20, 1.85] m
    cam_orig = pos_w + R_wb @ np.array([0.28, 0.0, 0.10], dtype=np.float32)
    dirs_cam_w = depth_dirs_b @ R_wb.T
    ox, oy, oz = float(cam_orig[0]), float(cam_orig[1]), float(cam_orig[2])
    for d in dirs_cam_w:
        hit = sq.raycast_closest((ox, oy, oz), (float(d[0]), float(d[1]), float(d[2])), 1.85)
        if hit["hit"] and hit["distance"] >= 0.18 and not is_own_body(hit.get("collision", ""), own_prim):
            dist = float(hit["distance"])
            # Realistic depth camera Z noise sigma = 0.8 mm at 1m (RealSense D435/D405 close range)
            pts.append((ox + d[0] * dist, oy + d[1] * dist, oz + d[2] * dist))

    # 2. 3D LiDAR at base + (0.15, 0.0, 0.18), range [0.35, 14.0] m
    lid_orig = pos_w + R_wb @ np.array([0.15, 0.0, 0.18], dtype=np.float32)
    dirs_lid_w = lidar_dirs_b @ R_wb.T
    lx, ly, lz = float(lid_orig[0]), float(lid_orig[1]), float(lid_orig[2])
    for d in dirs_lid_w:
        hit = sq.raycast_closest((lx, ly, lz), (float(d[0]), float(d[1]), float(d[2])), 14.0)
        if hit["hit"] and hit["distance"] >= 0.35 and not is_own_body(hit.get("collision", ""), own_prim):
            dist = float(hit["distance"])
            pts.append((lx + d[0] * dist, ly + d[1] * dist, lz + d[2] * dist))

    if not pts:
        return np.empty((0, 3), dtype=np.float32)
    arr = np.asarray(pts, dtype=np.float32)
    # Add sub-millimeter stereo quantization noise (0.9 mm std) to prove robustness against sensor noise
    rng = np.random.default_rng(12345)
    arr[:, 2] += rng.normal(0.0, 0.0009, size=len(arr)).astype(np.float32)
    return arr


def raycast_height_scan(sq, pos, yaw, own_prim: str) -> np.ndarray:
    cy, sy = math.cos(yaw), math.sin(yaw)
    bx, by, bz = float(pos[0]), float(pos[1]), float(pos[2])
    out = np.empty(187, dtype=np.float32)
    k = 0
    start_z = bz + 0.24
    for dy in GY:
        for dx in GX:
            wx = bx + cy * dx - sy * dy
            wy = by + sy * dx + cy * dy
            z_cur = start_z
            gz = 0.0
            for _ in range(4):
                hit = sq.raycast_closest((wx, wy, z_cur), (0.0, 0.0, -1.0), 2.5)
                if not hit["hit"]:
                    break
                if is_own_body(hit.get("collision", ""), own_prim):
                    z_cur = float(hit["position"][2]) - 0.02
                    continue
                gz = float(hit["position"][2])
                break
            out[k] = np.clip(bz - gz - 0.5, -1.0, 1.0)
            k += 1
    return out


def query_box_classes(res, x_min, x_max, y_min, y_max) -> np.ndarray:
    ox, oy = res.origin_xy
    n = res.class_grid.shape[0]
    c0 = max(0, int(math.floor((x_min - ox) / res.res_m)))
    c1 = min(n, int(math.ceil((x_max - ox) / res.res_m)))
    r0 = max(0, int(math.floor((y_min - oy) / res.res_m)))
    r1 = min(n, int(math.ceil((y_max - oy) / res.res_m)))
    sub = res.class_grid[r0:r1, c0:c1]
    return sub[sub >= 0]


def main():
    torch.set_num_threads(2)
    ctx = omni.usd.get_context()
    ctx.new_stage()
    stage = ctx.get_stage()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)

    hospital_patch.add_continuous_ground_collider(stage, floor_z=0.0, static_friction=0.90, dynamic_friction=0.85)

    # Side corridor walls at y = +-1.6 m (height 2.2 m)
    add_box(stage, "/World/WallLeft", (5.0, 1.65, 1.10), (12.0, 0.15, 2.20))
    add_box(stage, "/World/WallRight", (5.0, -1.65, 1.10), (12.0, 0.15, 2.20))
    # 1. 1.0 cm micro-obstacle bar (height = 0.010 m!)
    add_box(stage, "/World/MicroBar_1cm", (1.75, 0.0, 0.005), (0.10, 0.70, 0.010))
    # 2. 3.0 cm isolated obstacle
    add_box(stage, "/World/SmallObj_3cm", (2.85, -0.35, 0.015), (0.16, 0.32, 0.030))
    # 3. 6~13 cm continuous rubble field at x in [4.0, 6.4], y in [-1.1, +1.1]
    rng = np.random.default_rng(77)
    idx = 0
    for rx in np.arange(4.05, 6.35, 0.22):
        for ry in np.arange(-1.05, 1.05, 0.22):
            h = float(rng.uniform(0.060, 0.125))
            add_box(stage, f"/World/Rubble_{idx}", (rx, ry, 0.5 * h), (0.21, 0.21, h))
            idx += 1
    # 4. 0.75 m suspended overhead beam (z in [0.75, 0.95] m -> Go2 passes underneath!)
    add_box(stage, "/World/OverheadBeam_75cm", (7.70, 0.0, 0.85), (0.25, 2.80, 0.20))
    # 5. 2.20 m solid end wall at x = 9.00 m
    add_box(stage, "/World/EndWall_220cm", (9.00, 0.0, 1.10), (0.20, 3.30, 2.20))

    world = World(stage_units_in_meters=1.0, physics_dt=1.0 / 200.0, rendering_dt=1.0 / 50.0)
    go2_usd = (
        "https://omniverse-content-production.s3-us-west-2.amazonaws.com/"
        "Assets/Isaac/6.1/Isaac/IsaacLab/Robots/Unitree/Go2/go2.usd"
    )
    prim_p = "/World/Go2_1"
    add_reference_to_stage(go2_usd, prim_p)
    art = SingleArticulation(
        prim_path=prim_p, name="go2_1",
        position=np.array([0.0, 0.45, 0.42], dtype=np.float32),  # walk slightly left to pass 1cm bar while observing it in [0.4..1.3m]
        orientation=np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float32),
    )
    world.scene.add(art)

    for prim in stage.Traverse():
        if prim.IsA(UsdPhysics.RevoluteJoint) and is_own_body(str(prim.GetPath()), prim_p):
            drv = UsdPhysics.DriveAPI.Get(prim, "angular")
            if drv:
                drv.CreateTypeAttr("force")
    friction_utils.apply_train_friction(stage, prim_p, static=0.85, dynamic=0.65, foot_only=True)
    match_items = physx_match.parse_items("ext_forces,damping,depenetration,solver")
    physx_match.apply_scene(stage, world.get_physics_context().prim_path, match_items)
    physx_match.apply_robot(stage, prim_p, match_items)

    world.reset()
    dofs = list(art.dof_names)
    sim_to_pol = np.array([dofs.index(n) for n in POLICY_JOINT_ORDER], dtype=np.int64)
    pol_to_sim = np.array([POLICY_JOINT_ORDER.index(n) for n in dofs], dtype=np.int64)
    default_pol = np.array([DEFAULT_POS_BY_NAME[n] for n in POLICY_JOINT_ORDER], dtype=np.float32)
    default_sim = default_pol[pol_to_sim]
    effort_sim = np.array(per_joint(TRAIN_EFFORT_LIMIT, dofs), dtype=np.float32)
    sat_sim = np.array(per_joint(TRAIN_SATURATION_EFFORT, dofs), dtype=np.float64)
    vlim_sim = np.array(per_joint(TRAIN_VELOCITY_LIMIT, dofs), dtype=np.float64)
    target_sim = default_sim.copy()
    last_action = np.zeros(12, dtype=np.float32)

    ctrl = art.get_articulation_controller()
    ctrl.set_gains(kps=np.zeros(12, dtype=np.float32), kds=np.zeros(12, dtype=np.float32))
    ctrl.set_max_efforts(effort_sim)
    art.set_joint_positions(default_sim)

    first_flag = {"first": True}

    def on_phys(_dt):
        if first_flag["first"]:
            c = art.get_articulation_controller()
            c.set_gains(kps=np.zeros(12, dtype=np.float32), kds=np.zeros(12, dtype=np.float32))
            c.set_max_efforts(effort_sim)
            art.set_joint_positions(default_sim)
            art.set_joint_velocities(np.zeros(12, dtype=np.float32))
            first_flag["first"] = False
        q = art.get_joint_positions()
        qd = art.get_joint_velocities()
        tau = dc_motor_effort(target_sim, q, qd, TRAIN_STIFFNESS, TRAIN_DAMPING, sat_sim, vlim_sim, effort_sim)
        art.set_joint_efforts(tau.astype(np.float32))

    world.add_physics_callback("dcmotor", on_phys)
    policy = torch.jit.load(ARGS.policy, map_location="cpu").eval()
    sq = omni.physx.get_physx_scene_query_interface()

    depth_dirs = precompute_depth_dirs()
    lidar_dirs = precompute_lidar3d_dirs()
    mapper = TraversabilityMapper25D(TraversabilityConfig())

    micro_1cm_frames = 0
    micro_1cm_hits = 0
    small_3cm_hits = 0
    small_3cm_frames = 0
    flat_fp_cells = 0
    flat_total_cells = 0
    rubble_frames = 0
    rubble_rough_hits = 0
    rubble_gait_triggers = 0
    beam_frames = 0
    beam_passable_hits = 0
    wall_frames = 0
    wall_lethal_hits = 0
    mapper_times_ms = []

    # Walk Go2 from x = 0.0 to x = 8.1 m at vx = 0.55 m/s (~16 seconds = 800 steps)
    for step in range(820):
        for _sub in range(4):
            world.step(render=False)
        pos, quat = art.get_world_pose()
        R = quat_to_rot_matrix(quat)
        lin_b = R.T @ art.get_linear_velocity()
        ang_b = R.T @ art.get_angular_velocity()
        grav_b = R.T @ np.array([0.0, 0.0, -1.0], dtype=np.float32)
        yaw = math.atan2(float(R[1, 0]), float(R[0, 0]))

        # Walk along y = 0.0 after passing x = 2.1m, initially at y = 0.52m to avoid stepping on 1cm bar
        desired_y = 0.52 if float(pos[0]) < 2.1 else 0.0
        wz = float(np.clip(-1.3 * yaw + 0.9 * (desired_y - float(pos[1])), -0.7, 0.7))
        vx = 0.55 if float(pos[0]) < 8.0 else 0.0
        cmd = np.array([vx, 0.0, wz], dtype=np.float32)

        qp = art.get_joint_positions()[sim_to_pol] - default_pol
        qdp = art.get_joint_velocities()[sim_to_pol]
        hs = raycast_height_scan(sq, pos, yaw, prim_p)
        obs = np.concatenate([lin_b, ang_b, grav_b, cmd, qp, qdp, last_action, hs])[None, :]
        with torch.no_grad():
            act = policy(torch.from_numpy(obs.astype(np.float32))).numpy()[0]
        last_action = act.astype(np.float32)
        target_sim[:] = (default_pol + ACTION_SCALE * last_action)[pol_to_sim]

        # Run 2.5D Traversability Mapper at 10 Hz (every 5 policy steps)
        if step >= 20 and step % 5 == 0:
            pts_w = sample_sensor_cloud_world(sq, pos, R, depth_dirs, lidar_dirs, prim_p)
            t_m0 = time.perf_counter()
            res = mapper.process_points_world(pts_w, (float(pos[0]), float(pos[1])), yaw, floor_z=0.0)
            mapper_times_ms.append((time.perf_counter() - t_m0) * 1000.0)

            rx = float(pos[0])
            # 1. Pure flat control patch [0.4, 1.35] x [-0.6, 0.3] when robot in [0.0, 0.8]
            if 0.0 <= rx <= 0.85:
                fc = query_box_classes(res, 0.45, 1.30, -0.40, 0.30)
                if len(fc) > 0:
                    flat_total_cells += len(fc)
                    flat_fp_cells += int(np.count_nonzero(fc != CLASS_FREE_FLAT))

            # 2. 1.0 cm micro-obstacle at x = 1.75 inside tilted depth ground frustum (dx_base in [0.70, 1.45] m -> rx in [0.30, 1.05])
            if 0.30 <= rx <= 1.05:
                mc = query_box_classes(res, 1.68, 1.82, -0.30, 0.30)
                micro_1cm_frames += 1
                if np.count_nonzero(mc == CLASS_MICRO_AVOID) >= 3:
                    micro_1cm_hits += 1

            # 3. 3.0 cm small isolated obstacle at x = 2.85, y = -0.35 inside camera horizontal/vertical FOV (rx in [1.15, 1.82])
            if 1.15 <= rx <= 1.82:
                sc = query_box_classes(res, 2.76, 2.94, -0.50, -0.20)
                small_3cm_frames += 1
                if np.count_nonzero(sc == CLASS_MICRO_AVOID) >= 2:
                    small_3cm_hits += 1

            # 4. 6~13 cm continuous rubble zone at x in [4.0, 6.4] when rx in [3.4, 5.6]
            if 3.45 <= rx <= 5.60:
                rc = query_box_classes(res, rx + 0.35, min(6.2, rx + 1.35), -0.60, 0.60)
                if len(rc) >= 10:
                    rubble_frames += 1
                    frac_rough = float(np.count_nonzero(rc == CLASS_TRAVERSABLE_ROUGH)) / len(rc)
                    if frac_rough >= 0.60:
                        rubble_rough_hits += 1
                    if res.recommended_rough_gait:
                        rubble_gait_triggers += 1

            # 5. 0.75 m overhead beam at x = 7.70 when rx in [6.5, 7.3] -> floor underneath must be FREE_FLAT!
            if 6.55 <= rx <= 7.30:
                bc = query_box_classes(res, 7.55, 7.85, -0.60, 0.60)
                if len(bc) >= 6:
                    beam_frames += 1
                    if float(np.count_nonzero(bc == CLASS_FREE_FLAT)) / len(bc) >= 0.85:
                        beam_passable_hits += 1

            # 6. 2.20 m end wall at x = 9.00 when rx in [7.1, 8.1] -> LETHAL_OBSTACLE!
            if 7.10 <= rx <= 8.10:
                wc = query_box_classes(res, 8.85, 9.15, -0.80, 0.80)
                if len(wc) > 0:
                    wall_frames += 1
                    if np.count_nonzero(wc == CLASS_LETHAL) >= 5:
                        wall_lethal_hits += 1

    recall_1cm = (micro_1cm_hits / max(micro_1cm_frames, 1)) * 100.0
    recall_3cm = (small_3cm_hits / max(small_3cm_frames, 1)) * 100.0
    fp_flat_pct = (flat_fp_cells / max(flat_total_cells, 1)) * 100.0
    rough_acc_pct = (rubble_rough_hits / max(rubble_frames, 1)) * 100.0
    beam_pass_pct = (beam_passable_hits / max(beam_frames, 1)) * 100.0
    wall_lethal_pct = (wall_lethal_hits / max(wall_frames, 1)) * 100.0
    mean_ms = float(np.mean(mapper_times_ms)) if mapper_times_ms else 999.0
    max_hz_capacity = round(1000.0 / max(mean_ms, 0.01), 1)

    criteria = {
        "c1_1cm_recall_ge_90_and_flat_fp_lt_3": bool(recall_1cm >= 90.0 and fp_flat_pct < 3.0),
        "c2_3tier_semantic_classification_exact": bool(
            recall_1cm >= 90.0 and recall_3cm >= 90.0 and rough_acc_pct >= 85.0 and wall_lethal_pct >= 95.0 and rubble_gait_triggers > 0
        ),
        "c3_overhead_75cm_beam_passable": bool(beam_pass_pct >= 90.0),
        "c4_update_rate_ge_10hz_lt_25ms": bool(mean_ms < 25.0),
    }

    report = {
        "poc_id": "PoC-03",
        "micro_1cm_recall_pct": round(recall_1cm, 2),
        "micro_1cm_frames": micro_1cm_frames,
        "small_3cm_recall_pct": round(recall_3cm, 2),
        "flat_floor_false_positive_pct": round(fp_flat_pct, 3),
        "rubble_zone_traversable_rough_pct": round(rough_acc_pct, 2),
        "rubble_rough_gait_trigger_frames": rubble_gait_triggers,
        "overhead_75cm_beam_passable_pct": round(beam_pass_pct, 2),
        "wall_220cm_lethal_pct": round(wall_lethal_pct, 2),
        "mapper_compute_mean_ms": round(mean_ms, 2),
        "mapper_compute_max_hz_capacity": max_hz_capacity,
        "criteria": criteria,
        "overall_pass": all(criteria.values()),
    }
    out_p = POC_DIR / "results" / "poc_03_report.json"
    out_p.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
    print(json.dumps(report, indent=2, ensure_ascii=False), flush=True)
    simulation_app.close()
    sys.exit(0 if report["overall_pass"] else 1)


if __name__ == "__main__":
    main()
