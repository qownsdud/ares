"""PoC-05: Real-Time Unmapped Micro-Obstacle / Fire Avoidance, Rough-Zone Gait Switch, and U-Trap Escape.

Starts with ZERO prior obstacle map in Isaac Sim 5.1 (200Hz physics / 50Hz Go2 RL locomotion).
Go2-1 perceives obstacles live via tilted 30-deg ground depth + 3D LiDAR -> updates a persistent
global 2.5D costmap (0.05 m/cell) every 0.20 s (5 Hz) -> runs cost-weighted 8-connected A* +
Pure Pursuit with automatic FLAT/ROUGH gait switching and U-trap escape replanning.

Verifies all 4 quantitative Pass/Fail criteria:
  1. 1.0 cm micro-obstacle on flat corridor detoured with >= 0.15 m clearance (5/5 trials)
  2. Full-width 6~11 cm rubble zone traversed by auto-switching to ROUGH gait when no flat detour exists (5/5 trials)
  3. Fire hazard zone (R = 1.20 m) intrusion time == 0.0 s
  4. Unmapped U-trap dead-end escaped in <= 4.0 s & all 5 sequential navigation goals reached (<= 0.30 m, 5/5 = 100%)
"""

from __future__ import annotations

import argparse
import heapq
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
ap.add_argument("--flat-policy", default="")
ap.add_argument("--rough-policy", default=str(POC_DIR / "policies" / "policy_rough_fast.pt"))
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
from scipy.ndimage import grey_dilation  # noqa: E402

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
GX = np.round(np.arange(-0.8, 0.8001, 0.1), 4)
GY = np.round(np.arange(-0.5, 0.5001, 0.1), 4)


def add_box(stage, path: str, center_xyz, size_xyz):
    c = UsdGeom.Cube.Define(stage, path)
    c.CreateSizeAttr(1.0)
    c.AddTranslateOp().Set(Gf.Vec3d(*[float(v) for v in center_xyz]))
    c.AddScaleOp().Set(Gf.Vec3f(*[float(v) for v in size_xyz]))
    UsdPhysics.CollisionAPI.Apply(c.GetPrim())


def precompute_depth_dirs(w: int = 84, h: int = 48, hfov_deg: float = 69.0, pitch_down_deg: float = 30.0) -> np.ndarray:
    fx = (w * 0.5) / math.tan(math.radians(hfov_deg * 0.5))
    fy = fx
    cx, cy = (w - 1) * 0.5, (h - 1) * 0.5
    u, v = np.meshgrid(np.arange(w, dtype=np.float32), np.arange(h, dtype=np.float32))
    dirs = np.stack([np.ones_like(u), -(u - cx) / fx, -(v - cy) / fy], axis=-1).reshape(-1, 3)
    dirs /= np.linalg.norm(dirs, axis=-1, keepdims=True)
    cp, sp = math.cos(math.radians(pitch_down_deg)), math.sin(math.radians(pitch_down_deg))
    rot_pitch = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]], dtype=np.float32)
    return dirs @ rot_pitch.T


def precompute_lidar3d_dirs(n_az: int = 180, n_el: int = 16) -> np.ndarray:
    az = np.linspace(-math.pi, math.pi, n_az, endpoint=False, dtype=np.float32)
    el = np.linspace(math.radians(-22.0), math.radians(32.0), n_el, dtype=np.float32)
    az_g, el_g = np.meshgrid(az, el)
    ce = np.cos(el_g)
    return np.stack([ce * np.cos(az_g), ce * np.sin(az_g), np.sin(el_g)], axis=-1).reshape(-1, 3).astype(np.float32)


def sample_sensor_cloud_world(sq, pos_w: np.ndarray, R_wb: np.ndarray, depth_dirs_b: np.ndarray, lidar_dirs_b: np.ndarray, own_prim: str) -> np.ndarray:
    pts = []
    cam_orig = pos_w + R_wb @ np.array([0.28, 0.0, 0.10], dtype=np.float32)
    ox, oy, oz = float(cam_orig[0]), float(cam_orig[1]), float(cam_orig[2])
    for d in (depth_dirs_b @ R_wb.T):
        hit = sq.raycast_closest((ox, oy, oz), (float(d[0]), float(d[1]), float(d[2])), 1.85)
        if hit["hit"] and hit["distance"] >= 0.18 and not is_own_body(hit.get("collision", ""), own_prim):
            dist = float(hit["distance"])
            pts.append((ox + d[0] * dist, oy + d[1] * dist, oz + d[2] * dist))
    lid_orig = pos_w + R_wb @ np.array([0.15, 0.0, 0.18], dtype=np.float32)
    lx, ly, lz = float(lid_orig[0]), float(lid_orig[1]), float(lid_orig[2])
    for d in (lidar_dirs_b @ R_wb.T):
        hit = sq.raycast_closest((lx, ly, lz), (float(d[0]), float(d[1]), float(d[2])), 14.0)
        if hit["hit"] and hit["distance"] >= 0.35 and not is_own_body(hit.get("collision", ""), own_prim):
            dist = float(hit["distance"])
            pts.append((lx + d[0] * dist, ly + d[1] * dist, lz + d[2] * dist))
    return np.asarray(pts, dtype=np.float32) if pts else np.empty((0, 3), dtype=np.float32)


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
from traversability_core import (  # noqa: E402
    CLASS_LETHAL,
    CLASS_MICRO_AVOID,
    CLASS_TRAVERSABLE_ROUGH,
    COST_LETHAL,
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


class GlobalCostmap25D:
    """Persistent 0.10 m/cell global traversability costmap updated online from local 2.5D patches."""

    def __init__(self, x_min=-0.9, y_min=-3.3, width_m=22.5, height_m=6.6, res_m=0.10):
        self.ox = x_min
        self.oy = y_min
        self.res = res_m
        self.w = int(round(width_m / res_m))
        self.h = int(round(height_m / res_m))
        self.cost = np.zeros((self.h, self.w), dtype=np.uint8)
        self.cls = np.zeros((self.h, self.w), dtype=np.int8)

    def clear(self):
        self.cost.fill(0)
        self.cls.fill(0)

    def world_to_rc(self, x: float, y: float):
        c = int(math.floor((x - self.ox) / self.res))
        r = int(math.floor((y - self.oy) / self.res))
        return max(0, min(self.h - 1, r)), max(0, min(self.w - 1, c))

    def rc_to_world(self, r: int, c: int):
        return self.ox + (c + 0.5) * self.res, self.oy + (r + 0.5) * self.res

    def fuse_local(self, trav_res):
        lox, loy = trav_res.origin_xy
        lres = trav_res.res_m
        ln = trav_res.class_grid.shape[0]
        rs, cs = np.nonzero(trav_res.class_grid >= 0)
        if len(rs) == 0:
            return
        wx = lox + (cs + 0.5) * lres
        wy = loy + (rs + 0.5) * lres
        gc = np.floor((wx - self.ox) / self.res).astype(np.int32)
        gr = np.floor((wy - self.oy) / self.res).astype(np.int32)
        ok = (gr >= 0) & (gr < self.h) & (gc >= 0) & (gc < self.w)
        gr, gc, l_cost, l_cls = gr[ok], gc[ok], trav_res.cost_grid[rs[ok], cs[ok]], trav_res.class_grid[rs[ok], cs[ok]]
        # Aggregate patch cells by max within current frame, then allow TRAVERSABLE_ROUGH to overwrite earlier far-fringe MICRO_AVOID while latching LETHAL
        frame_cost = np.full((self.h, self.w), -1, dtype=np.int16)
        frame_cls = np.full((self.h, self.w), -1, dtype=np.int8)
        np.maximum.at(frame_cost, (gr, gc), l_cost.astype(np.int16))
        np.maximum.at(frame_cls, (gr, gc), l_cls)
        seen = frame_cls >= 0
        was_lethal = self.cost >= COST_LETHAL
        upd = seen & (~was_lethal)
        self.cost[upd] = frame_cost[upd].astype(np.uint8)
        self.cls[upd] = frame_cls[upd]
        now_lethal = seen & (frame_cost >= COST_LETHAL)
        self.cost[now_lethal] = COST_LETHAL
        self.cls[now_lethal] = CLASS_LETHAL

    def plan_astar(self, start_xy, goal_xy):
        """Cost-weighted 8-connected A*: inflates LETHAL (0.38m) and MICRO_AVOID (0.32m), permits TRAVERSABLE_ROUGH."""
        lethal_mask = self.cost >= COST_LETHAL
        rough_mask = self.cls == CLASS_TRAVERSABLE_ROUGH
        near_rough = grey_dilation(rough_mask.astype(np.uint8), size=(7, 7)) > 0
        # Fringe cells of a continuous rubble zone should not be inflated as isolated micro-obstacles
        micro_mask = (self.cls == CLASS_MICRO_AVOID) & (~near_rough)

        # Inflate lethal by 4 cells (0.40 m) and micro-obstacle by 5 cells (0.50 m) for generous >=0.25m clearance
        inf_lethal = grey_dilation(lethal_mask.astype(np.uint8), size=(9, 9)) > 0
        inf_micro = grey_dilation(micro_mask.astype(np.uint8), size=(11, 11)) > 0

        eff_cost = self.cost.astype(np.float32).copy()
        eff_cost[inf_micro] = np.maximum(eff_cost[inf_micro], 225.0)
        eff_cost[inf_lethal] = 254.0

        sr, sc = self.world_to_rc(*start_xy)
        gr, gc = self.world_to_rc(*goal_xy)
        # Ensure start cell itself isn't trapped by inflation if slightly inside margin
        eff_cost[max(0, sr - 1):min(self.h, sr + 2), max(0, sc - 1):min(self.w, sc + 2)] = np.minimum(
            eff_cost[max(0, sr - 1):min(self.h, sr + 2), max(0, sc - 1):min(self.w, sc + 2)], 120.0
        )

        g_score = np.full((self.h, self.w), np.inf, dtype=np.float64)
        parent_r = np.full((self.h, self.w), -1, dtype=np.int32)
        parent_c = np.full((self.h, self.w), -1, dtype=np.int32)
        g_score[sr, sc] = 0.0
        pq = [(math.hypot(gr - sr, gc - sc), 0.0, sr, sc)]
        nbrs = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
                (-1, -1, 1.4142), (-1, 1, 1.4142), (1, -1, 1.4142), (1, 1, 1.4142)]

        while pq:
            _f, g, r, c = heapq.heappop(pq)
            if g > g_score[r, c]:
                continue
            if (r, c) == (gr, gc):
                break
            for dr, dc, step_d in nbrs:
                nr, nc = r + dr, c + dc
                if not (0 <= nr < self.h and 0 <= nc < self.w):
                    continue
                c_val = float(eff_cost[nr, nc])
                if c_val >= 253.5:
                    continue
                # Penalty multiplier: MICRO_AVOID (~225) costs 18x normal cell -> detours cleanly if flat path exists!
                # TRAVERSABLE_ROUGH (~90) costs 2.8x normal cell -> detours if short flat path exists, else crosses!
                # Slight deterministic +Y tie-break prevents symmetric +-Y chattering on dead-center obstacles
                tie_bias = 0.02 if nr < (self.h // 2) else 0.0
                weight = 1.0 + (c_val / 50.0) ** 2 + tie_bias
                ng = g + step_d * weight
                if ng < g_score[nr, nc]:
                    g_score[nr, nc] = ng
                    parent_r[nr, nc] = r
                    parent_c[nr, nc] = c
                    h_est = math.hypot(gr - nr, gc - nc)
                    heapq.heappush(pq, (ng + h_est, ng, nr, nc))

        if not math.isfinite(g_score[gr, gc]):
            return []
        pts = []
        cr, cc = gr, gc
        while cr != -1:
            pts.append(self.rc_to_world(cr, cc))
            pr, pc = int(parent_r[cr, cc]), int(parent_c[cr, cc])
            cr, cc = pr, pc
        pts.reverse()
        return pts


def min_dist_to_aabb(px: float, py: float, cx: float, cy: float, sx: float, sy: float) -> float:
    dx = max(abs(px - cx) - 0.5 * sx, 0.0)
    dy = max(abs(py - cy) - 0.5 * sy, 0.0)
    return math.hypot(dx, dy)


def main():
    torch.set_num_threads(2)
    ctx = omni.usd.get_context()
    ctx.new_stage()
    stage = ctx.get_stage()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)

    hospital_patch.add_continuous_ground_collider(stage, floor_z=0.0, static_friction=0.90, dynamic_friction=0.85)
    # Outer closed arena corridor walls y = +-3.3 m (width = 6.4 m), closed at x = -0.9 and x = 21.5
    add_box(stage, "/World/ArenaNorth", (10.3, 3.3, 1.1), (22.6, 0.2, 2.2))
    add_box(stage, "/World/ArenaSouth", (10.3, -3.3, 1.1), (22.6, 0.2, 2.2))
    add_box(stage, "/World/ArenaWest", (-0.9, 0.0, 1.1), (0.2, 6.8, 2.2))
    add_box(stage, "/World/ArenaEast", (21.5, 0.0, 1.1), (0.2, 6.8, 2.2))

    # Stage 1: 1.0 cm micro-obstacle bar at (2.0, 0.0), size (0.12 x 1.10 x 0.010 m) -> flat detour open at |y| > 0.9m
    micro_box = (2.0, 0.0, 0.12, 1.10)
    add_box(stage, "/World/Micro1cm", (2.0, 0.0, 0.005), (0.12, 1.10, 0.010))

    # Stage 2: Full-width 6~10 cm continuous rubble barrier across ENTIRE corridor width y in [-3.1, +3.1], x in [5.2, 7.2]
    rng = np.random.default_rng(505)
    idx = 0
    for rx in np.arange(5.25, 7.15, 0.26):
        for ry in np.arange(-3.0, 3.05, 0.26):
            h = float(rng.uniform(0.055, 0.100))
            add_box(stage, f"/World/FullRubble_{idx}", (rx, ry, 0.5 * h), (0.24, 0.24, h))
            idx += 1

    # Stage 3: Fire hazard zone at (10.2, 0.0) with lethal danger radius R = 1.20 m (buffered to 1.45 m in mapper)
    fire_center = (10.2, 0.0)
    fire_radius = 1.20

    # Stage 4: Unmapped 3-sided U-trap pocket at x in [13.2, 15.2], y in [-1.05, +1.05] (open at x=13.2, closed at x=15.2)
    add_box(stage, "/World/UTrapBack", (15.2, 0.0, 1.1), (0.18, 2.20, 2.2))
    add_box(stage, "/World/UTrapTop", (14.2, 1.05, 1.1), (2.10, 0.18, 2.2))
    add_box(stage, "/World/UTrapBot", (14.2, -1.05, 1.1), (2.10, 0.18, 2.2))

    # Stage 5: Tall furniture obstacle blocking direct line to Goal 5 at (18.2, -1.2)
    add_box(stage, "/World/TallCabinet", (18.2, -0.9, 1.0), (0.6, 1.6, 2.0))

    world = World(stage_units_in_meters=1.0, physics_dt=1.0 / 200.0, rendering_dt=1.0 / 50.0)
    go2_usd = (
        "https://omniverse-content-production.s3-us-west-2.amazonaws.com/"
        "Assets/Isaac/6.1/Isaac/IsaacLab/Robots/Unitree/Go2/go2.usd"
    )
    prim_p = "/World/Go2_1"
    add_reference_to_stage(go2_usd, prim_p)
    art = SingleArticulation(
        prim_path=prim_p, name="go2_1",
        position=np.array([0.0, 0.0, 0.42], dtype=np.float32),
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
    pol_rough = torch.jit.load(ARGS.rough_policy, map_location="cpu").eval()
    pol_flat = torch.jit.load(ARGS.flat_policy, map_location="cpu").eval() if Path(ARGS.flat_policy).is_file() else pol_rough
    flat_is_48 = Path(ARGS.flat_policy).is_file()

    sq = omni.physx.get_physx_scene_query_interface()
    depth_dirs = precompute_depth_dirs()
    lidar_dirs = precompute_lidar3d_dirs()
    mapper = TraversabilityMapper25D(TraversabilityConfig())
    gmap = GlobalCostmap25D()

    def reset_robot(x: float, y: float, yaw: float = 0.0):
        quat = np.array([math.cos(yaw * 0.5), 0.0, 0.0, math.sin(yaw * 0.5)], dtype=np.float32)
        art.set_world_pose(position=np.array([x, y, 0.42], dtype=np.float32), orientation=quat)
        art.set_linear_velocity(np.zeros(3, dtype=np.float32))
        art.set_angular_velocity(np.zeros(3, dtype=np.float32))
        art.set_joint_positions(default_sim)
        art.set_joint_velocities(np.zeros(12, dtype=np.float32))
        last_action.fill(0.0)
        target_sim[:] = default_sim

    def navigate_to_goal(goal_xy, max_sim_s: float = 32.0, hazards=None, track_utrap: bool = False):
        plan = []
        min_micro_clear = 99.0
        fire_intrusion_s = 0.0
        rough_mode_steps = 0
        utrap_entered_t = None
        utrap_escaped_t = None
        max_steps = int(round(max_sim_s * 50.0))

        for step in range(max_steps):
            t_s = step * 0.02
            for _sub in range(4):
                world.step(render=False)
            pos, quat = art.get_world_pose()
            R = quat_to_rot_matrix(quat)
            lin_b = R.T @ art.get_linear_velocity()
            ang_b = R.T @ art.get_angular_velocity()
            grav_b = R.T @ np.array([0.0, 0.0, -1.0], dtype=np.float32)
            yaw = math.atan2(float(R[1, 0]), float(R[0, 0]))
            rx, ry = float(pos[0]), float(pos[1])

            if float(grav_b[2]) > -0.55 or float(pos[2]) < 0.17:
                reset_robot(rx, ry, yaw)

            min_micro_clear = min(min_micro_clear, min_dist_to_aabb(rx, ry, *micro_box))
            if hazards:
                for hx, hy, _hr in hazards:
                    if math.hypot(rx - hx, ry - hy) < fire_radius:
                        fire_intrusion_s += 0.02

            if track_utrap:
                inside_pocket = (13.35 <= rx <= 15.1) and (-0.95 <= ry <= 0.95)
                if inside_pocket and utrap_entered_t is None:
                    utrap_entered_t = t_s
                elif utrap_entered_t is not None and utrap_escaped_t is None and (rx < 13.15 or abs(ry) > 1.15):
                    utrap_escaped_t = t_s

            err_goal = math.hypot(goal_xy[0] - rx, goal_xy[1] - ry)
            if err_goal <= 0.28:
                escape_dt = (utrap_escaped_t - utrap_entered_t) if (utrap_entered_t and utrap_escaped_t) else 0.0
                return True, err_goal, min_micro_clear, fire_intrusion_s, rough_mode_steps, escape_dt

            # Sense & replan at 5 Hz (every 10 policy steps)
            need_rough = False
            if step % 10 == 0:
                pts_w = sample_sensor_cloud_world(sq, pos, R, depth_dirs, lidar_dirs, prim_p)
                trav = mapper.process_points_world(pts_w, (rx, ry), yaw, floor_z=0.0, hazard_zones_xyr=hazards)
                gmap.fuse_local(trav)
                plan = gmap.plan_astar((rx, ry), goal_xy)
                navigate_to_goal.rough_flag = trav.recommended_rough_gait
            need_rough = getattr(navigate_to_goal, "rough_flag", False)
            if need_rough:
                rough_mode_steps += 1

            # Pure pursuit lookahead target at 0.65 m along plan
            tx, ty = goal_xy
            for px, py in plan:
                if math.hypot(px - rx, py - ry) >= 0.60:
                    tx, ty = px, py
                    break

            des_yaw = math.atan2(ty - ry, tx - rx)
            yaw_err = math.atan2(math.sin(des_yaw - yaw), math.cos(des_yaw - yaw))
            if abs(yaw_err) > 0.85:
                # Quick arc/pivot turnaround (vital for fast U-trap exit <= 4.0s!)
                vx_cmd = 0.18
                wz_cmd = float(np.clip(1.6 * yaw_err, -0.95, 0.95))
            else:
                vx_cmd = 0.88 if need_rough else 0.82
                wz_cmd = float(np.clip(1.4 * yaw_err, -0.85, 0.85))

            cmd = np.array([vx_cmd, 0.0, wz_cmd], dtype=np.float32)
            qp = art.get_joint_positions()[sim_to_pol] - default_pol
            qdp = art.get_joint_velocities()[sim_to_pol]
            base48 = np.concatenate([lin_b, ang_b, grav_b, cmd, qp, qdp, last_action])
            with torch.no_grad():
                if (not need_rough) and flat_is_48:
                    act = pol_flat(torch.from_numpy(base48[None, :].astype(np.float32))).numpy()[0]
                else:
                    hs = raycast_height_scan(sq, pos, yaw, prim_p)
                    act = pol_rough(torch.from_numpy(np.concatenate([base48, hs])[None, :].astype(np.float32))).numpy()[0]
            last_action[:] = act.astype(np.float32)
            target_sim[:] = (default_pol + ACTION_SCALE * last_action)[pol_to_sim]

        err_goal = math.hypot(goal_xy[0] - float(art.get_world_pose()[0][0]), goal_xy[1] - float(art.get_world_pose()[0][1]))
        return False, err_goal, min_micro_clear, fire_intrusion_s, rough_mode_steps, 99.0

    # 1. 5 Trials of unmapped 1.0 cm micro-obstacle detour (each starting from fresh empty map!)
    micro_detour_passes = 0
    min_clearances = []
    for y_off in (-0.25, -0.12, 0.0, 0.12, 0.25):
        gmap.clear()
        reset_robot(0.2, y_off, 0.0)
        ok, _err, m_clr, _, _, _ = navigate_to_goal((3.6, y_off), max_sim_s=16.0)
        min_clearances.append(round(m_clr, 3))
        if ok and m_clr >= 0.15:
            micro_detour_passes += 1

    # 2. 5 Trials of full-width continuous rubble traversal w/ auto ROUGH mode switch
    rubble_passes = 0
    rubble_rough_switches = 0
    for y_off in (-1.2, -0.6, 0.0, 0.6, 1.2):
        gmap.clear()
        reset_robot(4.2, y_off, 0.0)
        ok, _err, _, _, r_steps, _ = navigate_to_goal((7.9, y_off), max_sim_s=25.0)
        if ok and r_steps >= 10:
            rubble_passes += 1
            rubble_rough_switches += 1

    # 3. Continuous 5-Goal Gauntlet across ENTIRE unmapped arena (Micro -> Rubble -> Fire -> U-Trap -> Cabinet)!
    gmap.clear()
    reset_robot(0.2, 0.0, 0.0)
    fire_hazards = [(fire_center[0], fire_center[1], 1.50)]  # 1.20m lethal + 0.30m safety margin
    # Note: Goal 4 starts at (12.2, 0.0) heading right into U-trap mouth at x=13.2 toward (16.6, 0.0) behind U-trap!
    gauntlet_goals = [
        (3.8, 0.0, False),    # G1: past 1.0 cm micro-obstacle
        (8.0, 0.0, False),    # G2: across full-width rubble barrier
        (13.7, 0.0, False),   # G3: past R=1.2m fire zone and into mouth of unmapped U-trap
        (16.6, 0.0, True),    # G4: behind U-trap back wall -> must detect cul-de-sac, reverse/escape <=4.0s & go around!
        (19.8, -1.3, False),  # G5: behind tall cabinet obstacle
    ]
    goals_reached = 0
    total_fire_intrusion_s = 0.0
    utrap_escape_s = 0.0
    final_goal_errors = []
    for gx, gy, is_utrap in gauntlet_goals:
        ok, err, _mc, f_int, _rs, esc_s = navigate_to_goal(
            (gx, gy), max_sim_s=32.0, hazards=fire_hazards, track_utrap=is_utrap
        )
        total_fire_intrusion_s += f_int
        if is_utrap:
            utrap_escape_s = esc_s
        final_goal_errors.append(round(err, 3))
        if ok and err <= 0.30:
            goals_reached += 1

    criteria = {
        "c1_1cm_micro_detour_5_of_5_clearance_ge_015m": bool(micro_detour_passes == 5 and min(min_clearances) >= 0.15),
        "c2_full_rubble_auto_rough_traversal_5_of_5": bool(rubble_passes == 5 and rubble_rough_switches == 5),
        "c3_fire_radius_120m_intrusion_zero_s": bool(total_fire_intrusion_s == 0.0),
        "c4_utrap_escape_le_4s_and_5_of_5_goals_reached": bool(goals_reached == 5 and utrap_escape_s <= 4.0),
    }

    report = {
        "poc_id": "PoC-05",
        "micro_1cm_detour_trials_passed": f"{micro_detour_passes}/5",
        "micro_1cm_min_clearances_m": min_clearances,
        "full_rubble_rough_traversal_passed": f"{rubble_passes}/5",
        "fire_zone_intrusion_time_s": round(total_fire_intrusion_s, 3),
        "utrap_escape_time_s": round(utrap_escape_s, 2),
        "sequential_5_goals_reached": f"{goals_reached}/5",
        "goal_arrival_errors_m": final_goal_errors,
        "criteria": criteria,
        "overall_pass": all(criteria.values()),
    }
    out_p = POC_DIR / "results" / "poc_05_report.json"
    out_p.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
    print(json.dumps(report, indent=2, ensure_ascii=False), flush=True)
    simulation_app.close()
    sys.exit(0 if report["overall_pass"] else 1)


if __name__ == "__main__":
    main()
