"""2.5D Gravity-Aligned Elevation & Traversability Costmap Core (PoC-03 & PoC-05).

Resolves Technical Conflict 1 ("1 cm micro-obstacle avoidance" vs "5~15 cm rough rubble traversal"):
- Projects gravity-stabilized tilted ground depth + 3D LiDAR point clouds onto a 4.0m x 4.0m
  rolling local grid (resolution = 0.025 m -> 160x160 cells).
- Filters overhead beams with bottom clearance > go2_clearance_m (0.45 m) as passable.
- Classifies cells into 4 semantic traversability classes:
    0 = FREE_FLAT            (cost   0) -> FLAT_NORMAL / FLAT_SPRINT
    1 = MICRO_OBSTACLE_AVOID (cost 220) -> isolated 1.0~15.0 cm protrusion on flat floor -> DETOUR
    2 = TRAVERSABLE_ROUGH    (cost  90) -> continuous 2.0~15.0 cm rubble/rough zone -> ROUGH gait
    3 = LETHAL_OBSTACLE      (cost 254) -> step > 16 cm, mid-body blocker (0.16..0.45m), 2m+ wall, or fire
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Tuple

import numpy as np
from scipy.ndimage import maximum_filter, minimum_filter, uniform_filter

CLASS_UNKNOWN = -1
CLASS_FREE_FLAT = 0
CLASS_MICRO_AVOID = 1
CLASS_TRAVERSABLE_ROUGH = 2
CLASS_LETHAL = 3

COST_FREE = 0
COST_ROUGH_BASE = 85
COST_MICRO_AVOID = 220
COST_LETHAL = 254


def rpy_to_gravity_matrix(roll: float, pitch: float) -> np.ndarray:
    """Rotation matrix R_rp mapping body-tilted coordinates (with yaw=0) into gravity-leveled frame."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]], dtype=np.float32)
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]], dtype=np.float32)
    return ry @ rx


@dataclass
class TraversabilityConfig:
    size_m: float = 4.0
    res_m: float = 0.025                  # 2.5 cm cell size -> 160 x 160 grid
    micro_min_h_m: float = 0.0085         # >= 8.5 mm detects 1.0 cm micro-obstacles reliably
    max_traversable_h_m: float = 0.155    # <= 15.5 cm passable in ROUGH gait
    max_step_diff_m: float = 0.160        # > 16.0 cm adjacent step is LETHAL
    go2_body_clearance_m: float = 0.45    # overhead objects strictly above 0.45 m are passable underneath
    max_height_consider_m: float = 2.40   # up to 2.4 m walls
    rough_density_window_cells: int = 15  # 15 * 2.5cm = 37.5 cm local context window
    rough_density_thresh: float = 0.32    # >= 32% elevated area in window -> continuous rough terrain
    rough_sigma_thresh_m: float = 0.016   # local elevation std >= 1.6 cm
    fire_lethal_radius_m: float = 1.20


@dataclass
class TraversabilityResult:
    class_grid: np.ndarray        # (H, W) int8: -1, 0, 1, 2, 3
    cost_grid: np.ndarray         # (H, W) uint8: 0..254
    max_h_grid: np.ndarray        # (H, W) float32 relative to floor_z
    recommended_rough_gait: bool
    origin_xy: Tuple[float, float]
    res_m: float


class TraversabilityMapper25D:
    def __init__(self, cfg: TraversabilityConfig = TraversabilityConfig()):
        self.cfg = cfg
        self.n_cells = int(round(cfg.size_m / cfg.res_m))

    def process_points_world(
        self,
        points_xyz_world: np.ndarray,
        robot_xy: Tuple[float, float],
        robot_yaw: float,
        floor_z: float = 0.0,
        hazard_zones_xyr: List[Tuple[float, float, float]] | None = None,
    ) -> TraversabilityResult:
        """Compute 2.5D traversability grid centered at robot_xy in gravity-aligned world coordinates."""
        cfg = self.cfg
        n = self.n_cells
        half = 0.5 * cfg.size_m
        ox = float(robot_xy[0]) - half
        oy = float(robot_xy[1]) - half

        class_grid = np.full((n, n), CLASS_UNKNOWN, dtype=np.int8)
        cost_grid = np.zeros((n, n), dtype=np.uint8)
        ground_max = np.full((n, n), -np.inf, dtype=np.float32)
        low_obs_hit = np.zeros((n, n), dtype=bool)
        lethal_hit = np.zeros((n, n), dtype=bool)

        if len(points_xyz_world) > 0:
            px = points_xyz_world[:, 0]
            py = points_xyz_world[:, 1]
            pz = points_xyz_world[:, 2] - float(floor_z)

            cols = np.floor((px - ox) / cfg.res_m).astype(np.int32)
            rows = np.floor((py - oy) / cfg.res_m).astype(np.int32)
            in_bounds = (cols >= 0) & (cols < n) & (rows >= 0) & (rows < n) & (pz >= -0.15) & (pz <= cfg.max_height_consider_m)

            rows = rows[in_bounds]
            cols = cols[in_bounds]
            pz = pz[in_bounds]

            # Band A: Ground & low-obstacle surface band [-0.15 m .. +0.45 m]
            # Wait: distinguish passable floor/rubble (<= 0.155 m) vs mid-body blocker (0.155 m .. 0.45 m)
            # AND wall/tall obstacles (points that span below 0.45 m or solid vertical structures up to 2m+)
            band_surface = pz <= cfg.max_traversable_h_m
            if np.any(band_surface):
                np.maximum.at(ground_max, (rows[band_surface], cols[band_surface]), pz[band_surface])

            # Band B: Mid-body collision band (0.155 m < z <= 0.45 m) -> always blocks Go2 torso!
            band_mid_lethal = (pz > cfg.max_traversable_h_m) & (pz <= cfg.go2_body_clearance_m)
            if np.any(band_mid_lethal):
                lethal_hit[rows[band_mid_lethal], cols[band_mid_lethal]] = True

            # Band C: Upper structure band (0.45 m < z <= 2.40 m):
            # If an upper point ALSO has support/wall points in [0.155..0.45] it's already lethal.
            # What if a sensor (like upper LiDAR ring) ONLY hits a vertical 2.2m wall at z = 0.55..2.0m
            # while an overhead beam (z = 0.70..0.95m) has NO points above 1.15m AND free floor underneath?
            # Separate tall walls (z > 1.10 m OR accompanied by mid-body hit) from passable overhead beams (0.45 < z <= 1.10 m with clean floor under it)!
            band_tall_wall = pz > 1.10
            if np.any(band_tall_wall):
                lethal_hit[rows[band_tall_wall], cols[band_tall_wall]] = True

        observed = np.isfinite(ground_max)
        elev = np.where(observed, np.maximum(ground_max, 0.0), 0.0).astype(np.float32)

        # Local elevation features on observed ground cells
        protruding = observed & (elev >= cfg.micro_min_h_m) & (~lethal_hit)
        win = cfg.rough_density_window_cells
        obs_frac = uniform_filter(observed.astype(np.float32), size=win, mode="constant", cval=0.0)
        prot_frac = uniform_filter(protruding.astype(np.float32), size=win, mode="constant", cval=0.0)
        local_density = np.divide(prot_frac, np.maximum(obs_frac, 0.15))

        mean_h = uniform_filter(elev, size=7, mode="nearest")
        mean_h2 = uniform_filter(elev * elev, size=7, mode="nearest")
        local_sigma = np.sqrt(np.maximum(mean_h2 - mean_h * mean_h, 0.0))

        # Local 3x3 step difference (only among observed neighbors)
        obs_max_3 = maximum_filter(np.where(observed, elev, -1.0), size=3)
        obs_min_3 = minimum_filter(np.where(observed, elev, 99.0), size=3)
        step_diff = np.where(observed & (obs_max_3 >= 0.0) & (obs_min_3 < 50.0), obs_max_3 - obs_min_3, 0.0)
        lethal_step = step_diff > cfg.max_step_diff_m
        lethal_all = lethal_hit | lethal_step

        # 1. FREE_FLAT
        flat_mask = observed & (~protruding) & (~lethal_all)
        class_grid[flat_mask] = CLASS_FREE_FLAT
        cost_grid[flat_mask] = COST_FREE

        # 2. TRAVERSABLE_ROUGH (>=2.5cm continuous rough terrain) vs MICRO_OBSTACLE_AVOID (isolated 1cm+ hazard)
        is_rough_zone = (
            protruding
            & (elev >= 0.025)
            & ((local_density >= cfg.rough_density_thresh) | (local_sigma >= cfg.rough_sigma_thresh_m))
        )
        is_micro_avoid = protruding & (~is_rough_zone)

        class_grid[is_rough_zone] = CLASS_TRAVERSABLE_ROUGH
        rough_cost = np.clip(
            COST_ROUGH_BASE + (elev / cfg.max_traversable_h_m) * 45.0,
            65.0,
            135.0,
        ).astype(np.uint8)
        cost_grid[is_rough_zone] = rough_cost[is_rough_zone]

        class_grid[is_micro_avoid] = CLASS_MICRO_AVOID
        cost_grid[is_micro_avoid] = COST_MICRO_AVOID

        # 3. LETHAL_OBSTACLE (walls, high steps, mid-body slabs, fire zones)
        if hazard_zones_xyr:
            ys = oy + (np.arange(n, dtype=np.float32) + 0.5) * cfg.res_m
            xs = ox + (np.arange(n, dtype=np.float32) + 0.5) * cfg.res_m
            gx, gy = np.meshgrid(xs, ys)
            for hx, hy, hr in hazard_zones_xyr:
                r_use = float(hr) if hr > 0.0 else cfg.fire_lethal_radius_m
                fire_mask = ((gx - hx) ** 2 + (gy - hy) ** 2) <= (r_use ** 2)
                lethal_all |= fire_mask

        class_grid[lethal_all] = CLASS_LETHAL
        cost_grid[lethal_all] = COST_LETHAL

        # Forward cone check (-0.1m..+0.75m, |y_body| <= 0.30m) for automatic ROUGH gait trigger
        cy, sy = math.cos(robot_yaw), math.sin(robot_yaw)
        ys_rel = (np.arange(n, dtype=np.float32) + 0.5) * cfg.res_m - half
        xs_rel = (np.arange(n, dtype=np.float32) + 0.5) * cfg.res_m - half
        dx_w, dy_w = np.meshgrid(xs_rel, ys_rel)
        bx = cy * dx_w + sy * dy_w
        by = -sy * dx_w + cy * dy_w
        front_foot_box = (bx >= -0.25) & (bx <= 0.75) & (np.abs(by) <= 0.28)
        rough_ahead = int(np.count_nonzero(class_grid[front_foot_box] == CLASS_TRAVERSABLE_ROUGH)) >= 6

        return TraversabilityResult(
            class_grid=class_grid,
            cost_grid=cost_grid,
            max_h_grid=np.where(observed, elev, np.nan),
            recommended_rough_gait=bool(rough_ahead),
            origin_xy=(ox, oy),
            res_m=cfg.res_m,
        )
