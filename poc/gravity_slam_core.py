"""Gravity-Aligned 3D Z-Band Slicing + Scan-to-Map ICP 2D SLAM Core (PoC-04).

Resolves Technical Conflict 2 ("High-speed / rough-terrain Roll & Pitch body oscillation" vs "Real-time SLAM"):
1. Stabilizes 3D LiDAR point cloud into gravity-leveled horizontal frame using 200Hz IMU Roll/Pitch.
2. Extracts strictly z_gravity in [0.48 m, 1.65 m] so floor rubble (<= 0.15 m) and ceiling never
   pollute the 2D structural map even at +-18 deg pitch/roll oscillation.
3. Aligns stabilized wall cross-section against accumulated map submap via trimmed KDTree 2D ICP.
4. Updates log-odds OccupancyGrid (0.05 m/cell) with vectorized raycasting.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional, Tuple

import numpy as np
from scipy.spatial import cKDTree


def quat_wxyz_to_rpy(w: float, x: float, y: float, z: float) -> Tuple[float, float, float]:
    sinr = 2.0 * (w * x + y * z)
    cosr = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr, cosr)
    sinp = 2.0 * (w * y - z * x)
    pitch = math.asin(max(-1.0, min(1.0, sinp)))
    siny = 2.0 * (w * z + x * y)
    cosy = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny, cosy)
    return roll, pitch, yaw


@dataclass
class GravitySlamConfig:
    res_m: float = 0.05
    width_m: float = 70.0
    height_m: float = 48.0
    origin_x: float = -45.0
    origin_y: float = -6.0
    z_slice_min_m: float = 0.48
    z_slice_max_m: float = 1.65
    max_range_m: float = 18.0
    min_range_m: float = 0.40
    l_occ: float = 0.90
    l_free: float = -0.38
    l_min: float = -4.0
    l_max: float = 4.5
    icp_enabled: bool = True
    icp_max_iters: int = 10
    icp_max_corr_m: float = 0.22


class GravityAlignedSlam2D:
    def __init__(self, cfg: GravitySlamConfig = GravitySlamConfig()):
        self.cfg = cfg
        self.w_cells = int(round(cfg.width_m / cfg.res_m))
        self.h_cells = int(round(cfg.height_m / cfg.res_m))
        self.log_odds = np.zeros((self.h_cells, self.w_cells), dtype=np.float32)
        self.pose_xy_yaw: Optional[Tuple[float, float, float]] = None
        self.last_odom_xy_yaw: Optional[Tuple[float, float, float]] = None
        self.frame_count = 0

    def world_to_grid(self, x: np.ndarray, y: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        c = np.floor((x - self.cfg.origin_x) / self.cfg.res_m).astype(np.int32)
        r = np.floor((y - self.cfg.origin_y) / self.cfg.res_m).astype(np.int32)
        return r, c

    def gravity_level_and_slice(
        self,
        pts_body: np.ndarray,
        roll: float,
        pitch: float,
        sensor_z_world: float,
    ) -> np.ndarray:
        """Rotate 3D points by R_y(pitch) * R_x(roll) to remove body tilt, then slice structural wall band."""
        if len(pts_body) == 0:
            return np.empty((0, 2), dtype=np.float32)
        cr, sr = math.cos(roll), math.sin(roll)
        cp, sp = math.cos(pitch), math.sin(pitch)
        rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]], dtype=np.float32)
        ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]], dtype=np.float32)
        r_rp = ry @ rx
        leveled = pts_body @ r_rp.T
        z_world = leveled[:, 2] + float(sensor_z_world)
        rng = np.hypot(leveled[:, 0], leveled[:, 1])
        keep = (
            (z_world >= self.cfg.z_slice_min_m)
            & (z_world <= self.cfg.z_slice_max_m)
            & (rng >= self.cfg.min_range_m)
            & (rng <= self.cfg.max_range_m)
        )
        pts_2d = leveled[keep, :2]
        if len(pts_2d) == 0:
            return pts_2d
        # Polar angular bin downsampling (360 bins = 1 deg) to keep nearest structural wall hit per azimuth
        ang = np.arctan2(pts_2d[:, 1], pts_2d[:, 0])
        bins = np.clip(((ang + math.pi) / (2.0 * math.pi) * 360.0).astype(np.int32), 0, 359)
        dists = np.hypot(pts_2d[:, 0], pts_2d[:, 1])
        order = np.argsort(dists)
        _, first_idx = np.unique(bins[order], return_index=True)
        return pts_2d[order[first_idx]]

    def _icp_refine(self, pts_2d_leveled: np.ndarray, init_pose: Tuple[float, float, float]) -> Tuple[float, float, float]:
        occ_r, occ_c = np.nonzero(self.log_odds > 1.1)
        if len(occ_r) < 80 or len(pts_2d_leveled) < 30:
            return init_pose

        map_pts = np.column_stack([
            self.cfg.origin_x + (occ_c.astype(np.float32) + 0.5) * self.cfg.res_m,
            self.cfg.origin_y + (occ_r.astype(np.float32) + 0.5) * self.cfg.res_m,
        ])
        tree = cKDTree(map_pts)

        tx, ty, tyaw = init_pose
        for _ in range(self.cfg.icp_max_iters):
            cy, sy = math.cos(tyaw), math.sin(tyaw)
            rot = np.array([[cy, -sy], [sy, cy]], dtype=np.float32)
            src_w = pts_2d_leveled @ rot.T + np.array([tx, ty], dtype=np.float32)
            dists, idxs = tree.query(src_w, k=1)
            inliers = dists < self.cfg.icp_max_corr_m
            if np.count_nonzero(inliers) < 25:
                break
            p = src_w[inliers]
            q = map_pts[idxs[inliers]]
            pm = p.mean(axis=0)
            qm = q.mean(axis=0)
            h_mat = (p - pm).T @ (q - qm)
            u_svd, _, vt_svd = np.linalg.svd(h_mat)
            r_delta = vt_svd.T @ u_svd.T
            if np.linalg.det(r_delta) < 0:
                vt_svd[1, :] *= -1
                r_delta = vt_svd.T @ u_svd.T
            dyaw = math.atan2(float(r_delta[1, 0]), float(r_delta[0, 0]))
            t_new = qm - (r_delta @ pm)
            dx = float(t_new[0] + r_delta[0, 0] * tx + r_delta[0, 1] * ty) - tx
            dy = float(t_new[1] + r_delta[1, 0] * tx + r_delta[1, 1] * ty) - ty
            # Damped update (0.45x) prevents 5cm grid-center quantization bias walk
            dx = max(-0.04, min(0.04, 0.45 * dx))
            dy = max(-0.04, min(0.04, 0.45 * dy))
            dyaw = max(-0.02, min(0.02, 0.45 * dyaw))
            tx += dx
            ty += dy
            tyaw = math.atan2(math.sin(tyaw + dyaw), math.cos(tyaw + dyaw))
            if math.hypot(dx, dy) < 1e-3 and abs(dyaw) < 1e-4:
                break
        return (tx, ty, tyaw)

    def step(
        self,
        pts_body_3d: np.ndarray,
        odom_xy_yaw: Tuple[float, float, float],
        roll: float,
        pitch: float,
        sensor_z_world: float,
    ) -> Tuple[float, float, float]:
        ox, oy, oyaw = odom_xy_yaw
        if self.pose_xy_yaw is None or self.last_odom_xy_yaw is None:
            pred = (ox, oy, oyaw)
        else:
            lox, loy, loyaw = self.last_odom_xy_yaw
            px, py, pyaw = self.pose_xy_yaw
            # Relative motion in local odom frame
            c0, s0 = math.cos(loyaw), math.sin(loyaw)
            dx_local = c0 * (ox - lox) + s0 * (oy - loy)
            dy_local = -s0 * (ox - lox) + c0 * (oy - loy)
            dyaw = math.atan2(math.sin(oyaw - loyaw), math.cos(oyaw - loyaw))
            cp, sp = math.cos(pyaw), math.sin(pyaw)
            pred = (
                px + cp * dx_local - sp * dy_local,
                py + sp * dx_local + cp * dy_local,
                math.atan2(math.sin(pyaw + dyaw), math.cos(pyaw + dyaw)),
            )
        self.last_odom_xy_yaw = (ox, oy, oyaw)

        sliced_2d = self.gravity_level_and_slice(pts_body_3d, roll, pitch, sensor_z_world)
        if self.cfg.icp_enabled and self.frame_count >= 5 and len(sliced_2d) >= 25:
            pose = self._icp_refine(sliced_2d, pred)
        else:
            pose = pred
        self.pose_xy_yaw = pose
        self.frame_count += 1

        if len(sliced_2d) > 0:
            self._integrate_scan(pose, sliced_2d)
        return pose

    def _integrate_scan(self, pose: Tuple[float, float, float], pts_2d_leveled: np.ndarray) -> None:
        rx, ry, ryaw = pose
        cy, sy = math.cos(ryaw), math.sin(ryaw)
        rot = np.array([[cy, -sy], [sy, cy]], dtype=np.float32)
        end_w = pts_2d_leveled @ rot.T + np.array([rx, ry], dtype=np.float32)

        # Vectorized ray sampling along [0.05 .. 0.96] of each ray for free space
        dists = np.hypot(end_w[:, 0] - rx, end_w[:, 1] - ry)
        max_d = float(np.max(dists))
        n_samples = max(4, int(max_d / (self.cfg.res_m * 0.85)))
        ts = np.linspace(0.03, 0.96, n_samples, dtype=np.float32)[:, None]  # (S, 1)
        ray_x = rx + ts * (end_w[:, 0][None, :] - rx)
        ray_y = ry + ts * (end_w[:, 1][None, :] - ry)
        fr, fc = self.world_to_grid(ray_x.ravel(), ray_y.ravel())
        valid_f = (fr >= 0) & (fr < self.h_cells) & (fc >= 0) & (fc < self.w_cells)
        if np.any(valid_f):
            free_cells = np.unique(fr[valid_f] * self.w_cells + fc[valid_f])
            fr_u, fc_u = np.divmod(free_cells, self.w_cells)
            self.log_odds[fr_u, fc_u] = np.clip(
                self.log_odds[fr_u, fc_u] + self.cfg.l_free, self.cfg.l_min, self.cfg.l_max
            )

        # Occupied endpoints
        er, ec = self.world_to_grid(end_w[:, 0], end_w[:, 1])
        valid_e = (er >= 0) & (er < self.h_cells) & (ec >= 0) & (ec < self.w_cells)
        if np.any(valid_e):
            occ_cells = np.unique(er[valid_e] * self.w_cells + ec[valid_e])
            er_u, ec_u = np.divmod(occ_cells, self.w_cells)
            self.log_odds[er_u, ec_u] = np.clip(
                self.log_odds[er_u, ec_u] + self.cfg.l_occ, self.cfg.l_min, self.cfg.l_max
            )

    def to_occupancy_grid(self) -> np.ndarray:
        """Return int8 OccupancyGrid array (-1 unknown, 0 free, 100 occupied)."""
        grid = np.full((self.h_cells, self.w_cells), -1, dtype=np.int8)
        grid[self.log_odds < -0.25] = 0
        grid[self.log_odds > 0.65] = 100
        return grid
