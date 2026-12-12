"""Interactive Visual Demo v4: Balanced Room Entry/Exit Autonomous Exploration + Pivot-RL + Dual-Go2 Doorway Yield.

Upgrades over v3:
  1. Balanced 23 Enterable Rooms vs 23 Blocked Rooms (50:50 across all 46 rooms) + Overhead Slab Separation:
     - Layer 1 (z = 1.45 m): structural walls, open doorways, and corridor/room free-space clearing (passes above
       0.76..1.12 m suspended ceiling slabs/I-beams and below 2.10 m door lintels).
     - Layer 2 (z = 0.18, 0.34, 0.50 m + 0.75 deg dense forward frustum): Go2 physical body collision height envelope,
       permanently latching boxes, supply carts, chairs, beds, walls, and doorway barricades while letting Go2 duck
       cleanly under >=0.72 m overhead beams.
  2. Symmetric Go2_1 & Go2_2 Stability Fixes:
     - Clears /World/Disaster/Chunks alongside OverturnedProps & Collapse around BOTH spawns.
     - Safe Goal Projection out of wall inflation + GOAL_HOLD latch eliminates goal boundary oscillation & toppling.
     - Jump-start min walking speed (0.30 m/s), recent-first reversed(trail) recovery, and 3D-smoothed FollowCams.
  3. Crisp In-Place Pivot Turning (policy_rough_pivot.pt + Hysteresis Pivot/K-Turn + Pure-Pivot DWA Candidates).
  4. Narrow-Doorway Passability & Dual-Go2 Doorway Anti-Deadlock:
     - 0.05m Euclidean-EDT MAX-pooled planning grid (0.195m inscribed clearance) + oriented rectangular Go2 DWA footprint
       (|bx| < 0.31m, |by| < 0.185m) glides cleanly in and out of narrow 0.70..0.95m hospital doorways.
     - Asymmetric Doorway Right-of-Way & Corridor Pocket Retreat prevents Go2_1 and Go2_2 from wedging in doorways.
  5. Go2_1 Reachable Connected-Space Full-Map & Room-In-And-Out ("들락날락") Autonomous Explorer:
     - Physically enters & exits every reachable open room, automatically excludes sealed/burning rooms via BFS,
       and terminates deterministically with .pgm/.yaml/.json map auto-save when 100% of reachable space is mapped.
"""

from __future__ import annotations

import argparse
from collections import deque
import json
import math
import sys
import time
from pathlib import Path
from typing import Dict, List, Optional, Tuple

POC_DIR = Path(__file__).resolve().parent
REPO_DIR = POC_DIR.parent
SCRIPTS_DIR = REPO_DIR / "isaacpjt" / "scripts"
sys.path.insert(0, str(POC_DIR))
sys.path.insert(0, str(SCRIPTS_DIR))

DEFAULT_FAST_POLICY = POC_DIR / "policies" / "policy_rough_fast.pt"

ap = argparse.ArgumentParser()
ap.add_argument("--headless", action="store_true", help="Run headless (used for automated verification)")
ap.add_argument("--smoke-s", type=float, default=0.0, help="Auto-exit after N sim seconds if > 0")
ap.add_argument(
    "--policy",
    default=str(DEFAULT_FAST_POLICY),
    help="235-D TorchScript locomotion policy (defaults to verified smooth policy_rough_fast.pt)",
)
ap.add_argument("--max-flow-blocks", type=int, default=2816, help="NVIDIA Flow maxBlocks (proximity-streamed 12 nearest fires)")
ap.add_argument("--no-fire", action="store_true", help="Disable NVIDIA Flow volumetric fire for higher FPS")
ap.add_argument("--single-viewport", action="store_true", help="Do not open second PiP viewport for Go2_2")
ap.add_argument("--no-auto-explore", action="store_true", help="Start Go2_1 in STANDBY instead of autonomous EXPLORE")
ap.add_argument("--speed-scale", type=float, default=1.50, help="Speed multiplier over baseline (1.50 = +50%% straight boost)")
ap.add_argument("--verify-json", default="", help="Optional JSON output path for automated verification metrics")
ap.add_argument("--test-doorway-meet", action="store_true", help="Dispatch Go2_2 into same room doorway as Go2_1 during smoke test")
ap.add_argument("--no-people", action="store_true", help="Do not spawn default sample NVIDIA Medical Staff character assets")
ap.add_argument("--people", default="", help="Custom medical staff spawns 'x,y,yaw_deg;...' (empty = 4 default medical staff)")
ap.add_argument(
    "--yolo-weights",
    default=str(POC_DIR / "weights" / "yolo11n.torchscript"),
    help="YOLO11n TorchScript weights path (COCO class 0 'person' only)",
)
ap.add_argument("--yolo-conf", type=float, default=0.38, help="YOLO person confidence threshold")
ap.add_argument("--enable-yolo-headless", action="store_true", help="Enable camera render products & YOLO in headless test mode")
ARGS, _ = ap.parse_known_args()

from isaacsim import SimulationApp  # noqa: E402

simulation_app = SimulationApp({"headless": ARGS.headless, "width": 1360, "height": 800})

import carb.input  # noqa: E402
import carb.settings  # noqa: E402
import cv2  # noqa: E402
import numpy as np  # noqa: E402
import omni.appwindow  # noqa: E402
import omni.physx  # noqa: E402
import omni.replicator.core as replicator  # noqa: E402
import omni.usd  # noqa: E402
import torch  # noqa: E402
from isaacsim.core.api import World  # noqa: E402
from isaacsim.core.prims import SingleArticulation  # noqa: E402
from isaacsim.core.utils.extensions import enable_extension  # noqa: E402
from isaacsim.core.utils.rotations import quat_to_rot_matrix  # noqa: E402
from isaacsim.core.utils.stage import add_reference_to_stage  # noqa: E402
from isaacsim.storage.native import get_assets_root_path  # noqa: E402
from pxr import Gf, Sdf, UsdGeom, UsdLux, UsdPhysics, UsdShade  # noqa: E402
from scipy.ndimage import binary_dilation, distance_transform_edt  # noqa: E402

if not ARGS.no_fire:
    enable_extension("omni.flowusd")
enable_extension("isaacsim.ros2.bridge")
simulation_app.update()

import rclpy  # noqa: E402
from geometry_msgs.msg import Point, PointStamped, Pose, PoseArray, PoseStamped, TransformStamped, Twist  # noqa: E402
from nav_msgs.msg import OccupancyGrid, Odometry, Path as RosPath  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402
from rosgraph_msgs.msg import Clock  # noqa: E402
from sensor_msgs.msg import Image as RosImage, LaserScan  # noqa: E402
from std_msgs.msg import Bool, String  # noqa: E402
from std_srvs.srv import Trigger  # noqa: E402
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster  # noqa: E402
from visualization_msgs.msg import Marker, MarkerArray  # noqa: E402

import friction_utils  # noqa: E402
import hospital_patch  # noqa: E402
import physx_match  # noqa: E402
import room_explorer_core as rec  # noqa: E402
import yolo_rescue_core as yrc  # noqa: E402
from go2_bridge_core import CmdVelHolder  # noqa: E402
from go2_multi_core import (  # noqa: E402
    FollowCamSmoother,
    StandStillGate,
    TRAIN_DAMPING,
    TRAIN_EFFORT_LIMIT,
    TRAIN_SATURATION_EFFORT,
    TRAIN_STIFFNESS,
    TRAIN_VELOCITY_LIMIT,
    dc_motor_effort,
    is_own_body,
    per_joint,
    sim_stamp,
)

HOSPITAL_DISASTER_USD = str(REPO_DIR / "isaacpjt" / "scenes" / "hospital_fire_disaster.usd")
GO2_TRAIN_USD = (
    "https://omniverse-content-production.s3-us-west-2.amazonaws.com/"
    "Assets/Isaac/6.1/Isaac/IsaacLab/Robots/Unitree/Go2/go2.usd"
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

# Start Go2_1 & Go2_2 in the spacious Central Hospital Main Lobby Plaza (~7m wide open hall, EDT 2.5~3.4m)
# connecting directly to the Reception Atrium, Central Ward Corridors, and East Wing!
SPAWN_1_POS = np.array([7.40, 7.60, 0.44], dtype=np.float32)
SPAWN_1_YAW = math.radians(150.0)
SPAWN_2_POS = np.array([8.90, 6.40, 0.44], dtype=np.float32)
SPAWN_2_YAW = math.radians(150.0)

# Overhead-separated volumetric heights:
#   - BODY_OBS_Z_LAYERS (0.18, 0.34, 0.50 m above local floor): Go2's true 0.42m body envelope -> catches boxes,
#     carts, chairs, beds, doorframes, and walls WITHOUT falsely latching >=0.72m floating ceiling beams/slabs!
#   - HIGH_WALL_Z = 1.45 m (above z=0): passes above 0.76..1.12m ceiling slabs & furniture and below 2.10m door lintels!
BODY_OBS_Z_LAYERS = (0.18, 0.34, 0.50)
HIGH_WALL_Z = 1.45
FORWARD_DENSE_Z_LAYERS = (0.18, 0.34, 0.50)
FORWARD_DENSE_ANGLES = np.deg2rad(np.arange(-54.0, 54.01, 0.75, dtype=np.float32))

SCAN_NUM_RAYS = 180
SCAN_MIN_ANG = -math.pi
SCAN_MAX_ANG = math.pi
SCAN_MAX_RANGE = 14.0
SCAN_ANGLES = np.linspace(SCAN_MIN_ANG, SCAN_MAX_ANG, SCAN_NUM_RAYS, endpoint=False, dtype=np.float32)


def yaw_to_quat_wxyz(yaw: float) -> np.ndarray:
    return np.array([math.cos(0.5 * yaw), 0.0, 0.0, math.sin(0.5 * yaw)], dtype=np.float32)


def is_any_go2(col_path: str) -> bool:
    p = str(col_path or "")
    return p.startswith("/World/Go2_1/") or p.startswith("/World/Go2_2/") or p in ("/World/Go2_1", "/World/Go2_2")


def is_overhead_collapse(col_path: str) -> bool:
    """Floating ceiling slabs/I-beams above Go2's 0.50m body height (barricades stay solid obstacles!)."""
    p = str(col_path or "")
    return p.startswith("/World/Disaster/Collapse/") and ("Barricade_" not in p)


class PersistentTwoLayerMapper:
    """80m x 46m Full-Hospital 2-Layer Separated & Latched Persistent Occupancy + Global Costmap Mapper."""

    def __init__(
        self,
        res_m: float = 0.05,
        width_m: float = 80.0,
        height_m: float = 46.0,
        origin_x: float = -50.0,
        origin_y: float = -8.0,
    ) -> None:
        self.res = float(res_m)
        self.inv_res = 1.0 / self.res
        self.ox = float(origin_x)
        self.oy = float(origin_y)
        self.w = int(round(width_m / self.res))
        self.h = int(round(height_m / self.res))

        self.wall_lo = np.zeros((self.h, self.w), dtype=np.float32)
        self.wall_seen = np.zeros((self.h, self.w), dtype=bool)
        self.wall_latch = np.zeros((self.h, self.w), dtype=bool)

        self.obs3d_hits = np.zeros((self.h, self.w), dtype=np.uint8)
        self.obs3d_latch = np.zeros((self.h, self.w), dtype=bool)

        self.debris_hits = np.zeros((self.h, self.w), dtype=np.uint8)
        self.debris_latch = np.zeros((self.h, self.w), dtype=bool)

    def world_to_rc(self, x: np.ndarray, y: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        c = np.floor((x - self.ox) * self.inv_res).astype(np.int32)
        r = np.floor((y - self.oy) * self.inv_res).astype(np.int32)
        return r, c

    def mark_self_footprint_free(self, bx: float, by: float) -> None:
        cg = int(math.floor((bx - self.ox) * self.inv_res))
        rg = int(math.floor((by - self.oy) * self.inv_res))
        rad = max(2, int(0.22 * self.inv_res))
        r0, r1 = max(0, rg - rad), min(self.h, rg + rad + 1)
        c0, c1 = max(0, cg - rad), min(self.w, cg + rad + 1)
        if r0 < r1 and c0 < c1:
            self.wall_seen[r0:r1, c0:c1] = True
            self.wall_lo[r0:r1, c0:c1] = np.clip(self.wall_lo[r0:r1, c0:c1] - 0.9, -4.0, 5.0)
            self.wall_latch[r0:r1, c0:c1] = False
            self.obs3d_latch[r0:r1, c0:c1] = False
            self.obs3d_hits[r0:r1, c0:c1] = 0
            self.debris_latch[r0:r1, c0:c1] = False
            self.debris_hits[r0:r1, c0:c1] = 0

    def integrate_volumetric_scan(
        self,
        robot_xy: Tuple[float, float],
        high_wall_hits_world: np.ndarray,
        high_free_ends_world: np.ndarray,
        all_3d_obs_hits_world: np.ndarray,
        peer_xy: Optional[np.ndarray],
        up_z: float,
    ) -> None:
        if up_z < 0.94:
            return
        rx, ry = float(robot_xy[0]), float(robot_xy[1])

        def filter_peer(pts: np.ndarray) -> np.ndarray:
            if len(pts) == 0 or peer_xy is None:
                return pts
            d2 = (pts[:, 0] - float(peer_xy[0])) ** 2 + (pts[:, 1] - float(peer_xy[1])) ** 2
            return pts[d2 > (0.54 * 0.54)]

        high_hits = filter_peer(high_wall_hits_world)
        obs3d_pts = filter_peer(all_3d_obs_hits_world)

        if len(high_free_ends_world) > 0:
            ts = np.linspace(0.03, 0.94, 165, dtype=np.float32)[:, None]
            sx = rx + ts * (high_free_ends_world[:, 0][None, :] - rx)
            sy = ry + ts * (high_free_ends_world[:, 1][None, :] - ry)
            fr, fc = self.world_to_rc(sx.ravel(), sy.ravel())
            ok_f = (fr >= 0) & (fr < self.h) & (fc >= 0) & (fc < self.w)
            if np.any(ok_f):
                cells = np.unique(fr[ok_f] * self.w + fc[ok_f])
                ru, cu = np.divmod(cells, self.w)
                clearable = ~self.wall_latch[ru, cu]
                rc_c, cc_c = ru[clearable], cu[clearable]
                self.wall_seen[rc_c, cc_c] = True
                self.wall_lo[rc_c, cc_c] = np.clip(self.wall_lo[rc_c, cc_c] - 0.38, -4.0, 5.0)

        if len(high_hits) > 0:
            hr, hc = self.world_to_rc(high_hits[:, 0], high_hits[:, 1])
            ok_h = (hr >= 0) & (hr < self.h) & (hc >= 0) & (hc < self.w)
            if np.any(ok_h):
                cells = np.unique(hr[ok_h] * self.w + hc[ok_h])
                ru, cu = np.divmod(cells, self.w)
                self.wall_seen[ru, cu] = True
                self.wall_lo[ru, cu] = np.clip(self.wall_lo[ru, cu] + 1.45, -4.0, 5.0)
                self.wall_latch[ru, cu] |= self.wall_lo[ru, cu] >= 2.3

        if len(obs3d_pts) > 0:
            or_i, oc_i = self.world_to_rc(obs3d_pts[:, 0], obs3d_pts[:, 1])
            ok_o = (or_i >= 0) & (or_i < self.h) & (oc_i >= 0) & (oc_i < self.w)
            if np.any(ok_o):
                cells = np.unique(or_i[ok_o] * self.w + oc_i[ok_o])
                ru, cu = np.divmod(cells, self.w)
                self.obs3d_hits[ru, cu] = np.minimum(10, self.obs3d_hits[ru, cu] + 1)
                self.obs3d_latch[ru, cu] |= self.obs3d_hits[ru, cu] >= 2

        self.mark_self_footprint_free(rx, ry)

    def integrate_ground_height_scan(
        self, pos: np.ndarray, yaw: float, height_scan: np.ndarray, peer_xy: Optional[np.ndarray], up_z: float
    ) -> None:
        """Detect ONLY true discrete ground-step obstacles (>16.5 cm local step above local floor plane).

        Never stamps continuous undulating hospital floor terrain into debris_latch, preventing false purple
        footprint trails behind Go2_1 that would otherwise cause Go2_2 to detour around walked paths!
        """
        if up_z < 0.96:
            return
        cy, sy = math.cos(yaw), math.sin(yaw)
        bx, by, bz = float(pos[0]), float(pos[1]), float(pos[2])
        hs_2d = height_scan.reshape(11, 17)
        gz_2d = bz - 0.5 - hs_2d
        # Local floor plane reference (25th percentile under robot) removes baseline 0.03..0.13m floor mesh offset!
        floor_base = float(np.percentile(gz_2d, 25))

        tall_pts = []
        for iy, dy in enumerate(GY):
            for ix, dx in enumerate(GX):
                rel_h = float(gz_2d[iy, ix]) - floor_base
                if rel_h <= 0.165:
                    continue
                wx = bx + cy * float(dx) - sy * float(dy)
                wy = by + sy * float(dx) + cy * float(dy)
                if peer_xy is not None and (wx - float(peer_xy[0])) ** 2 + (wy - float(peer_xy[1])) ** 2 < 0.30:
                    continue
                tall_pts.append((wx, wy))

        if tall_pts:
            arr = np.asarray(tall_pts, dtype=np.float32)
            rr, cc = self.world_to_rc(arr[:, 0], arr[:, 1])
            ok = (rr >= 0) & (rr < self.h) & (cc >= 0) & (cc < self.w)
            if np.any(ok):
                cells = np.unique(rr[ok] * self.w + cc[ok])
                ru, cu = np.divmod(cells, self.w)
                self.obs3d_hits[ru, cu] = np.minimum(10, self.obs3d_hits[ru, cu] + 1)
                self.obs3d_latch[ru, cu] |= self.obs3d_hits[ru, cu] >= 3

    def hard_occupied_mask(self) -> np.ndarray:
        return self.wall_latch | (self.wall_seen & (self.wall_lo >= 0.95)) | self.obs3d_latch

    def free_space_mask(self) -> np.ndarray:
        hard = self.hard_occupied_mask()
        return self.wall_seen & (self.wall_lo <= -0.18) & (~hard)

    def low_debris_mask(self) -> np.ndarray:
        return self.debris_latch & (~self.hard_occupied_mask())

    def build_map_and_global_costmap(
        self, fire_zones: List[Tuple[float, float, float]]
    ) -> Tuple[np.ndarray, np.ndarray]:
        hard_occ = self.hard_occupied_mask()
        low_occ = self.debris_latch & (~hard_occ)
        seen = self.wall_seen | hard_occ | low_occ
        free = self.wall_seen & (self.wall_lo <= -0.18) & (~hard_occ) & (~low_occ)

        map_grid = np.full((self.h, self.w), -1, dtype=np.int8)
        map_grid[free] = 0
        map_grid[low_occ] = 65
        map_grid[hard_occ] = 100

        g_cost = np.full((self.h, self.w), -1, dtype=np.int8)
        g_cost[seen] = 0
        if np.any(seen):
            rs, cs = np.nonzero(seen)
            pad = 16
            r0, r1 = max(0, int(rs.min()) - pad), min(self.h, int(rs.max()) + pad + 1)
            c0, c1 = max(0, int(cs.min()) - pad), min(self.w, int(cs.max()) + pad + 1)

            sub_hard = hard_occ[r0:r1, c0:c1].copy()
            ys = self.oy + (np.arange(r0, r1, dtype=np.float32) + 0.5) * self.res
            xs = self.ox + (np.arange(c0, c1, dtype=np.float32) + 0.5) * self.res
            xx, yy = np.meshgrid(xs, ys)
            for fx, fy, fr in fire_zones:
                if (xs[0] - fr <= fx <= xs[-1] + fr) and (ys[0] - fr <= fy <= ys[-1] + fr):
                    sub_hard |= ((xx - fx) ** 2 + (yy - fy) ** 2) <= (fr * fr)

            sub_low = low_occ[r0:r1, c0:c1]
            sub_cost = np.where(seen[r0:r1, c0:c1], np.int8(0), np.int8(-1))

            if np.any(sub_low):
                low_buf = binary_dilation(sub_low, iterations=2)
                sub_cost = np.where(low_buf & (sub_cost >= 0), np.maximum(sub_cost, np.int8(45)), sub_cost)
                sub_cost[sub_low] = np.maximum(sub_cost[sub_low], np.int8(60))

            if np.any(sub_hard):
                # True Euclidean EDT inflation (0.20m inscribed + 0.35m soft halo) so 1.26m wide open human doorways
                # appear as wide, unmistakable ~0.56m open white passages in RViz2 without square-box swelling!
                edt_m = (distance_transform_edt(~sub_hard) * self.res).astype(np.float32)
                soft_mask = (edt_m > 0.20) & (edt_m <= 0.35)
                if np.any(soft_mask):
                    soft_vals = np.clip(70.0 - ((edt_m[soft_mask] - 0.20) / 0.15) * 42.0, 25.0, 70.0).astype(np.int8)
                    sub_cost[soft_mask] = np.maximum(sub_cost[soft_mask], soft_vals)
                sub_cost[edt_m <= 0.20] = 95
                sub_cost[sub_hard] = 100

            g_cost[r0:r1, c0:c1] = sub_cost

        return map_grid, g_cost

    def get_latched_obstacles_near(self, center_xy: np.ndarray, radius_m: float = 3.6) -> np.ndarray:
        cx, cy = float(center_xy[0]), float(center_xy[1])
        rad_c = int(math.ceil(radius_m * self.inv_res))
        gc = int(math.floor((cx - self.ox) * self.inv_res))
        gr = int(math.floor((cy - self.oy) * self.inv_res))
        r0, r1 = max(0, gr - rad_c), min(self.h, gr + rad_c + 1)
        c0, c1 = max(0, gc - rad_c), min(self.w, gc + rad_c + 1)
        if r0 >= r1 or c0 >= c1:
            return np.empty((0, 2), dtype=np.float32)

        sub = self.hard_occupied_mask()[r0:r1, c0:c1]
        if not np.any(sub):
            return np.empty((0, 2), dtype=np.float32)
        rs, cs = np.nonzero(sub)
        wx = self.ox + (c0 + cs.astype(np.float32) + 0.5) * self.res
        wy = self.oy + (r0 + rs.astype(np.float32) + 0.5) * self.res
        return np.column_stack([wx, wy]).astype(np.float32)

    def save_pgm_and_yaml(self, stem_path: Path, fire_zones: List[Tuple[float, float, float]], summary: dict) -> None:
        """Auto-save ROS 2 standard .pgm + .yaml map + exploration report JSON on completion."""
        stem_path.parent.mkdir(parents=True, exist_ok=True)
        occ, _ = self.build_map_and_global_costmap(fire_zones)
        # ROS map_server PGM convention (top-down flipud): free(0)->254, low_debris(65)->160, occ(100)->0, unk(-1)->205
        pgm = np.full(occ.shape, 205, dtype=np.uint8)
        pgm[occ == 0] = 254
        pgm[(occ > 0) & (occ < 90)] = 165
        pgm[occ >= 90] = 0
        pgm_flip = np.flipud(pgm)

        pgm_file = stem_path.with_suffix(".pgm")
        with open(pgm_file, "wb") as fh:
            fh.write(f"P5\n{self.w} {self.h}\n255\n".encode("ascii"))
            fh.write(pgm_flip.tobytes())

        yaml_file = stem_path.with_suffix(".yaml")
        yaml_file.write_text(
            f"image: {pgm_file.name}\n"
            f"mode: trinary\n"
            f"resolution: {self.res:.4f}\n"
            f"origin: [{self.ox:.3f}, {self.oy:.3f}, 0.0]\n"
            f"negate: 0\n"
            f"occupied_thresh: 0.65\n"
            f"free_thresh: 0.25\n",
            encoding="utf-8",
        )
        json_file = stem_path.with_name(stem_path.name + "_summary.json")
        json_file.write_text(json.dumps(summary, indent=2), encoding="utf-8")


def apply_lite_rtx_disaster_settings(max_blocks: int, enable_fire: bool) -> None:
    settings = carb.settings.get_settings()
    settings.set("/rtx/flow/enabled", bool(enable_fire))
    settings.set("/rtx/flow/pathTracingEnabled", False)
    settings.set("/rtx/flow/rayTracedReflectionsEnabled", False)
    settings.set("/rtx/flow/rayTracedShadowsEnabled", False)
    settings.set("/rtx/flow/rayTracedTranslucencyEnabled", bool(enable_fire))
    settings.set("/rtx/flow/maxBlocks", int(max_blocks))

    settings.set("/rtx/fog/enabled", True)
    settings.set("/rtx/fog/fogZup/enabled", True)
    settings.set_float_array("/rtx/fog/fogColor", [0.08, 0.055, 0.042])
    settings.set("/rtx/fog/fogColorIntensity", 1.10)
    settings.set("/rtx/fog/fogStartDist", 2.6)
    settings.set("/rtx/fog/fogEndDist", 24.0)
    settings.set("/rtx/fog/fogDistanceDensity", 0.45)
    settings.set("/rtx/fog/fogStartHeight", 3.4)
    settings.set("/rtx/fog/fogHeightDensity", 0.25)
    settings.set("/rtx/fog/fogHeightFalloff", 0.40)


def raycast_height_scan(sq, pos: np.ndarray, yaw: float, own_prim: str) -> np.ndarray:
    cy, sy = math.cos(yaw), math.sin(yaw)
    bx, by, bz = float(pos[0]), float(pos[1]), float(pos[2])
    out = np.empty(187, dtype=np.float32)
    idx = 0
    start_z = bz + 0.22
    for dy in GY:
        for dx in GX:
            wx = bx + cy * float(dx) - sy * float(dy)
            wy = by + sy * float(dx) + cy * float(dy)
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
            out[idx] = float(np.clip(bz - gz - 0.5, -1.0, 1.0))
            idx += 1
    return out


def raycast_volumetric_3d_separated(
    sq, pos: np.ndarray, yaw: float, own_prim: str
) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Overhead-safe 2-layer volumetric scan:
      - Layer 1 (z = 1.45 m): structural walls & open room doorways + free-space clearing up to 8.5m.
      - Layer 2 (z = 0.18, 0.34, 0.50 m + 0.75 deg forward frustum): Go2 body collision obstacles (boxes/carts/chairs/beds/walls),
        ignoring floating overhead ceiling slabs/I-beams that Go2 walks cleanly underneath!
    """
    ranges_all = np.full(SCAN_NUM_RAYS, math.inf, dtype=np.float32)
    high_wall_hits = []
    high_free_ends = []
    all_obs3d_hits = []
    live_close = []

    ox, oy = float(pos[0]), float(pos[1])
    floor_ref = max(0.0, min(0.12, float(pos[2]) - 0.38))

    for i, a_rel in enumerate(SCAN_ANGLES):
        ang = yaw + float(a_rel)
        dx, dy = math.cos(ang), math.sin(ang)
        best_all = SCAN_MAX_RANGE + 1.0
        min_body_d = SCAN_MAX_RANGE + 1.0

        # 1. Layer 2 FIRST: Go2 physical body collision layers (0.18, 0.34, 0.50 m above local floor)
        #    Used both to latch 3D body obstacles AND to occlude Layer 1 free-space rays so low furniture
        #    (0.20..0.65m overturned props) NEVER paints ghost free-space pockets behind blocked cracks!
        for z_off in BODY_OBS_Z_LAYERS:
            hit = sq.raycast_closest((ox, oy, floor_ref + z_off), (dx, dy, 0.0), SCAN_MAX_RANGE)
            if not hit["hit"]:
                continue
            col = hit.get("collision", "")
            if is_own_body(col, own_prim) or is_overhead_collapse(col):
                continue
            d = float(hit["distance"])
            if d < 0.20 or d > SCAN_MAX_RANGE:
                continue
            if d < best_all:
                best_all = d
            if not is_any_go2(col):
                if d < min_body_d:
                    min_body_d = d
                hx, hy = ox + d * dx, oy + d * dy
                all_obs3d_hits.append((hx, hy))
                if d <= 4.0:
                    live_close.append((hx, hy))
            elif d <= 4.0:
                live_close.append((ox + d * dx, oy + d * dy))

        # 2. Layer 1: High architectural wall & open doorway ray at z = 1.45 m, clipped by min_body_d!
        max_free_clear = min(8.5, max(0.0, min_body_d - 0.12)) if min_body_d <= SCAN_MAX_RANGE else 8.5
        hit_top = sq.raycast_closest((ox, oy, HIGH_WALL_Z), (dx, dy, 0.0), SCAN_MAX_RANGE)
        if not hit_top["hit"]:
            if max_free_clear >= 0.32:
                high_free_ends.append((ox + max_free_clear * dx, oy + max_free_clear * dy))
        else:
            col_t = hit_top.get("collision", "")
            dt = float(hit_top["distance"])
            if is_own_body(col_t, own_prim) or is_overhead_collapse(col_t):
                if max_free_clear >= 0.32:
                    high_free_ends.append((ox + max_free_clear * dx, oy + max_free_clear * dy))
            elif 0.20 <= dt <= SCAN_MAX_RANGE:
                if not is_any_go2(col_t):
                    high_wall_hits.append((ox + dt * dx, oy + dt * dy))
                    if dt < best_all:
                        best_all = dt
                    free_d = min(dt, max_free_clear)
                    if free_d >= 0.32:
                        high_free_ends.append((ox + free_d * dx, oy + free_d * dy))
                elif dt >= 0.45:
                    free_d = min(dt - 0.30, max_free_clear)
                    if free_d >= 0.32:
                        high_free_ends.append((ox + free_d * dx, oy + free_d * dy))

        if best_all <= SCAN_MAX_RANGE:
            ranges_all[i] = best_all

    # 3. Dense 0.75-deg forward frustum (+-54 deg, 6.5m) across Go2 body envelope (catches thin chair/cart legs!)
    for a_rel in FORWARD_DENSE_ANGLES:
        ang = yaw + float(a_rel)
        dx, dy = math.cos(ang), math.sin(ang)
        for z_off in FORWARD_DENSE_Z_LAYERS:
            hit = sq.raycast_closest((ox, oy, floor_ref + z_off), (dx, dy, 0.0), 6.5)
            if not hit["hit"]:
                continue
            col = hit.get("collision", "")
            if is_own_body(col, own_prim) or is_overhead_collapse(col):
                continue
            d = float(hit["distance"])
            if 0.20 <= d <= 6.5:
                hx, hy = ox + d * dx, oy + d * dy
                if not is_any_go2(col):
                    all_obs3d_hits.append((hx, hy))
                if d <= 4.0:
                    live_close.append((hx, hy))

    to_arr = lambda lst: np.asarray(lst, dtype=np.float32) if lst else np.empty((0, 2), dtype=np.float32)
    return (
        ranges_all,
        to_arr(high_wall_hits),
        to_arr(high_free_ends),
        to_arr(all_obs3d_hits),
        to_arr(live_close),
    )


GAZE_FOV_HALF_RAD = math.radians(36.0)
GAZE_RAY_OFFSETS = np.deg2rad(np.arange(-34.0, 34.01, 2.0, dtype=np.float32))


class ActivePanTiltController:
    """2-DoF Pan-Tilt Active Gaze Gimbal Controller (100% decoupled from locomotion RL & operator FollowCam).

    Behaviors:
      1. PEEK:<Room> — While walking past a doorway (<= 3.6m, lateral 18..105 deg), pans head smoothly into the
         doorway throat to inspect room interior obstacles/blockages without turning or stopping the body!
      2. LOOK_TURN   — Before turning a corner or entering a door (upcoming path heading change >= 16 deg at 1.2..2.2m),
         pans head ahead into the turn and tilts down (-23 deg) to preview floor obstacles before stepping there!
      3. WATCH_PEER / SCAN_FWD — Tracks nearby peer robot when idle or performs gentle stabilized forward floor scan.
    """

    def __init__(self, phase_offset: float = 0.0) -> None:
        self.pan: float = 0.0          # rad, relative to body yaw [-1.66, +1.66] (+-95 deg)
        self.tilt: float = -0.24       # rad, negative = pitched downward [-0.54, -0.10]
        self.mode: str = "SCAN_FWD"
        self.phase_offset: float = float(phase_offset)

    def update(
        self,
        sq,
        pos: np.ndarray,
        body_yaw: float,
        nav_mode: str,
        path_pts: List[Tuple[float, float]],
        path_idx: int,
        peer_xy: Optional[np.ndarray],
        visited_rooms: set,
        confirmed_blocked_rooms: set,
        sim_t: float,
        dt_s: float,
        locked_target_xyz: Optional[Tuple[float, float, float]] = None,
        locked_label: str = "",
    ) -> Tuple[float, float, str]:
        rx, ry = float(pos[0]), float(pos[1])
        head_z = float(pos[2]) + 0.16

        # 0. HIGHEST PRIORITY — Person Detection Gaze Lock (Item 3: STOP sweeping/rotating camera while estimating & reporting!)
        if locked_target_xyz is not None:
            lx, ly, lz = float(locked_target_xyz[0]), float(locked_target_xyz[1]), float(locked_target_xyz[2])
            d_xy = max(0.25, math.hypot(lx - rx, ly - ry))
            bear_l = math.atan2(ly - ry, lx - rx)
            rel_l = math.atan2(math.sin(bear_l - body_yaw), math.cos(bear_l - body_yaw))
            tgt_pan = float(np.clip(rel_l, -math.radians(95.0), math.radians(95.0)))
            pitch_l = math.atan2((lz + 0.35) - head_z, d_xy)
            tgt_tilt = float(np.clip(pitch_l, -math.radians(30.0), -math.radians(6.0)))

            # Freeze rotation completely inside +-2.5 deg deadband so camera stays rock-steady on detected person!
            err_p = tgt_pan - self.pan
            err_t = tgt_tilt - self.tilt
            if abs(err_p) > math.radians(2.5):
                self.pan = float(np.clip(self.pan + np.clip(err_p * 0.45, -1.10 * dt_s, 1.10 * dt_s), -math.radians(95.0), math.radians(95.0)))
            if abs(err_t) > math.radians(2.5):
                self.tilt = float(np.clip(self.tilt + np.clip(err_t * 0.45, -0.90 * dt_s, 0.90 * dt_s), -math.radians(32.0), -math.radians(6.0)))
            self.mode = locked_label or "LOCK_PERSON"
            return self.pan, self.tilt, self.mode

        tgt_pan = 0.0
        tgt_tilt = -0.24
        tgt_mode = "SCAN_FWD"
        picked = False

        # 1. Room-Interior Panoramic Search (when physically inside a room, sweep +-62 deg -> 196 deg total FoV so
        #    people/medical staff placed in ANY corner of the room are reliably spotted, then Priority 0 locks gaze!)
        for rname, _dp, _dfx, _dfy, room_x, room_y, _cx, _cy, _odeg, is_ent in rec.HOSPITAL_DOOR_SPECS:
            if not is_ent:
                continue
            if math.hypot(rx - room_x, ry - room_y) < 2.05:
                tgt_pan = math.radians(62.0) * math.sin(2.6 * sim_t + self.phase_offset)
                tgt_tilt = -math.radians(11.0)
                tgt_mode = f"SCAN_ROOM:{rname}"
                picked = True
                break

        # 2. Doorway Peeking (look inside adjacent room doorways from the hallway without entering!)
        best_door_d = 3.65
        if not picked:
            for rname, _dp, dfx, dfy, room_x, room_y, _cx, _cy, _odeg, _is_ent in rec.HOSPITAL_DOOR_SPECS:
                if rname in visited_rooms:
                    continue
                d_door = math.hypot(dfx - rx, dfy - ry)
                max_d = 2.35 if (rname in confirmed_blocked_rooms) else 3.60
                if d_door > max_d or d_door < 0.55 or d_door >= best_door_d:
                    continue
                # Aim gaze 0.70m inside the doorway toward room interior
                look_x = 0.58 * dfx + 0.42 * room_x
                look_y = 0.58 * dfy + 0.42 * room_y
                bear = math.atan2(look_y - ry, look_x - rx)
                rel = math.atan2(math.sin(bear - body_yaw), math.cos(bear - body_yaw))
                if abs(rel) < math.radians(16.0) or abs(rel) > math.radians(102.0):
                    continue
                # Quick LOS check to doorframe so robot doesn't stare at a solid wall from the wrong corridor
                ux, uy = (dfx - rx) / d_door, (dfy - ry) / d_door
                h_los = sq.raycast_closest((rx, ry, max(1.25, head_z)), (ux, uy, 0.0), max(0.3, d_door - 0.28))
                if h_los["hit"]:
                    col_l = h_los.get("collision", "")
                    if (not is_any_go2(col_l)) and (not is_overhead_collapse(col_l)) and ("Barricade_" not in col_l):
                        continue
                best_door_d = d_door
                tgt_pan = float(np.clip(rel, -math.radians(95.0), math.radians(95.0)))
                tgt_tilt = -math.radians(12.0)
                tgt_mode = f"PEEK:{rname}"
                picked = True

        # 2. Look-Before-Turn Corner & Floor Preview (lead upcoming path curvature & tilt down at floor!)
        if (not picked) and nav_mode in ("EXPLORE", "RVIZ_GOAL") and len(path_pts) > path_idx + 1:
            preview_wp = None
            for wx, wy in path_pts[path_idx:]:
                d_w = math.hypot(wx - rx, wy - ry)
                if 1.15 <= d_w <= 2.25:
                    preview_wp = (wx, wy)
                    if d_w >= 1.65:
                        break
            if preview_wp is None:
                preview_wp = path_pts[min(len(path_pts) - 1, path_idx + 4)]
            bear_t = math.atan2(preview_wp[1] - ry, preview_wp[0] - rx)
            rel_t = math.atan2(math.sin(bear_t - body_yaw), math.cos(bear_t - body_yaw))
            if abs(rel_t) >= math.radians(16.0):
                tgt_pan = float(np.clip(1.18 * rel_t, -math.radians(88.0), math.radians(88.0)))
                tgt_tilt = -math.radians(23.0)
                tgt_mode = "LOOK_TURN"
                picked = True

        # 3. Idle peer-watch or active forward floor sweep
        if not picked:
            if nav_mode not in ("EXPLORE", "RVIZ_GOAL"):
                if peer_xy is not None:
                    dp = math.hypot(float(peer_xy[0]) - rx, float(peer_xy[1]) - ry)
                    if 0.6 < dp < 4.8:
                        pb = math.atan2(float(peer_xy[1]) - ry, float(peer_xy[0]) - rx)
                        pr = math.atan2(math.sin(pb - body_yaw), math.cos(pb - body_yaw))
                        if abs(pr) <= math.radians(95.0):
                            tgt_pan = float(np.clip(pr, -math.radians(85.0), math.radians(85.0)))
                            tgt_tilt = -math.radians(13.0)
                            tgt_mode = "WATCH_PEER"
                            picked = True
                if not picked:
                    tgt_pan = math.radians(18.0) * math.sin(1.25 * sim_t + self.phase_offset)
                    tgt_tilt = -math.radians(13.0)
                    tgt_mode = "WATCH_IDLE"
            else:
                tgt_pan = math.radians(13.0) * math.sin(2.1 * sim_t + self.phase_offset)
                tgt_tilt = -math.radians(16.0)
                tgt_mode = "SCAN_FWD"

        # Smooth motorized gimbal slew-rate & first-order damping (<= 1.85 rad/s -> zero TF smear!)
        max_dp = 1.85 * dt_s
        max_dt = 1.40 * dt_s
        alpha = 1.0 - math.exp(-max(0.0, dt_s) / 0.14)
        step_p = float(np.clip((tgt_pan - self.pan) * max(alpha, 0.35), -max_dp, max_dp))
        step_t = float(np.clip((tgt_tilt - self.tilt) * max(alpha, 0.35), -max_dt, max_dt))
        self.pan = float(np.clip(self.pan + step_p, -math.radians(95.0), math.radians(95.0)))
        self.tilt = float(np.clip(self.tilt + step_t, -math.radians(32.0), -math.radians(8.0)))
        self.mode = tgt_mode
        return self.pan, self.tilt, self.mode


def raycast_active_gaze_frustum(
    sq, pos: np.ndarray, gaze_yaw: float, gaze_tilt: float, own_prim: str
) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Cast directional active-gaze depth & floor-preview fan along the pan-tilt camera's current line of sight!

    Allows peeking into adjacent doorways without entering AND detecting floor obstacles around corners before turning!
    """
    ox = float(pos[0]) + 0.21 * math.cos(gaze_yaw)
    oy = float(pos[1]) + 0.21 * math.sin(gaze_yaw)
    floor_ref = max(0.0, min(0.12, float(pos[2]) - 0.38))
    cam_z = float(pos[2]) + 0.16

    gaze_wall_hits = []
    gaze_free_ends = []
    gaze_obs_hits = []

    for a_off in GAZE_RAY_OFFSETS:
        ang = gaze_yaw + float(a_off)
        dx, dy = math.cos(ang), math.sin(ang)
        min_b = 7.8

        # Body-height obstacle rays along gaze cone (peeks inside rooms & around upcoming corners!)
        for z_off in (0.18, 0.38):
            hb = sq.raycast_closest((ox, oy, floor_ref + z_off), (dx, dy, 0.0), 7.5)
            if hb["hit"]:
                cb = hb.get("collision", "")
                if (not is_own_body(cb, own_prim)) and (not is_overhead_collapse(cb)) and (not is_any_go2(cb)):
                    db = float(hb["distance"])
                    if 0.18 <= db <= 7.5:
                        if db < min_b:
                            min_b = db
                        gaze_obs_hits.append((ox + db * dx, oy + db * dy))

        # High doorway/interior free-space ray clipped by body obstacles
        ht = sq.raycast_closest((ox, oy, HIGH_WALL_Z), (dx, dy, 0.0), 7.5)
        max_f = min(7.2, max(0.0, min_b - 0.12))
        if not ht["hit"]:
            if max_f >= 0.35:
                gaze_free_ends.append((ox + max_f * dx, oy + max_f * dy))
        else:
            ct = ht.get("collision", "")
            dt = float(ht["distance"])
            if is_own_body(ct, own_prim) or is_overhead_collapse(ct):
                if max_f >= 0.35:
                    gaze_free_ends.append((ox + max_f * dx, oy + max_f * dy))
            elif 0.18 <= dt <= 7.5 and (not is_any_go2(ct)):
                gaze_wall_hits.append((ox + dt * dx, oy + dt * dy))
                fd = min(dt, max_f)
                if fd >= 0.35:
                    gaze_free_ends.append((ox + fd * dx, oy + fd * dy))

        # Downward tilted floor-preview ray (checks 0.6..2.4m floor ahead of turn for >16cm discrete steps/obstacles!)
        pitch_eff = min(-0.22, float(gaze_tilt))
        cp, sp = math.cos(pitch_eff), math.sin(pitch_eff)
        hf = sq.raycast_closest((ox, oy, cam_z), (dx * cp, dy * cp, sp), 3.0)
        if hf["hit"]:
            cf = hf.get("collision", "")
            if (not is_own_body(cf, own_prim)) and (not is_any_go2(cf)) and (not is_overhead_collapse(cf)):
                hz = float(hf["position"][2])
                if hz - floor_ref > 0.175:
                    gaze_obs_hits.append((float(hf["position"][0]), float(hf["position"][1])))

    to_a = lambda lst: np.asarray(lst, dtype=np.float32) if lst else np.empty((0, 2), dtype=np.float32)
    return to_a(gaze_wall_hits), to_a(gaze_free_ends), to_a(gaze_obs_hits)


def build_local_costmap_from_persistent(
    mapper: PersistentTwoLayerMapper,
    pos: np.ndarray,
    fire_zones: List[Tuple[float, float, float]],
    peer_xy: Optional[np.ndarray],
    grid_n: int = 96,
    res_m: float = 0.05,
) -> Tuple[np.ndarray, float, float]:
    half = 0.5 * grid_n * res_m
    ox = float(pos[0]) - half
    oy = float(pos[1]) - half
    cost = np.zeros((grid_n, grid_n), dtype=np.int8)

    latched_near = mapper.get_latched_obstacles_near(pos[:2], radius_m=half + 0.45)
    if len(latched_near) > 0:
        lethal_mask = np.zeros((grid_n, grid_n), dtype=bool)
        cs = ((latched_near[:, 0] - ox) / res_m).astype(np.int32)
        rs = ((latched_near[:, 1] - oy) / res_m).astype(np.int32)
        valid = (rs >= 0) & (rs < grid_n) & (cs >= 0) & (cs < grid_n)
        lethal_mask[rs[valid], cs[valid]] = True
        if np.any(lethal_mask):
            infl_hard = binary_dilation(lethal_mask, iterations=4)  # 0.20m doorway-safe inscribed inflation
            infl_soft = binary_dilation(infl_hard, iterations=5)
            cost[infl_soft] = np.maximum(cost[infl_soft], 68)
            cost[infl_hard] = 95
            cost[lethal_mask] = 100

    ys = oy + (np.arange(grid_n, dtype=np.float32) + 0.5) * res_m
    xs = ox + (np.arange(grid_n, dtype=np.float32) + 0.5) * res_m
    xx, yy = np.meshgrid(xs, ys)
    for fx, fy, fr in fire_zones:
        if abs(fx - float(pos[0])) > half + fr + 0.6 or abs(fy - float(pos[1])) > half + fr + 0.6:
            continue
        dist = np.hypot(xx - fx, yy - fy)
        cost[dist <= fr] = 100
        ring = (dist > fr) & (dist <= fr + 0.45)
        cost[ring] = np.maximum(cost[ring], 80)

    if peer_xy is not None:
        dp = np.hypot(xx - float(peer_xy[0]), yy - float(peer_xy[1]))
        cost[dp <= 0.42] = 100
        cost[(dp > 0.42) & (dp <= 0.72)] = np.maximum(cost[(dp > 0.42) & (dp <= 0.72)], 80)

    return cost, ox, oy


def path_blocked_by_obstacles(
    path_pts: List[Tuple[float, float]],
    start_idx: int,
    obs_world: np.ndarray,
    clearance_m: float = 0.20,
) -> bool:
    if len(obs_world) == 0 or start_idx >= len(path_pts):
        return False
    end_i = min(len(path_pts), start_idx + 18)
    c2 = clearance_m * clearance_m
    for wx, wy in path_pts[start_idx:end_i]:
        dx = obs_world[:, 0] - wx
        dy = obs_world[:, 1] - wy
        if float(np.min(dx * dx + dy * dy)) < c2:
            return True
    return False


def compute_dwa_doorway_pivot_command(
    pos: np.ndarray,
    yaw: float,
    lookahead_xy: np.ndarray,
    final_goal_xy: np.ndarray,
    height_scan: np.ndarray,
    proj_gravity: np.ndarray,
    persistent_and_live_obs_w: np.ndarray,
    fire_zones: List[Tuple[float, float, float]],
    peer_xy: Optional[np.ndarray],
    prev_vx: float,
    backup_timer: float,
    pivoting_state: bool,
    pivot_dir: float,
    speed_scale: float,
    arrival_tol_m: float = 0.36,
) -> Tuple[np.ndarray, str, float, bool, float]:
    """Doorway-accurate oriented-box DWA + Sign-Locked Hysteresis In-Place Pivot / K-Turn."""
    dist_final = float(np.linalg.norm(final_goal_xy - pos[:2]))
    if dist_final < arrival_tol_m:
        return np.zeros(3, dtype=np.float32), "GOAL_REACHED", 0.0, False, 0.0

    pts_list = []
    if len(persistent_and_live_obs_w) > 0:
        pts_list.append(persistent_and_live_obs_w)
    if peer_xy is not None and float(np.linalg.norm(peer_xy - pos[:2])) < 3.5:
        angs = np.linspace(0.0, 2.0 * math.pi, 10, endpoint=False)
        ring = np.column_stack([float(peer_xy[0]) + 0.22 * np.cos(angs), float(peer_xy[1]) + 0.22 * np.sin(angs)])
        pts_list.append(ring.astype(np.float32))
    obs_all = np.vstack(pts_list) if pts_list else np.empty((0, 2), dtype=np.float32)

    rx0, ry0 = float(pos[0]), float(pos[1])
    cy0, sy0 = math.cos(yaw), math.sin(yaw)

    # Measure true front and rear clearance in Go2 body frame (half-width 0.22m)
    front_clear = 2.5
    rear_clear = 2.5
    left_min = 2.5
    right_min = 2.5
    if len(obs_all) > 0:
        rel_x = obs_all[:, 0] - rx0
        rel_y = obs_all[:, 1] - ry0
        bx0 = cy0 * rel_x + sy0 * rel_y
        by0 = -sy0 * rel_x + cy0 * rel_y
        f_mask = (bx0 > 0.12) & (np.abs(by0) < 0.28)
        if np.any(f_mask):
            front_clear = float(np.min(bx0[f_mask]))
        r_mask = (bx0 < -0.12) & (np.abs(by0) < 0.26)
        if np.any(r_mask):
            rear_clear = float(np.min(-bx0[r_mask]))
        l_mask = (np.abs(bx0) < 0.36) & (by0 > 0.0)
        if np.any(l_mask):
            left_min = float(np.min(by0[l_mask]))
        rt_mask = (np.abs(bx0) < 0.36) & (by0 < 0.0)
        if np.any(rt_mask):
            right_min = float(np.min(-by0[rt_mask]))

    front_grid = height_scan.reshape(11, 17)[:, 9:]
    front_std = float(np.std(front_grid))
    tilt = float(np.linalg.norm(proj_gravity[:2]))

    # True doorway requires BOTH left AND right doorjambs close (< 0.72m for 1.26m human doorways), NEVER a single wall!
    in_doorway = (left_min < 0.72) and (right_min < 0.72)
    if in_doorway:
        # Smooth centered trot while threading 1.26m room doorway
        gait_mode = "DOORWAY_PASS"
        v_cap = 0.95
    elif front_std > 0.034 or tilt > 0.16:
        gait_mode = "ROUGH_NORMAL" if front_std > 0.068 else "ROUGH_FAST"
        v_cap = min(1.75, (0.68 if gait_mode == "ROUGH_NORMAL" else 1.18) * min(speed_scale, 1.45))
    else:
        if dist_final > 2.2:
            gait_mode = "FLAT_SPRINT"
            v_cap = min(2.35, 1.62 * speed_scale)
        else:
            gait_mode = "FLAT_NORMAL"
            v_cap = min(1.40, 0.90 * speed_scale)

    if dist_final < 1.0:
        v_cap = min(v_cap, max(0.34, 0.82 * dist_final))

    to_la = lookahead_xy - pos[:2]
    if float(np.linalg.norm(to_la)) < 0.12:
        to_la = final_goal_xy - pos[:2]
    target_yaw = math.atan2(float(to_la[1]), float(to_la[0]))
    yaw_err = math.atan2(math.sin(target_yaw - yaw), math.cos(target_yaw - yaw))

    if backup_timer > 0.0:
        wz_esc = 0.85 if yaw_err >= 0.0 else -0.85
        vx_esc = -0.34 if rear_clear > 0.42 else 0.34
        return np.array([vx_esc, 0.0, wz_esc], dtype=np.float32), "BACKUP_ESCAPE", max(0.0, backup_timer - 0.02), False, 0.0

    # Hysteresis Stepping-Arc / 3-Point K-Turn Gate (Plan A: NEVER sends vx=0 where rough_fast freezes!)
    # Enters at |yaw_err| > 53 deg (0.92 rad), exits cleanly at < 19 deg (0.34 rad)
    if pivoting_state:
        still_pivoting = abs(yaw_err) > 0.34
    else:
        still_pivoting = abs(yaw_err) > 0.92

    if still_pivoting:
        if abs(yaw_err) > 1.92:
            cur_dir = pivot_dir if abs(pivot_dir) > 0.5 else (1.0 if yaw_err >= 0.0 else -1.0)
        else:
            cur_dir = 1.0 if yaw_err >= 0.0 else -1.0
        wz_mag = float(np.clip(1.15 * abs(yaw_err), 0.55, 0.92))
        wz_turn = cur_dir * wz_mag

        # Hysteresis on forward vs reverse K-turn using prev_vx sign so legs keep rhythmic trot cadence:
        was_reversing = prev_vx < -0.05
        if was_reversing:
            use_reverse = (front_clear < 0.78) and (rear_clear > 0.40)
        else:
            use_reverse = (front_clear < 0.56) and (rear_clear > 0.48)

        if use_reverse:
            return np.array([-0.32, 0.0, wz_turn], dtype=np.float32), "KTURN_REV", 0.0, True, cur_dir
        return np.array([0.38, 0.0, wz_turn], dtype=np.float32), "ARC_TURN", 0.0, True, cur_dir

    w_cands = np.linspace(-1.00, 1.00, 11, dtype=np.float32)
    v_high = float(np.clip(v_cap, 0.36, 2.25))
    v_mid = max(0.38, 0.58 * v_high)
    candidates = [(v_high, float(w)) for w in w_cands] + [(v_mid, float(w)) for w in w_cands[::2]]

    # Right-hand peer passing bias in corridors
    peer_right_bias = 0.0
    if peer_xy is not None:
        dp_vec = peer_xy - pos[:2]
        dp_d = float(np.linalg.norm(dp_vec))
        if dp_d < 2.4:
            p_bear = math.atan2(
                math.sin(math.atan2(float(dp_vec[1]), float(dp_vec[0])) - yaw),
                math.cos(math.atan2(float(dp_vec[1]), float(dp_vec[0])) - yaw),
            )
            if abs(p_bear) < 0.75:
                peer_right_bias = 0.25  # favor negative cw (steer right)

    best_score = 1e9
    best_cmd = None

    for cv, cw in candidates:
        cv_eff = max(0.34, min(cv, 1.30 / max(abs(cw), 0.35)))
        tx, ty, tyaw = rx0, ry0, yaw
        min_clear = 2.5
        min_la_dist = math.hypot(float(lookahead_xy[0]) - rx0, float(lookahead_xy[1]) - ry0)
        collided = False

        for _ in range(6):
            tx += cv_eff * math.cos(tyaw) * 0.13
            ty += cv_eff * math.sin(tyaw) * 0.13
            tyaw += cw * 0.13
            d_la_step = math.hypot(float(lookahead_xy[0]) - tx, float(lookahead_xy[1]) - ty)
            if d_la_step < min_la_dist:
                min_la_dist = d_la_step
            if len(obs_all) > 0:
                ct, st = math.cos(tyaw), math.sin(tyaw)
                dx = obs_all[:, 0] - tx
                dy = obs_all[:, 1] - ty
                bx = ct * dx + st * dy
                by = -st * dx + ct * dy
                # Oriented rectangular Go2 body footprint (0.62m x 0.36m -> fits cleanly through 0.70m+ doorways!)
                if np.any((np.abs(bx) < 0.31) & (np.abs(by) < 0.182)):
                    collided = True
                    break
                d_near = float(np.sqrt(np.min(dx * dx + dy * dy)))
                if d_near < min_clear:
                    min_clear = d_near
            for fx, fy, fr in fire_zones:
                if math.hypot(tx - fx, ty - fy) < fr + 0.08:
                    collided = True
                    break
            if collided:
                break

        if collided:
            continue

        # Score closest approach along rollout + final heading alignment + wide-corridor centering potential!
        end_hdg = abs(math.atan2(math.sin(target_yaw - tyaw), math.cos(target_yaw - tyaw)))
        if in_doorway:
            prox_cost = max(0.0, (0.42 - min_clear)) * 3.2
        else:
            prox_cost = max(0.0, (0.68 - min_clear)) * 3.4 + max(0.0, (1.35 - min_clear)) * 0.95
        speed_bonus = -0.38 * cv_eff
        pass_pen = peer_right_bias * max(0.0, cw)
        score = 1.90 * min_la_dist + 0.95 * end_hdg + prox_cost + speed_bonus + 0.16 * abs(cw) + pass_pen
        if score < best_score:
            best_score = score
            best_cmd = (cv_eff, cw)

    if best_cmd is None:
        cur_dir = pivot_dir if abs(pivot_dir) > 0.5 else (1.0 if yaw_err >= 0.0 else -1.0)
        wz_esc = cur_dir * 0.85
        if rear_clear > 0.45:
            return np.array([-0.34, 0.0, wz_esc], dtype=np.float32), "BACKUP_ESCAPE", 0.55, False, cur_dir
        return np.array([0.36, 0.0, wz_esc], dtype=np.float32), "ARC_TURN", 0.0, True, cur_dir

    tgt_vx, tgt_wz = float(best_cmd[0]), float(best_cmd[1])
    base_prev = max(0.34, prev_vx) if prev_vx > 0.05 else 0.34
    vx_out = max(0.34, 0.68 * base_prev + 0.32 * tgt_vx)
    return np.array([vx_out, 0.0, tgt_wz], dtype=np.float32), gait_mode, 0.0, False, 0.0


def main() -> None:
    torch.set_num_threads(2)
    apply_lite_rtx_disaster_settings(ARGS.max_flow_blocks, enable_fire=not ARGS.no_fire)

    ctx = omni.usd.get_context()
    print(
        f"[VISUAL v4] Opening {HOSPITAL_DISASTER_USD}\n"
        f"  policy={ARGS.policy} | speed_scale={ARGS.speed_scale:.2f} | auto_explore={not ARGS.no_auto_explore}",
        flush=True,
    )
    ctx.open_stage(HOSPITAL_DISASTER_USD)
    for _ in range(6):
        simulation_app.update()
    apply_lite_rtx_disaster_settings(ARGS.max_flow_blocks, enable_fire=not ARGS.no_fire)

    stage = ctx.get_stage()
    patch_stats = hospital_patch.apply_all_hospital_patches(stage, floor_z=0.0, fix_spine=False)
    print(f"[VISUAL v4] Hospital collider patch applied: {patch_stats}", flush=True)

    fire_lights = []
    emergency_lights = []
    flow_emitters = []  # (fx, fy, enabled_attr) for dynamic proximity streaming so nearby fires 100% render flames!
    fire_zones: List[Tuple[float, float, float]] = []
    discovered_fire_mask: List[bool] = []

    if stage:
        for prim in stage.Traverse():
            pstr = str(prim.GetPath())
            if pstr.startswith("/World/Hospital/"):
                if prim.IsA(UsdLux.LightAPI) or "Light" in prim.GetTypeName():
                    inten = prim.GetAttribute("inputs:intensity") or prim.GetAttribute("intensity")
                    if inten and inten.IsValid():
                        val = inten.Get()
                        if isinstance(val, (int, float)) and val > 25.0:
                            inten.Set(float(val) * 0.12)

        fire_zones, layout_stats = rec.apply_balanced_room_and_corridor_layout(
            stage, [SPAWN_1_POS, SPAWN_2_POS]
        )
        discovered_fire_mask = [False] * len(fire_zones)
        print(f"[VISUAL v4] Balanced room & corridor layout configured: {layout_stats}", flush=True)

        xf_post = UsdGeom.XformCache()
        flow_root = stage.GetPrimAtPath("/World/Disaster/FlowFire")
        if flow_root and flow_root.IsValid():
            for child in flow_root.GetChildren():
                if child.GetName().startswith("Fire_"):
                    en_attr = child.GetAttribute("enabled")
                    if en_attr and en_attr.IsValid():
                        t_em = xf_post.GetLocalToWorldTransform(child).ExtractTranslation()
                        flow_emitters.append((float(t_em[0]), float(t_em[1]), en_attr))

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

        if not ARGS.no_people:
            assets_root = get_assets_root_path() or ""
            spawned_medics = yrc.spawn_hospital_medical_staff(stage, assets_root, custom_spec=ARGS.people)
            print(f"[VISUAL v4] Spawned {len(spawned_medics)} posed Hospital Survivors (Scout->Supply flow): {spawned_medics}", flush=True)

    yolo_detector = None
    yolo_w_path = Path(ARGS.yolo_weights)
    if yolo_w_path.exists():
        yolo_detector = yrc.Yolo11PersonDetector(yolo_w_path, imgsz=416, conf_thresh=ARGS.yolo_conf, use_cuda=True)
        print(f"[YOLO11n] Loaded person-only detector ({yolo_w_path.name}, conf>={ARGS.yolo_conf:.2f}, device={yolo_detector.device})", flush=True)
    else:
        print(f"[YOLO11n WARN] Weights not found at {yolo_w_path}; running without YOLO.", flush=True)
    victim_mgr = yrc.GazeLockVictimManager(merge_radius_m=1.85, confirm_hits=4, min_lock_s=0.95, post_report_hold_s=1.0)

    world = World(stage_units_in_meters=1.0, physics_dt=1.0 / 200.0, rendering_dt=1.0 / 50.0)
    robots: List[Dict] = []
    specs = [
        ("go2_1", "/World/Go2_1", SPAWN_1_POS, SPAWN_1_YAW, (0.15, 1.0, 0.35)),
        ("go2_2", "/World/Go2_2", SPAWN_2_POS, SPAWN_2_YAW, (0.10, 0.82, 1.0)),
    ]
    for ns, prim_p, spos, syaw, color_rgb in specs:
        add_reference_to_stage(GO2_TRAIN_USD, prim_p)
        art = SingleArticulation(
            prim_path=prim_p,
            name=ns,
            position=spos.copy(),
            orientation=yaw_to_quat_wxyz(syaw),
        )
        world.scene.add(art)
        for prim in stage.Traverse():
            if prim.IsA(UsdPhysics.RevoluteJoint) and is_own_body(str(prim.GetPath()), prim_p):
                drv = UsdPhysics.DriveAPI.Get(prim, "angular")
                if drv:
                    drv.CreateTypeAttr("force")
        friction_utils.apply_train_friction(
            stage,
            prim_p,
            static=0.85,
            dynamic=0.65,
            material_path=f"/World/PhysicsMaterials/go2_train_friction_{ns}",
            foot_only=True,
        )
        robots.append({
            "ns": ns,
            "prim": prim_p,
            "art": art,
            "spawn_pos": spos,
            "spawn_yaw": syaw,
            "rgb": color_rgb,
            "cam_smoother": FollowCamSmoother(spos[0], spos[1], syaw, back=1.25, up=0.58, look_z=0.12, tau=0.20),
            "cam_z": float(spos[2]),
            "gaze_ctrl": ActivePanTiltController(phase_offset=0.0 if ns == "go2_1" else 1.7),
            "head_pan": 0.0,
            "head_tilt": -0.24,
            "gaze_mode": "SCAN_FWD",
            "stand_gate": StandStillGate(wake_s=0.12, sleep_s=0.25, hold_delay_s=0.12),
            "breadcrumbs": [(float(spos[0]), float(spos[1]))],
            "trail": deque([(float(spos[0]), float(spos[1]), float(syaw))], maxlen=16),
            "recoveries": 0,
            "nav": {
                "mode": "EXPLORE" if (ns == "go2_1" and not ARGS.no_auto_explore) else "STANDBY",
                "goal": None,
                "raw_goal": None,
                "goal_hold_until": 0.0,
                "path_pts": [],
                "path_idx": 0,
                "prev_vx": 0.0,
                "gait_mode": "STANDBY",
                "replan_needed": True,
                "last_replan_t": -10.0,
                "backup_timer": 0.0,
                "pivoting": False,
                "pivot_dir": 0.0,
                "stuck_anchor_xy": (float(spos[0]), float(spos[1])),
                "stuck_anchor_yaw": float(syaw),
                "stuck_anchor_t": 0.0,
                "escape_until_t": 0.0,
                "escape_count": 0,
            },
            "live_close_w": np.empty((0, 2), dtype=np.float32),
        })

    match_items = physx_match.parse_items("ext_forces,damping,depenetration,solver")
    physx_match.apply_scene(stage, world.get_physics_context().prim_path, match_items)
    for r in robots:
        physx_match.apply_robot(stage, r["prim"], match_items)

    # Create zero-mass, zero-collider visual 2-DoF Pan-Tilt Sensor Turrets + Gimbal-Stabilized 1st-Person Cameras!
    HEAD_CAM_W, HEAD_CAM_H = 320, 200
    turret_body_mat = UsdShade.Material.Define(stage, "/World/Looks/GimbalDarkMetal")
    tb_sh = UsdShade.Shader.Define(stage, "/World/Looks/GimbalDarkMetal/Shader")
    tb_sh.CreateIdAttr("UsdPreviewSurface")
    tb_sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(0.11, 0.12, 0.14))
    tb_sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(0.78)
    tb_sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.28)
    turret_body_mat.CreateSurfaceOutput().ConnectToSource(tb_sh.ConnectableAPI(), "surface")

    for r in robots:
        ns = r["ns"]
        cr, cg, cb = r["rgb"]
        visor_mat = UsdShade.Material.Define(stage, f"/World/Looks/GimbalVisor_{ns}")
        vs_sh = UsdShade.Shader.Define(stage, f"/World/Looks/GimbalVisor_{ns}/Shader")
        vs_sh.CreateIdAttr("UsdPreviewSurface")
        vs_sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(cr * 0.2, cg * 0.2, cb * 0.2))
        vs_sh.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(cr * 2.2, cg * 2.2, cb * 2.2))
        vs_sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.15)
        visor_mat.CreateSurfaceOutput().ConnectToSource(vs_sh.ConnectableAPI(), "surface")

        rig_base_path = f"/World/HeadRig_{ns}"
        rig_base = UsdGeom.Xform.Define(stage, rig_base_path)
        r["head_base_xf"] = UsdGeom.XformCommonAPI(rig_base)

        ped = UsdGeom.Cylinder.Define(stage, f"{rig_base_path}/NeckPedestal")
        ped.CreateRadiusAttr(0.026)
        ped.CreateHeightAttr(0.055)
        ped.CreateAxisAttr("Z")
        UsdGeom.XformCommonAPI(ped).SetTranslate(Gf.Vec3d(0.0, 0.0, -0.028))
        UsdShade.MaterialBindingAPI.Apply(ped.GetPrim()).Bind(turret_body_mat)

        pod_xform = UsdGeom.Xform.Define(stage, f"{rig_base_path}/GimbalPod")
        r["head_pod_xf"] = UsdGeom.XformCommonAPI(pod_xform)

        pod_box = UsdGeom.Cube.Define(stage, f"{rig_base_path}/GimbalPod/Housing")
        pod_box.CreateSizeAttr(1.0)
        UsdGeom.XformCommonAPI(pod_box).SetScale(Gf.Vec3f(0.105, 0.125, 0.070))
        UsdShade.MaterialBindingAPI.Apply(pod_box.GetPrim()).Bind(turret_body_mat)

        visor = UsdGeom.Cube.Define(stage, f"{rig_base_path}/GimbalPod/VisorLED")
        visor.CreateSizeAttr(1.0)
        v_xf = UsdGeom.XformCommonAPI(visor)
        v_xf.SetTranslate(Gf.Vec3d(0.054, 0.0, 0.0))
        v_xf.SetScale(Gf.Vec3f(0.008, 0.098, 0.036))
        UsdShade.MaterialBindingAPI.Apply(visor.GetPrim()).Bind(visor_mat)

        hcam_path = f"/World/HeadCam_{ns}"
        hcam = UsdGeom.Camera.Define(stage, hcam_path)
        hcam.CreateFocalLengthAttr(16.5)
        hcam.CreateHorizontalApertureAttr(20.955)
        hcam.CreateClippingRangeAttr(Gf.Vec2f(0.08, 45.0))
        r["head_cam_op"] = hcam.AddTransformOp()
        r["cam_pose_basis"] = (
            np.array([float(r["spawn_pos"][0]), float(r["spawn_pos"][1]), 0.60], dtype=np.float64),
            np.array([0.0, -1.0, 0.0], dtype=np.float64),
            np.array([0.0, 0.0, 1.0], dtype=np.float64),
            np.array([1.0, 0.0, 0.0], dtype=np.float64),
        )
        if (not ARGS.headless) or ARGS.enable_yolo_headless:
            rp_head = replicator.create.render_product(hcam_path, (HEAD_CAM_W, HEAD_CAM_H))
            ann_rgb = replicator.AnnotatorRegistry.get_annotator("rgb")
            ann_depth = replicator.AnnotatorRegistry.get_annotator("distance_to_image_plane")
            ann_rgb.attach([rp_head])
            ann_depth.attach([rp_head])
            r["head_rgb_annot"] = ann_rgb
            r["head_depth_annot"] = ann_depth
        else:
            r["head_rgb_annot"] = None
            r["head_depth_annot"] = None

    cam_paths = {
        "go2_1": "/World/FollowCam_Go2_1",
        "go2_2": "/World/FollowCam_Go2_2",
        "dual": "/World/FollowCam_Dual",
    }
    cam_ops = {}
    for key, cpath in cam_paths.items():
        cam = UsdGeom.Camera.Define(stage, cpath)
        # Closer, natural-perspective lens (24mm vs ultra-wide 18mm) so Go2 & surroundings appear close and crisp!
        cam.CreateFocalLengthAttr(24.0 if key != "dual" else 21.0)
        cam.CreateClippingRangeAttr(Gf.Vec2f(0.08, 200.0))
        cam_ops[key] = cam.AddTransformOp()

    def set_cam_lookat(op, eye_xyz, target_xyz):
        view_mat = Gf.Matrix4d().SetLookAt(
            Gf.Vec3d(float(eye_xyz[0]), float(eye_xyz[1]), float(eye_xyz[2])),
            Gf.Vec3d(float(target_xyz[0]), float(target_xyz[1]), float(target_xyz[2])),
            Gf.Vec3d(0.0, 0.0, 1.0),
        )
        op.Set(view_mat.GetInverse())

    def update_head_gimbals_and_cameras():
        for r in robots:
            pos_w, quat_w = r["art"].get_world_pose()
            R_wb = quat_to_rot_matrix(quat_w)
            body_yaw = math.atan2(float(R_wb[1, 0]), float(R_wb[0, 0]))
            # Anchor turret on Go2's upper front shoulder (+0.21m forward, +0.15m up)
            mount_w = pos_w + R_wb @ np.array([0.21, 0.0, 0.15], dtype=np.float32)
            r["head_base_xf"].SetTranslate(Gf.Vec3d(float(mount_w[0]), float(mount_w[1]), float(mount_w[2])))
            r["head_base_xf"].SetRotate(Gf.Vec3f(0.0, 0.0, math.degrees(body_yaw)))

            # Gimbal-stabilized pan & pitch (cancels body roll/pitch bounce during fast trotting!)
            r["head_pod_xf"].SetRotate(
                Gf.Vec3f(0.0, -math.degrees(r["head_tilt"]), math.degrees(r["head_pan"]))
            )

            gaze_yaw = body_yaw + r["head_pan"]
            gaze_pitch = r["head_tilt"]  # negative = downward
            cp, sp = math.cos(gaze_pitch), math.sin(gaze_pitch)
            cy_g, sy_g = math.cos(gaze_yaw), math.sin(gaze_yaw)
            fwd = np.array([cy_g * cp, sy_g * cp, sp], dtype=np.float64)
            right_u = np.array([sy_g, -cy_g, 0.0], dtype=np.float64)
            up_u = np.array([-cy_g * sp, -sy_g * sp, cp], dtype=np.float64)
            eye_c = mount_w + 0.075 * fwd
            tgt_c = eye_c + 2.0 * fwd
            set_cam_lookat(r["head_cam_op"], eye_c, tgt_c)
            r["cam_pose_basis"] = (eye_c, right_u, up_u, fwd)

    def update_dead_center_follow_cams(p1, yaw1, p2, yaw2, dt_s: float, sq_ref=None):
        az = 1.0 - math.exp(-max(0.0, dt_s) / 0.20)
        for r, p, yw, key in [(robots[0], p1, yaw1, "go2_1"), (robots[1], p2, yaw2, "go2_2")]:
            sm = r["cam_smoother"]
            sm.update(float(p[0]), float(p[1]), float(yw), dt_s)
            r["cam_z"] += az * (float(p[2]) - r["cam_z"])
            bz = r["cam_z"]
            c, s = math.cos(sm.yaw), math.sin(sm.yaw)
            back_eff = sm.back
            # Wall anti-clip raycast so close-up 1.25m FollowCam NEVER clips behind walls inside rooms!
            if sq_ref is not None:
                dx_b, dy_b = -c, -s
                dz_b = (sm.up - 0.18) / max(0.4, sm.back)
                norm_b = math.sqrt(dx_b * dx_b + dy_b * dy_b + dz_b * dz_b)
                h_cam = sq_ref.raycast_closest(
                    (sm.x, sm.y, bz + 0.18),
                    (dx_b / norm_b, dy_b / norm_b, dz_b / norm_b),
                    sm.back * norm_b + 0.12,
                )
                if h_cam["hit"] and (not is_any_go2(h_cam.get("collision", ""))):
                    d_free = float(h_cam["distance"]) / norm_b - 0.14
                    back_eff = max(0.52, min(sm.back, d_free))
            up_eff = sm.up * (0.55 + 0.45 * (back_eff / sm.back))
            eye = (sm.x - back_eff * c, sm.y - back_eff * s, bz + up_eff)
            tgt = (sm.x + 0.72 * c, sm.y + 0.72 * s, bz + sm.look_z)
            set_cam_lookat(cam_ops[key], eye, tgt)

        mx = 0.5 * (float(p1[0]) + float(p2[0]))
        my = 0.5 * (float(p1[1]) + float(p2[1]))
        mz = 0.5 * (robots[0]["cam_z"] + robots[1]["cam_z"])
        sep = math.hypot(float(p1[0]) - float(p2[0]), float(p1[1]) - float(p2[1]))
        mean_yaw = math.atan2(math.sin(yaw1) + math.sin(yaw2), math.cos(yaw1) + math.cos(yaw2))
        back_d = max(1.95, 1.20 + 0.55 * sep)
        up_d = max(1.05, 0.72 + 0.30 * sep)
        set_cam_lookat(
            cam_ops["dual"],
            (mx - back_d * math.cos(mean_yaw), my - back_d * math.sin(mean_yaw), mz + up_d),
            (mx + 0.55 * math.cos(mean_yaw), my + 0.55 * math.sin(mean_yaw), mz + 0.12),
        )

    update_dead_center_follow_cams(SPAWN_1_POS, SPAWN_1_YAW, SPAWN_2_POS, SPAWN_2_YAW, 0.02, sq_ref=None)

    vp_main = None
    vp_second_holder = {"win": None}
    if not ARGS.headless:
        try:
            from omni.kit.viewport.utility import create_viewport_window, get_active_viewport
            vp_main = get_active_viewport()
            if vp_main is not None:
                vp_main.camera_path = cam_paths["go2_1"]
            if not ARGS.single_viewport:
                vp2 = create_viewport_window(
                    "Viewport Go2_2 (2호기 시점)",
                    width=520,
                    height=330,
                    position_x=810,
                    position_y=55,
                    camera_path=cam_paths["go2_2"],
                )
                vp_second_holder["win"] = vp2
        except Exception as exc:
            print(f"[VISUAL v4] Viewport setup note: {exc}", flush=True)

        try:
            app_win = omni.appwindow.get_default_app_window()
            if app_win is not None and vp_main is not None:
                inp = carb.input.acquire_input_interface()
                kb = app_win.get_keyboard()

                def _on_kb(event, *_args):
                    if event.type == carb.input.KeyboardEventType.KEY_PRESS:
                        if event.input == carb.input.KeyboardInput.KEY_1:
                            vp_main.camera_path = cam_paths["go2_1"]
                            print("[CAMERA] Main Viewport -> FollowCam_Go2_1 (1호기 정후방)", flush=True)
                        elif event.input == carb.input.KeyboardInput.KEY_2:
                            vp_main.camera_path = cam_paths["go2_2"]
                            print("[CAMERA] Main Viewport -> FollowCam_Go2_2 (2호기 정후방)", flush=True)
                        elif event.input == carb.input.KeyboardInput.KEY_3:
                            vp_main.camera_path = cam_paths["dual"]
                            print("[CAMERA] Main Viewport -> FollowCam_Dual (1·2호기 동시 시점)", flush=True)
                    return True

                vp_second_holder["kb_sub"] = inp.subscribe_to_keyboard_events(kb, _on_kb)
        except Exception:
            pass

    world.reset()
    policy = torch.jit.load(ARGS.policy, map_location="cpu").eval()

    for r in robots:
        dofs = list(r["art"].dof_names)
        r["sim_to_pol"] = np.array([dofs.index(n) for n in POLICY_JOINT_ORDER], dtype=np.int64)
        r["pol_to_sim"] = np.array([POLICY_JOINT_ORDER.index(n) for n in dofs], dtype=np.int64)
        default_pol = np.array([DEFAULT_POS_BY_NAME[n] for n in POLICY_JOINT_ORDER], dtype=np.float32)
        r["default_pol"] = default_pol
        r["default_sim"] = default_pol[r["pol_to_sim"]]
        r["effort_sim"] = np.array(per_joint(TRAIN_EFFORT_LIMIT, dofs), dtype=np.float32)
        r["sat_sim"] = np.array(per_joint(TRAIN_SATURATION_EFFORT, dofs), dtype=np.float64)
        r["vlim_sim"] = np.array(per_joint(TRAIN_VELOCITY_LIMIT, dofs), dtype=np.float64)
        r["target_sim"] = r["default_sim"].copy()
        r["last_action"] = np.zeros(12, dtype=np.float32)
        r["first"] = True
        r["holder"] = CmdVelHolder(limit=2.5, timeout=0.6)
        r["height_scan"] = np.zeros(187, dtype=np.float32)

    rclpy.init()
    node = rclpy.create_node("ares_visual_hospital_dual_nav_v4")
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    latched_qos = QoSProfile(
        depth=1,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
        reliability=ReliabilityPolicy.RELIABLE,
    )
    pub_clock = node.create_publisher(Clock, "/clock", 10)
    pub_map = node.create_publisher(OccupancyGrid, "/map", latched_qos)
    pub_global_costmap = node.create_publisher(OccupancyGrid, "/global_costmap", latched_qos)
    pub_markers = node.create_publisher(MarkerArray, "/ares/fire_markers", latched_qos)
    pub_gaze_markers = node.create_publisher(MarkerArray, "/ares/gaze_markers", 10)
    pub_explore_done = node.create_publisher(Bool, "/go2_1/explore_done", latched_qos)

    # ARES Control UI (ares_ui / ui_web / ares_mission) live dashboard topics & services!
    pub_victims = node.create_publisher(PoseArray, "/victims", latched_qos)
    pub_mission_state = node.create_publisher(String, "/mission/state", 10)
    pub_mission_candidates = node.create_publisher(String, "/mission/candidates", 10)
    pub_mission_events = node.create_publisher(String, "/mission/events", 50)
    pub_robot_status = node.create_publisher(String, "/mission/robot_status", 10)
    pub_readiness = node.create_publisher(String, "/mission/readiness", 10)
    mission_ui_state = {"state": "SEARCHING"}

    def publish_ui_event(robot_tag: str, kind: str, text: str):
        pub_mission_events.publish(
            String(data=json.dumps({"robot": robot_tag, "kind": kind, "text": text}, ensure_ascii=False))
        )

    def publish_ui_dashboard_state(stamp_msg):
        pa = PoseArray()
        pa.header.stamp = stamp_msg
        pa.header.frame_id = "map"
        cand_json = []
        for vc in victim_mgr.reported_victims():
            p = Pose()
            p.position.x = vc.x
            p.position.y = vc.y
            p.position.z = 0.0
            p.orientation.w = 1.0
            pa.poses.append(p)
            cand_json.append({
                "id": vc.cid,
                "x": round(vc.x, 2),
                "y": round(vc.y, 2),
                "confidence": round(vc.max_conf, 2),
                "path_distance": round(vc.path_distance_m, 2),
                "status": "SUPPORT",
                "decision": "SUPPORT",
                "result": "DELIVERED" if vc.delivered else "PENDING",
                "reported": True,
            })
        pub_victims.publish(pa)
        pub_mission_candidates.publish(String(data=json.dumps(cand_json, ensure_ascii=False)))
        pub_mission_state.publish(String(data=mission_ui_state["state"]))
        r_stat = {
            "robot1": {"task": robots[0]["nav"]["mode"], "paused": robots[0]["nav"]["mode"] == "STANDBY"},
            "robot2": {"task": robots[1]["nav"]["mode"], "paused": False, "queue": len(victim_mgr.dispatch_queue)},
        }
        pub_robot_status.publish(String(data=json.dumps(r_stat, ensure_ascii=False)))
        pub_readiness.publish(String(data=json.dumps({
            "ready": True,
            "items": [{"name": "map", "ok": True}, {"name": "robot1", "ok": True}, {"name": "robot2", "ok": True}],
            "last_error": None,
        })))

    for idx_r, r in enumerate(robots):
        ns = r["ns"]
        ui_ns = f"robot{idx_r + 1}"
        r["pub_odom"] = node.create_publisher(Odometry, f"/{ns}/odom", 10)
        r["pub_ui_odom"] = node.create_publisher(Odometry, f"/{ui_ns}/odom", 10)
        r["pub_scan"] = node.create_publisher(LaserScan, f"/{ns}/scan", 10)
        r["pub_costmap"] = node.create_publisher(OccupancyGrid, f"/{ns}/local_costmap", 10)
        r["pub_plan"] = node.create_publisher(RosPath, f"/{ns}/plan", 10)
        r["pub_ui_plan"] = node.create_publisher(RosPath, f"/{ui_ns}/plan", 10)
        r["pub_ui_plan_status"] = node.create_publisher(String, f"/{ui_ns}/plan_status", 10)
        r["pub_head_img"] = node.create_publisher(RosImage, f"/{ns}/head_camera/image_raw", 5)

    tf_broadcaster = TransformBroadcaster(node)
    static_tf = StaticTransformBroadcaster(node)
    st_list = []
    for parent, child, z_off in [
        ("map", "odom", 0.0),
        ("go2_1/base_link", "go2_1/lidar_link", 0.42),
        ("go2_2/base_link", "go2_2/lidar_link", 0.42),
    ]:
        t = TransformStamped()
        t.header.frame_id = parent
        t.child_frame_id = child
        t.transform.translation.z = z_off
        t.transform.rotation.w = 1.0
        st_list.append(t)
    static_tf.sendTransform(st_list)

    def assign_robot_goal(robot_idx: int, gx: float, gy: float, src: str):
        r = robots[robot_idx]
        p_now = r["art"].get_world_pose()[0]
        r["nav"]["mode"] = "RVIZ_GOAL"
        r["nav"]["raw_goal"] = np.array([gx, gy], dtype=np.float32)
        r["nav"]["goal"] = np.array([gx, gy], dtype=np.float32)
        r["nav"]["replan_needed"] = True
        r["nav"]["backup_timer"] = 0.0
        r["nav"]["pivoting"] = False
        r["nav"]["pivot_dir"] = 0.0
        r["nav"]["stuck_anchor_xy"] = (float(p_now[0]), float(p_now[1]))
        r["nav"]["stuck_anchor_t"] = sim_t
        r["nav"]["escape_until_t"] = 0.0
        print(f"[NAV GOAL -> {r['ns'].upper()}] via {src}: target=({gx:.2f}, {gy:.2f})", flush=True)

    node.create_subscription(
        PoseStamped, "/go2_1/goal_pose",
        lambda m: assign_robot_goal(0, float(m.pose.position.x), float(m.pose.position.y), "/go2_1/goal_pose"), 10
    )
    node.create_subscription(
        PoseStamped, "/robot1/goal_pose",
        lambda m: assign_robot_goal(0, float(m.pose.position.x), float(m.pose.position.y), "/robot1/goal_pose"), 10
    )
    node.create_subscription(
        PoseStamped, "/robot2/goal_pose",
        lambda m: assign_robot_goal(1, float(m.pose.position.x), float(m.pose.position.y), "/robot2/goal_pose"), 10
    )

    def _on_ui_start(_req, res):
        explorer.completed = False
        explorer.blacklist.clear()
        explorer._blacklist_ts.clear()
        explorer._zero_ticks = 0
        robots[0]["nav"]["mode"] = "EXPLORE"
        robots[0]["nav"]["replan_needed"] = True
        mission_ui_state["state"] = "SEARCHING"
        publish_ui_event("robot1", "state", "관제 출동 명령 수신 — 자율 정찰 시작")
        res.success, res.message = True, "SEARCHING"
        return res

    def _on_ui_stop(_req, res):
        for rb in robots:
            rb["nav"]["mode"] = "STANDBY"
            rb["nav"]["goal"] = None
            rb["nav"]["path_pts"] = []
        mission_ui_state["state"] = "IDLE"
        publish_ui_event("", "warn", "관제 정지 명령 수신 — 전 로봇 대기")
        res.success, res.message = True, "STOPPED"
        return res

    node.create_service(Trigger, "/start_mission", _on_ui_start)
    node.create_service(Trigger, "/mission/start", _on_ui_start)
    node.create_service(Trigger, "/mission/stop", _on_ui_stop)
    node.create_subscription(
        PoseStamped, "/goal_pose",
        lambda m: assign_robot_goal(0, float(m.pose.position.x), float(m.pose.position.y), "/goal_pose"), 10
    )
    node.create_subscription(
        PoseStamped, "/go2_2/goal_pose",
        lambda m: assign_robot_goal(1, float(m.pose.position.x), float(m.pose.position.y), "/go2_2/goal_pose"), 10
    )
    node.create_subscription(
        PointStamped, "/clicked_point",
        lambda m: assign_robot_goal(1, float(m.point.x), float(m.point.y), "RViz2 Publish Point (/clicked_point)"), 10
    )

    def make_cmd_cb(holder: CmdVelHolder):
        def _cb(msg: Twist):
            holder.on_cmd(time.monotonic(), float(msg.linear.x), float(msg.linear.y), float(msg.angular.z))
        return _cb

    node.create_subscription(Twist, "/go2_1/cmd_vel", make_cmd_cb(robots[0]["holder"]), 10)
    node.create_subscription(Twist, "/go2_2/cmd_vel", make_cmd_cb(robots[1]["holder"]), 10)

    mapper = PersistentTwoLayerMapper(res_m=0.05, width_m=80.0, height_m=46.0, origin_x=-50.0, origin_y=-8.0)
    explorer = rec.RoomAwareFrontierExplorer()

    def publish_scene_and_exploration_markers(stamp_msg, poses_xy_z):
        ma = MarkerArray()
        # 1. Fire hazard cylinders (ONLY discovered fires within thermal sensor range, at exact 1:1 flame size!)
        for i, (fx, fy, fr) in enumerate(fire_zones):
            if not discovered_fire_mask[i]:
                continue
            m = Marker()
            m.header.stamp = stamp_msg
            m.header.frame_id = "map"
            m.ns = "fire_hazards"
            m.id = i
            m.type = Marker.CYLINDER
            m.action = Marker.ADD
            m.pose.position.x = fx
            m.pose.position.y = fy
            m.pose.position.z = 0.28
            m.pose.orientation.w = 1.0
            m.scale.x = fr * 2.0
            m.scale.y = fr * 2.0
            m.scale.z = 0.55
            m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.30, 0.04, 0.72
            ma.markers.append(m)

        # 2. Robot labels & active goal spheres
        for idx, r in enumerate(robots):
            px, py, pz = poses_xy_z[idx]
            cr, cg, cb = r["rgb"]

            lbl = Marker()
            lbl.header.stamp = stamp_msg
            lbl.header.frame_id = "map"
            lbl.ns = "go2_robots"
            lbl.id = idx * 2
            lbl.type = Marker.TEXT_VIEW_FACING
            lbl.action = Marker.ADD
            lbl.pose.position.x = px
            lbl.pose.position.y = py
            lbl.pose.position.z = pz + 0.55
            lbl.pose.orientation.w = 1.0
            lbl.scale.z = 0.42
            lbl.color.r, lbl.color.g, lbl.color.b, lbl.color.a = cr, cg, cb, 1.0
            lbl.text = f"{r['ns'].upper()} [{r['nav']['gait_mode']}]"
            ma.markers.append(lbl)

            goal = r["nav"]["goal"]
            gm = Marker()
            gm.header.stamp = stamp_msg
            gm.header.frame_id = "map"
            gm.ns = "go2_goals"
            gm.id = idx
            gm.type = Marker.SPHERE
            if goal is not None:
                gm.action = Marker.ADD
                gm.pose.position.x = float(goal[0])
                gm.pose.position.y = float(goal[1])
                gm.pose.position.z = 0.32
                gm.pose.orientation.w = 1.0
                gm.scale.x = gm.scale.y = gm.scale.z = 0.46
                gm.color.r, gm.color.g, gm.color.b, gm.color.a = cr, cg, cb, 0.92
            else:
                gm.action = Marker.DELETE
            ma.markers.append(gm)

        # 3. Candidate Frontier Spheres (Yellow)
        del_f = Marker()
        del_f.header.stamp = stamp_msg
        del_f.header.frame_id = "map"
        del_f.ns = "frontiers"
        del_f.action = Marker.DELETEALL
        ma.markers.append(del_f)

        for fi, (fx, fy, _um2) in enumerate(explorer.candidate_frontiers[:45]):
            fm = Marker()
            fm.header.stamp = stamp_msg
            fm.header.frame_id = "map"
            fm.ns = "frontiers"
            fm.id = fi + 1
            fm.type = Marker.SPHERE
            fm.action = Marker.ADD
            fm.pose.position.x = fx
            fm.pose.position.y = fy
            fm.pose.position.z = 0.22
            fm.pose.orientation.w = 1.0
            fm.scale.x = fm.scale.y = fm.scale.z = 0.34
            fm.color.r, fm.color.g, fm.color.b, fm.color.a = 1.0, 0.88, 0.12, 0.85
            ma.markers.append(fm)

        # 4. Entered Rooms (Green badges) & Confirmed Blocked Rooms (Red badges)
        for ri, (rname, rx, ry, _cx, _cy, _pl) in enumerate(rec.ALL_46_HOSPITAL_ROOMS):
            if rname not in explorer.visited_rooms and rname not in explorer.confirmed_blocked_rooms:
                continue
            rm = Marker()
            rm.header.stamp = stamp_msg
            rm.header.frame_id = "map"
            rm.ns = "room_status"
            rm.id = ri
            rm.type = Marker.TEXT_VIEW_FACING
            rm.action = Marker.ADD
            rm.pose.position.x = rx
            rm.pose.position.y = ry
            rm.pose.position.z = 0.70
            rm.pose.orientation.w = 1.0
            rm.scale.z = 0.36
            if rname in explorer.visited_rooms:
                rm.color.r, rm.color.g, rm.color.b, rm.color.a = 0.18, 1.0, 0.38, 1.0
                rm.text = f"IN/OUT: {rname}"
            else:
                rm.color.r, rm.color.g, rm.color.b, rm.color.a = 1.0, 0.28, 0.28, 0.95
                rm.text = f"BLOCKED: {rname}"
            ma.markers.append(rm)

        # 5. Detected & Reported Medical-Staff / Survivors (3D markers + support delivery status!)
        for vc in victim_mgr.reported_victims():
            vm = Marker()
            vm.header.stamp = stamp_msg
            vm.header.frame_id = "map"
            vm.ns = "victims_3d"
            vm.id = vc.cid * 2
            vm.type = Marker.CYLINDER
            vm.action = Marker.ADD
            vm.pose.position.x = vc.x
            vm.pose.position.y = vc.y
            vm.pose.position.z = 0.45
            vm.pose.orientation.w = 1.0
            vm.scale.x = vm.scale.y = 0.52
            vm.scale.z = 0.90
            if vc.delivered:
                vm.color.r, vm.color.g, vm.color.b, vm.color.a = 0.15, 1.0, 0.45, 0.88
            else:
                vm.color.r, vm.color.g, vm.color.b, vm.color.a = 1.0, 0.78, 0.10, 0.90
            ma.markers.append(vm)

            vt = Marker()
            vt.header.stamp = stamp_msg
            vt.header.frame_id = "map"
            vt.ns = "victims_3d"
            vt.id = vc.cid * 2 + 1
            vt.type = Marker.TEXT_VIEW_FACING
            vt.action = Marker.ADD
            vt.pose.position.x = vc.x
            vt.pose.position.y = vc.y
            vt.pose.position.z = 1.18
            vt.pose.orientation.w = 1.0
            vt.scale.z = 0.38
            if vc.delivered:
                vt.color.r, vt.color.g, vt.color.b, vt.color.a = 0.22, 1.0, 0.50, 1.0
                vt.text = f"PERSON #{vc.cid} [SUPPLIED] ({vc.path_distance_m:.1f}m)"
            else:
                vt.color.r, vt.color.g, vt.color.b, vt.color.a = 1.0, 0.86, 0.18, 1.0
                vt.text = f"PERSON #{vc.cid} [GO2_2 EN ROUTE] ({vc.path_distance_m:.1f}m)"
            ma.markers.append(vt)

        # 6. Exploration & Rescue HUD banner above Go2_1
        n_rep = len(victim_mgr.reported_victims())
        n_sup = sum(1 for v in victim_mgr.reported_victims() if v.delivered)
        hud = Marker()
        hud.header.stamp = stamp_msg
        hud.header.frame_id = "map"
        hud.ns = "explore_hud"
        hud.id = 0
        hud.type = Marker.TEXT_VIEW_FACING
        hud.action = Marker.ADD
        hud.pose.position.x = poses_xy_z[0][0]
        hud.pose.position.y = poses_xy_z[0][1] + 1.4
        hud.pose.position.z = 1.45
        hud.pose.orientation.w = 1.0
        hud.scale.z = 0.44
        if explorer.completed:
            hud.color.r, hud.color.g, hud.color.b, hud.color.a = 1.0, 0.88, 0.15, 1.0
            hud.text = (
                f"MAP COMPLETE! Free={explorer.reachable_free_m2:.0f}m2 | "
                f"Persons={n_rep}(Supplied={n_sup}) | Rooms={len(explorer.visited_rooms)}"
            )
        else:
            hud.color.r, hud.color.g, hud.color.b, hud.color.a = 0.75, 1.0, 0.85, 1.0
            hud.text = (
                f"EXPLORE [{explorer.current_target_kind}] {explorer.reachable_free_m2:.0f}m2 | "
                f"Persons={n_rep}(Supplied={n_sup}) | Rooms In/Out={len(explorer.visited_rooms)}"
            )
        ma.markers.append(hud)

        pub_markers.publish(ma)

    def publish_dual_active_gaze_cones(stamp_msg, poses_xy_z_yaw):
        """Publish 10 Hz live 3D sight/gaze FoV fans & rays for BOTH Go2_1 and Go2_2 in RViz2!"""
        gma = MarkerArray()
        cone_range = 3.8
        n_fan = 12
        fan_angs = np.linspace(-GAZE_FOV_HALF_RAD, GAZE_FOV_HALF_RAD, n_fan + 1)

        for idx, r in enumerate(robots):
            px, py, pz, byaw = poses_xy_z_yaw[idx]
            cr, cg, cb = r["rgb"]
            gyaw = byaw + r["head_pan"]
            gtilt = r["head_tilt"]
            ox = px + 0.21 * math.cos(byaw)
            oy = py + 0.21 * math.sin(byaw)
            oz = pz + 0.16
            end_z = max(0.06, oz + cone_range * math.sin(gtilt) * 0.45)

            # 1. Translucent filled FoV fan (TRIANGLE_LIST)
            fan = Marker()
            fan.header.stamp = stamp_msg
            fan.header.frame_id = "map"
            fan.ns = "go2_gaze_fov"
            fan.id = idx * 3
            fan.type = Marker.TRIANGLE_LIST
            fan.action = Marker.ADD
            fan.pose.orientation.w = 1.0
            fan.scale.x = fan.scale.y = fan.scale.z = 1.0
            fan.color.r, fan.color.g, fan.color.b, fan.color.a = cr, cg, cb, 0.20
            p0 = Point(x=float(ox), y=float(oy), z=float(oz))
            rim = []
            for a_f in fan_angs:
                af_w = gyaw + float(a_f)
                # Clip sight cone visually against actual walls so the cone realistically conforms to doorways!
                h_c = sq.raycast_closest((ox, oy, max(0.35, oz)), (math.cos(af_w), math.sin(af_w), 0.0), cone_range)
                d_r = cone_range
                if h_c["hit"] and (not is_any_go2(h_c.get("collision", ""))) and (not is_overhead_collapse(h_c.get("collision", ""))):
                    d_r = max(0.25, min(cone_range, float(h_c["distance"])))
                rim.append(
                    Point(
                        x=float(ox + d_r * math.cos(af_w)),
                        y=float(oy + d_r * math.sin(af_w)),
                        z=float(oz + (end_z - oz) * (d_r / cone_range)),
                    )
                )
            for k in range(n_fan):
                fan.points.extend([p0, rim[k], rim[k + 1]])
            gma.markers.append(fan)

            # 2. Crisp FoV outline + bright center sight axis (LINE_LIST)
            ln = Marker()
            ln.header.stamp = stamp_msg
            ln.header.frame_id = "map"
            ln.ns = "go2_gaze_rays"
            ln.id = idx * 3 + 1
            ln.type = Marker.LINE_LIST
            ln.action = Marker.ADD
            ln.pose.orientation.w = 1.0
            ln.scale.x = 0.045
            ln.color.r, ln.color.g, ln.color.b, ln.color.a = cr, cg, cb, 0.92
            ln.points.extend([p0, rim[0], p0, rim[-1], p0, rim[n_fan // 2]])
            for k in range(n_fan):
                ln.points.extend([rim[k], rim[k + 1]])
            gma.markers.append(ln)

            # 3. Compact gaze status tag at mid-cone
            mid_pt = rim[n_fan // 2]
            gt = Marker()
            gt.header.stamp = stamp_msg
            gt.header.frame_id = "map"
            gt.ns = "go2_gaze_labels"
            gt.id = idx * 3 + 2
            gt.type = Marker.TEXT_VIEW_FACING
            gt.action = Marker.ADD
            gt.pose.position.x = 0.45 * ox + 0.55 * mid_pt.x
            gt.pose.position.y = 0.45 * oy + 0.55 * mid_pt.y
            gt.pose.position.z = oz + 0.30
            gt.pose.orientation.w = 1.0
            gt.scale.z = 0.26
            gt.color.r, gt.color.g, gt.color.b, gt.color.a = cr, cg, cb, 0.95
            gt.text = f"GAZE[{r['gaze_mode']}] {math.degrees(r['head_pan']):+.0f}deg"
            gma.markers.append(gt)

        pub_gaze_markers.publish(gma)

    def dispatch_go2_2_next_victim(cur_sim_t: float):
        """Dispatch Go2_2 automatically to the next reported person's safe standoff coordinate!"""
        r2 = robots[1]
        if r2["nav"]["mode"] in ("RVIZ_GOAL", "SUPPLY_DISPATCH", "SUPPLY_DELIVER") or victim_mgr.active_delivery is not None:
            return
        if not victim_mgr.dispatch_queue:
            return
        vc = victim_mgr.dispatch_queue.popleft()
        if cached_pgrid[1] is not None:
            p2_now = r2["art"].get_world_pose()[0]
            vc.standoff_xy = yrc.compute_safe_victim_standoff_goal(
                cached_pgrid[1], (vc.x, vc.y), (float(p2_now[0]), float(p2_now[1])), standoff_m=0.85
            )
        victim_mgr.active_delivery = vc
        gx, gy = vc.standoff_xy
        r2["nav"]["mode"] = "SUPPLY_DISPATCH"
        r2["nav"]["raw_goal"] = np.array([gx, gy], dtype=np.float32)
        r2["nav"]["goal"] = np.array([gx, gy], dtype=np.float32)
        r2["nav"]["replan_needed"] = True
        r2["nav"]["backup_timer"] = 0.0
        r2["nav"]["pivoting"] = False
        r2["nav"]["pivot_dir"] = 0.0
        p2_cur = r2["art"].get_world_pose()[0]
        r2["nav"]["stuck_anchor_xy"] = (float(p2_cur[0]), float(p2_cur[1]))
        r2["nav"]["stuck_anchor_t"] = cur_sim_t
        r2["nav"]["escape_until_t"] = 0.0
        mission_ui_state["state"] = "DISPATCH_R2"
        msg_txt = (
            f"보급로봇(Go2_2) 출동 -> 요구조자 #{vc.cid} 위치=({vc.x:.2f},{vc.y:.2f}) "
            f"전달점=({gx:.2f},{gy:.2f}) 경로거리={vc.path_distance_m:.1f}m"
        )
        print(f"[DISPATCH GO2_2] {msg_txt} @ t={cur_sim_t:.1f}s", flush=True)
        publish_ui_event("robot2", "state", msg_txt)

    def publish_head_camera_image(idx_cam: int, stamp_msg, cur_sim_t: float, raw_poses_now):
        """Run YOLO11n person-only detection + OpenCV box overlay + 3D gaze-lock & report on BOTH robot cameras!"""
        r = robots[idx_cam]
        if r["head_rgb_annot"] is None:
            return
        raw = r["head_rgb_annot"].get_data()
        if raw is None or getattr(raw, "ndim", 0) != 3 or raw.shape[0] == 0:
            return
        rgb = np.ascontiguousarray(raw[:, :, :3], dtype=np.uint8).copy()

        dets: List[yrc.PersonDetection3D] = []
        newly_rep: List[yrc.VictimCluster] = []
        if yolo_detector is not None:
            depth_raw = r["head_depth_annot"].get_data() if r.get("head_depth_annot") is not None else None
            eye_c, right_u, up_u, fwd_u = r["cam_pose_basis"]
            peer_xy_now = raw_poses_now[1 - idx_cam][0][:2]
            dets = yolo_detector.detect_persons_with_3d(
                rgb,
                depth_raw,
                eye_c,
                right_u,
                up_u,
                fwd_u,
                focal_mm=16.5,
                horiz_aperture_mm=20.955,
                peer_xy=peer_xy_now,
                check_fallen_90deg=(step % 15 == 0),
            )
            if dets:
                # Strict Scout-First role division: ONLY Scout Go2_1 (idx_cam == 0) discovers & reports new survivors
                # to dispatch Supply Go2_2; Go2_2's camera still visualizes YOLO boxes & delivery status in RViz2!
                newly_rep = victim_mgr.process_detections(
                    idx_cam,
                    raw_poses_now[idx_cam][0],
                    dets,
                    cur_sim_t,
                    cached_pgrid[1],
                    (float(SPAWN_1_POS[0]), float(SPAWN_1_POS[1])),
                    cached_pgrid[0],
                    allow_new_discovery=(idx_cam == 0),
                )
                yrc.annotate_person_detections_opencv(rgb, dets)

        # Draw compact dark top HUD bar + crisp robot gaze & YOLO status without obscuring view
        rgb[:22, :, :] = (rgb[:22, :, :].astype(np.uint16) * 35 // 100).astype(np.uint8)
        is_locked = r["gaze_mode"].startswith("LOCK_PERSON") or r["gaze_mode"].startswith("REPORTED")
        col_txt = (255, 215, 45) if is_locked else ((45, 255, 110) if idx_cam == 0 else (40, 225, 255))
        hud_str = (
            f"{r['ns'].upper()} [{r['gaze_mode']}] "
            f"Pan:{math.degrees(r['head_pan']):+4.0f}d YOLO:{len(dets)}"
        )
        cv2.putText(rgb, hud_str, (6, 15), cv2.FONT_HERSHEY_SIMPLEX, 0.40, col_txt, 1, cv2.LINE_AA)

        for vc in newly_rep:
            bgr_snap = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
            ok_j, jpg_buf = cv2.imencode(".jpg", bgr_snap, [cv2.IMWRITE_JPEG_QUALITY, 85])
            if ok_j:
                vc.best_jpeg = jpg_buf.tobytes()
            mission_ui_state["state"] = "VICTIM_FOUND"
            rep_txt = (
                f"요구조자 #{vc.cid} 위치 확정·보고 완료: ({vc.x:.2f}, {vc.y:.2f}) "
                f"신뢰도={vc.max_conf:.2f} 경로거리={vc.path_distance_m:.1f}m"
            )
            print(f"[VICTIM REPORTED] {rep_txt} @ t={cur_sim_t:.1f}s", flush=True)
            publish_ui_event("robot1", "victim", rep_txt)
            publish_ui_dashboard_state(stamp_msg)
            dispatch_go2_2_next_victim(cur_sim_t)

        msg = RosImage()
        msg.header.stamp = stamp_msg
        msg.header.frame_id = f"{r['ns']}/head_camera_link"
        msg.height, msg.width = int(rgb.shape[0]), int(rgb.shape[1])
        msg.encoding = "rgb8"
        msg.is_bigendian = 0
        msg.step = int(rgb.shape[1] * 3)
        msg.data = rgb.tobytes()
        r["pub_head_img"].publish(msg)

    def on_phys(_dt: float):
        for r in robots:
            art = r["art"]
            if r["first"]:
                ctrl = art.get_articulation_controller()
                ctrl.set_gains(kps=np.zeros(12, dtype=np.float32), kds=np.zeros(12, dtype=np.float32))
                ctrl.set_max_efforts(r["effort_sim"])
                art.set_joint_positions(r["default_sim"])
                art.set_joint_velocities(np.zeros(12, dtype=np.float32))
                r["first"] = False
            q = art.get_joint_positions()
            qd = art.get_joint_velocities()
            if q is None or qd is None:
                continue
            tau = dc_motor_effort(
                r["target_sim"], q, qd,
                TRAIN_STIFFNESS, TRAIN_DAMPING,
                r["sat_sim"], r["vlim_sim"], r["effort_sim"],
            )
            art.set_joint_efforts(tau.astype(np.float32))

    world.add_physics_callback("ares_dual_go2_dc_motor_v4", on_phys)
    sq = omni.physx.get_physx_scene_query_interface()

    raw_init = [r["art"].get_world_pose() for r in robots]
    for _boot in range(2):
        for idx_i, r in enumerate(robots):
            pos0, quat0 = raw_init[idx_i]
            peer0 = raw_init[1 - idx_i][0][:2]
            rot0 = quat_to_rot_matrix(quat0)
            yaw0 = math.atan2(float(rot0[1, 0]), float(rot0[0, 0]))
            _, hw, hf, obs3d, lclose = raycast_volumetric_3d_separated(sq, pos0, yaw0, r["prim"])
            r["live_close_w"] = lclose
            mapper.integrate_volumetric_scan((float(pos0[0]), float(pos0[1])), hw, hf, obs3d, peer0, up_z=1.0)

    print(
        "[VISUAL v4] Ready! Go2_1 Autonomous Full-Map & Room In/Out Explorer + Pivot-RL + Dual-Go2 Doorway Yield.\n"
        "  - Go2_1 (1호기, 초록): Autonomous EXPLORE active! Click RViz2 '2D Goal Pose' anytime to override.\n"
        "  - Go2_2 (2호기, 청록): Click RViz2 'Publish Point' / 2nd '2D Goal Pose' (/go2_2/goal_pose) to dispatch.\n"
        "  - Camera Hotkeys in Isaac Sim: [1] Go2_1 정후방 | [2] Go2_2 정후방 | [3] 1·2호기 동시 조망",
        flush=True,
    )

    sim_t = 0.0
    step = 0
    was_stopped = False
    t_wall0 = time.monotonic()
    last_log = t_wall0
    last_explorer_step_t = -5.0
    cached_pgrid = [None, None]
    last_pgrid_t = -5.0
    map_saved_once = False
    doorway_yield_events = 0
    doorway_meet_sent = False

    while simulation_app.is_running():
        executor.spin_once(timeout_sec=0.0)

        if not world.is_playing():
            was_stopped = True
            simulation_app.update()
            continue

        if was_stopped:
            world.reset()
            for r in robots:
                r["first"] = True
                r["last_action"].fill(0.0)
                r["target_sim"][:] = r["default_sim"]
                r["stand_gate"].reset()
            was_stopped = False
            sq = omni.physx.get_physx_scene_query_interface()
            print("[VISUAL v4] Timeline resumed -> PhysX re-bound cleanly.", flush=True)

        obs_batch = np.zeros((2, 235), dtype=np.float32)
        poses_info = []
        now_mono = time.monotonic()
        raw_poses = [r["art"].get_world_pose() for r in robots]

        # Update thermal sensor fire discovery (within 8.5m of either Go2) & dynamically stream top-12 nearest
        # NVIDIA Flow 3D flame emitters so visible cameras NEVER experience Flow sparse-block starvation!
        if step % 15 == 0:
            r1x, r1y = float(raw_poses[0][0][0]), float(raw_poses[0][0][1])
            r2x, r2y = float(raw_poses[1][0][0]), float(raw_poses[1][0][1])
            for fi, (fx, fy, _fr) in enumerate(fire_zones):
                if not discovered_fire_mask[fi]:
                    if min(math.hypot(fx - r1x, fy - r1y), math.hypot(fx - r2x, fy - r2y)) <= 8.5:
                        discovered_fire_mask[fi] = True
            if flow_emitters and (not ARGS.no_fire):
                ranked = sorted(
                    range(len(flow_emitters)),
                    key=lambda k: min(
                        math.hypot(flow_emitters[k][0] - r1x, flow_emitters[k][1] - r1y),
                        math.hypot(flow_emitters[k][0] - r2x, flow_emitters[k][1] - r2y),
                    ),
                )
                active_set = set(ranked[:12])
                for k, (_efx, _efy, en_attr) in enumerate(flow_emitters):
                    want = (k in active_set)
                    if bool(en_attr.Get()) != want:
                        en_attr.Set(want)
        active_fires = [fz for fi, fz in enumerate(fire_zones) if discovered_fire_mask[fi]]
        sec_pre, nsec_pre = sim_stamp(sim_t)
        clk_pre = Clock()
        clk_pre.clock.sec = sec_pre
        clk_pre.clock.nanosec = nsec_pre
        for idx_s in (0, 1):
            if step % 5 == (idx_s * 2):
                rs = robots[idx_s]
                ps, qs = raw_poses[idx_s]
                peer_s = raw_poses[1 - idx_s][0][:2]
                rots = quat_to_rot_matrix(qs)
                yaws = math.atan2(float(rots[1, 0]), float(rots[0, 0]))
                up_z = float(rots[2, 2])
                ranges, hw, hf, obs3d, lclose = raycast_volumetric_3d_separated(sq, ps, yaws, rs["prim"])
                rs["live_close_w"] = lclose
                mapper.integrate_volumetric_scan((float(ps[0]), float(ps[1])), hw, hf, obs3d, peer_s, up_z=up_z)

                sc = LaserScan()
                sc.header.stamp = clk_pre.clock
                sc.header.frame_id = f"{rs['ns']}/lidar_link"
                sc.angle_min = SCAN_MIN_ANG
                sc.angle_max = SCAN_MAX_ANG - (2.0 * math.pi / SCAN_NUM_RAYS)
                sc.angle_increment = 2.0 * math.pi / SCAN_NUM_RAYS
                sc.range_min = 0.20
                sc.range_max = SCAN_MAX_RANGE
                sc.ranges = ranges.tolist()
                rs["pub_scan"].publish(sc)

            # Update 2-DoF Active Pan-Tilt Gaze Head at 25 Hz (freezes rotation immediately when locked on a person!)
            if step % 2 == idx_s:
                rs = robots[idx_s]
                ps, qs = raw_poses[idx_s]
                peer_s = raw_poses[1 - idx_s][0][:2]
                rots = quat_to_rot_matrix(qs)
                yaws = math.atan2(float(rots[1, 0]), float(rots[0, 0]))
                up_z = float(rots[2, 2])
                lock_xyz, lock_lbl, _ = victim_mgr.get_locked_target_for_robot(idx_s, sim_t)
                pan_rad, tilt_rad, gmode = rs["gaze_ctrl"].update(
                    sq,
                    ps,
                    yaws,
                    rs["nav"]["mode"],
                    rs["nav"]["path_pts"],
                    rs["nav"]["path_idx"],
                    peer_s,
                    explorer.visited_rooms,
                    explorer.confirmed_blocked_rooms,
                    sim_t,
                    0.04,
                    locked_target_xyz=lock_xyz,
                    locked_label=lock_lbl,
                )
                rs["head_pan"] = pan_rad
                rs["head_tilt"] = tilt_rad
                rs["gaze_mode"] = gmode
                if step % 5 == (idx_s * 2 + 1) and up_z >= 0.94:
                    gw, gf, go = raycast_active_gaze_frustum(sq, ps, yaws + pan_rad, tilt_rad, rs["prim"])
                    if len(gw) > 0 or len(gf) > 0 or len(go) > 0:
                        mapper.integrate_volumetric_scan(
                            (float(ps[0]) + 0.21 * math.cos(yaws + pan_rad), float(ps[1]) + 0.21 * math.sin(yaws + pan_rad)),
                            gw, gf, go, peer_s, up_z=up_z,
                        )

        # Refresh 0.05m->0.10m doorway-preserving planning grid ONCE (~1.5 Hz or when replan requested) and share static EDT!
        need_pgrid = (sim_t - last_pgrid_t >= 0.65) or robots[0]["nav"]["replan_needed"] or robots[1]["nav"]["replan_needed"]
        if need_pgrid:
            hard_05 = mapper.hard_occupied_mask()
            free_05 = mapper.free_space_mask()
            low_05 = mapper.low_debris_mask()
            all_crumbs = robots[0]["breadcrumbs"][-80:] + robots[1]["breadcrumbs"][-80:]
            base_pg = rec.build_doorway_preserving_planning_grid(
                hard_05, free_05, low_05,
                mapper.ox, mapper.oy, mapper.res,
                active_fires,
                all_crumbs,
                peer_xy=None,
            )
            for idx_p in (0, 1):
                pg_copy = dict(base_pg)
                bnav = base_pg["blocked_static"].copy()
                peer_xy = raw_poses[1 - idx_p][0][:2]
                px_p, py_p = float(peer_xy[0]), float(peer_xy[1])
                pc_p = int((px_p - base_pg["ox"]) / base_pg["cres"])
                pr_p = int((py_p - base_pg["oy"]) / base_pg["cres"])
                rad_p = 5
                for rr in range(max(0, pr_p - rad_p), min(base_pg["ch"], pr_p + rad_p + 1)):
                    for cc in range(max(0, pc_p - rad_p), min(base_pg["cw"], pc_p + rad_p + 1)):
                        if math.hypot((base_pg["ox"] + (cc + 0.5) * base_pg["cres"]) - px_p, (base_pg["oy"] + (rr + 0.5) * base_pg["cres"]) - py_p) <= 0.46:
                            bnav[rr, cc] = True
                pg_copy["blocked_nav"] = bnav
                cached_pgrid[idx_p] = pg_copy
            last_pgrid_t = sim_t

        # Step Go2_1 Autonomous Room-Aware Reachable Frontier Explorer (~2.0 Hz or immediately upon goal clear)
        r0 = robots[0]
        if r0["nav"]["mode"] == "EXPLORE" and cached_pgrid[0] is not None:
            if r0["nav"]["gait_mode"] in ("PERSON_ESTIMATE", "TRAFFIC_YIELD", "WAIT_PEER_DOORWAY"):
                explorer._anchor_sim_t = sim_t
            elif (sim_t - last_explorer_step_t >= 0.50) or (r0["nav"]["goal"] is None):
                p0_xy = (float(raw_poses[0][0][0]), float(raw_poses[0][0][1]))
                rot0 = quat_to_rot_matrix(raw_poses[0][1])
                yaw0 = math.atan2(float(rot0[1, 0]), float(rot0[0, 0]))
                prev_tgt = r0["nav"]["goal"]
                tgt_xy, tgt_kind, entered_room = explorer.step_explorer(cached_pgrid[0], p0_xy, yaw0, sim_t)
                last_explorer_step_t = sim_t

                if entered_room is not None:
                    print(
                        f"[ROOM IN/OUT] Go2_1 entered & mapped {entered_room} "
                        f"(entered={len(explorer.visited_rooms)}, blocked_excluded={len(explorer.confirmed_blocked_rooms)})",
                        flush=True,
                    )
                    # Optional smoke-test hook: send Go2_2 toward the exact same room doorway Go2_1 is exiting!
                    if ARGS.test_doorway_meet and not doorway_meet_sent:
                        doorway_meet_sent = True
                        assign_robot_goal(1, p0_xy[0], p0_xy[1], "DOORWAY_MEET_TEST")

                if explorer.completed:
                    r0["nav"]["mode"] = "STANDBY"
                    r0["nav"]["goal"] = None
                    r0["nav"]["path_pts"] = []
                    r0["nav"]["gait_mode"] = "EXPLORE_DONE"
                    pub_explore_done.publish(Bool(data=True))
                    if not map_saved_once:
                        map_saved_once = True
                        summary = {
                            "sim_time_s": round(sim_t, 2),
                            "reachable_free_m2": round(explorer.reachable_free_m2, 2),
                            "visited_rooms": sorted(explorer.visited_rooms),
                            "visited_rooms_count": len(explorer.visited_rooms),
                            "confirmed_blocked_rooms": sorted(explorer.confirmed_blocked_rooms),
                            "confirmed_blocked_count": len(explorer.confirmed_blocked_rooms),
                        }
                        out_stem = POC_DIR / "results" / "hospital_explored_map"
                        mapper.save_pgm_and_yaml(out_stem, fire_zones, summary)
                        print(f"[EXPLORE COMPLETE] Saved persistent map -> {out_stem}.pgm/.yaml | {summary}", flush=True)
                elif tgt_xy is not None:
                    new_g = np.array([tgt_xy[0], tgt_xy[1]], dtype=np.float32)
                    if prev_tgt is None or float(np.linalg.norm(new_g - prev_tgt)) > 0.25:
                        r0["nav"]["goal"] = new_g
                        r0["nav"]["replan_needed"] = True

        # Dispatch Go2_2 if any reported victim is waiting in queue
        dispatch_go2_2_next_victim(sim_t)

        # Multi-robot doorway & supply-corridor bottleneck arbitration (Control UI traffic.py + aside() off-path pocket!)
        yield_action, yield_retreat_xy, yield_idx = (None, None, -1)
        if cached_pgrid[0] is not None:
            # 1a. If Go2_2 is actively delivering supplies / executing user goal, move Go2_1 >=1.05m off Go2_2's planned route!
            if robots[1]["nav"]["mode"] in ("SUPPLY_DISPATCH", "RVIZ_GOAL") and robots[1]["nav"]["path_pts"]:
                pocket_xy = yrc.compute_off_path_yield_pocket(
                    cached_pgrid[0],
                    raw_poses[0][0][:2],
                    raw_poses[1][0][:2],
                    robots[1]["nav"]["path_pts"],
                    robots[1]["nav"]["path_idx"],
                )
                if pocket_xy is not None:
                    yield_idx = 0
                    if math.hypot(float(raw_poses[0][0][0]) - pocket_xy[0], float(raw_poses[0][0][1]) - pocket_xy[1]) > 0.30:
                        yield_action, yield_retreat_xy = "RETREAT", pocket_xy
                    else:
                        yield_action, yield_retreat_xy = "HOLD", None
            # 1b. Conversely, if Go2_2 is idle/clearing (STANDBY / SUPPLY_CLEAR) and blocking Go2_1's active exploration/goal path,
            #     move Go2_2 >=1.05m off Go2_1's planned path into a wide hallway pocket so doorways never stay blocked!
            elif (
                robots[1]["nav"]["mode"] in ("STANDBY", "SUPPLY_CLEAR")
                and robots[0]["nav"]["mode"] in ("EXPLORE", "RVIZ_GOAL")
                and robots[0]["nav"]["path_pts"]
                and cached_pgrid[1] is not None
            ):
                pocket_r2 = yrc.compute_off_path_yield_pocket(
                    cached_pgrid[1],
                    raw_poses[1][0][:2],
                    raw_poses[0][0][:2],
                    robots[0]["nav"]["path_pts"],
                    robots[0]["nav"]["path_idx"],
                )
                if pocket_r2 is not None:
                    yield_idx = 1
                    if math.hypot(float(raw_poses[1][0][0]) - pocket_r2[0], float(raw_poses[1][0][1]) - pocket_r2[1]) > 0.30:
                        yield_action, yield_retreat_xy = "RETREAT", pocket_r2
                    else:
                        yield_action, yield_retreat_xy = "HOLD", None
            # 2. Fallback doorway priority arbiter when inside tight doorway throats
            if yield_action is None:
                yield_action, yield_retreat_xy, yield_idx = rec.resolve_doorway_traffic_yield(
                    cached_pgrid[0],
                    raw_poses[0][0], robots[0]["nav"]["mode"], robots[0]["nav"]["path_pts"], robots[0]["nav"]["path_idx"], robots[0]["breadcrumbs"],
                    raw_poses[1][0], robots[1]["nav"]["mode"], robots[1]["nav"]["path_pts"], robots[1]["nav"]["path_idx"], robots[1]["breadcrumbs"],
                )
            if yield_action is not None:
                doorway_yield_events += 1

        for idx, r in enumerate(robots):
            art = r["art"]
            pos, quat = raw_poses[idx]
            peer_pos = raw_poses[1 - idx][0][:2]
            v_lin = art.get_linear_velocity()
            v_ang = art.get_angular_velocity()
            q = art.get_joint_positions()
            qd = art.get_joint_velocities()
            rot = quat_to_rot_matrix(quat)
            yaw = math.atan2(float(rot[1, 0]), float(rot[0, 0]))
            up_z = float(rot[2, 2])
            lin_b = rot.T @ v_lin
            ang_b = rot.T @ v_ang
            proj_g = rot.T @ np.array([0.0, 0.0, -1.0], dtype=np.float32)

            # Recent-first in-place trail fall recovery (fixes trail[0] 4.5m backward teleport bug!)
            if float(proj_g[2]) > -0.35 or float(pos[2]) < 0.12:
                trail_list = list(r["trail"])
                if len(trail_list) >= 2:
                    rx_rec, ry_rec, yaw_rec = trail_list[-2]
                elif trail_list:
                    rx_rec, ry_rec, yaw_rec = trail_list[-1]
                else:
                    rx_rec, ry_rec, yaw_rec = (float(pos[0]), float(pos[1]), yaw)
                art.set_world_pose(
                    position=np.array([rx_rec, ry_rec, 0.43], dtype=np.float32),
                    orientation=yaw_to_quat_wxyz(yaw_rec),
                )
                art.set_linear_velocity(np.zeros(3, dtype=np.float32))
                art.set_angular_velocity(np.zeros(3, dtype=np.float32))
                art.set_joint_positions(r["default_sim"])
                art.set_joint_velocities(np.zeros(12, dtype=np.float32))
                r["last_action"].fill(0.0)
                r["target_sim"][:] = r["default_sim"]
                r["stand_gate"].reset()
                r["holder"].hold_zero(now_mono, 0.4)
                r["nav"]["prev_vx"] = 0.0
                r["nav"]["pivoting"] = False
                r["recoveries"] += 1
                print(f"[RECOVERY] {r['ns']} uprighted at recent safe trail ({rx_rec:.2f}, {ry_rec:.2f})", flush=True)

            if up_z >= 0.94 and float(pos[2]) >= 0.25:
                if not r["trail"] or math.hypot(float(pos[0]) - r["trail"][-1][0], float(pos[1]) - r["trail"][-1][1]) >= 0.28:
                    r["trail"].append((float(pos[0]), float(pos[1]), yaw))
                if math.hypot(float(pos[0]) - r["breadcrumbs"][-1][0], float(pos[1]) - r["breadcrumbs"][-1][1]) >= 0.35:
                    r["breadcrumbs"].append((float(pos[0]), float(pos[1])))

            nav = r["nav"]
            ext_cmd = np.array(r["holder"].get(now_mono), dtype=np.float32)
            has_ext = r["holder"].active(now_mono)

            is_moving = has_ext or nav["mode"] in ("RVIZ_GOAL", "EXPLORE", "SUPPLY_DISPATCH", "SUPPLY_CLEAR")
            if is_moving or (step % 4 == idx * 2):
                r["height_scan"] = raycast_height_scan(sq, pos, yaw, r["prim"])
                if step % 5 == idx * 2:
                    mapper.integrate_ground_height_scan(pos, yaw, r["height_scan"], peer_pos, up_z=up_z)

            latched_obs = mapper.get_latched_obstacles_near(pos[:2], radius_m=3.6)
            if len(latched_obs) > 0 and len(r["live_close_w"]) > 0:
                dwa_obs = np.vstack([latched_obs, r["live_close_w"]])
            elif len(latched_obs) > 0:
                dwa_obs = latched_obs
            else:
                dwa_obs = r["live_close_w"]

            _, _, hold_for_person_est = victim_mgr.get_locked_target_for_robot(idx, sim_t)

            if has_ext:
                cmd = ext_cmd
                nav["gait_mode"] = "EXT_CMD_VEL"
                nav["pivoting"] = False
            elif idx == 0 and hold_for_person_est and yield_action != "RETREAT":
                # Hold body steady while camera gaze is locked onto newly detected person for 3D position estimation & report!
                cmd = np.zeros(3, dtype=np.float32)
                nav["gait_mode"] = "PERSON_ESTIMATE"
                nav["prev_vx"] = 0.0
                nav["pivoting"] = False
                nav["stuck_anchor_t"] = sim_t
            elif idx == yield_idx and yield_action == "HOLD":
                cmd = np.zeros(3, dtype=np.float32)
                nav["gait_mode"] = "TRAFFIC_YIELD"
                nav["prev_vx"] = 0.0
                nav["pivoting"] = False
                nav["stuck_anchor_t"] = sim_t
            elif idx == yield_idx and yield_action == "RETREAT" and yield_retreat_xy is not None:
                ret_arr = np.array([yield_retreat_xy[0], yield_retreat_xy[1]], dtype=np.float32)
                cmd, _, nav["backup_timer"], nav["pivoting"], nav["pivot_dir"] = compute_dwa_doorway_pivot_command(
                    pos, yaw, ret_arr, ret_arr, r["height_scan"], proj_g,
                    dwa_obs, fire_zones, peer_pos,
                    nav["prev_vx"], nav["backup_timer"], nav["pivoting"], nav["pivot_dir"], ARGS.speed_scale,
                    arrival_tol_m=0.28,
                )
                nav["gait_mode"] = "TRAFFIC_YIELD"
                nav["prev_vx"] = float(cmd[0])
                nav["stuck_anchor_t"] = sim_t
            elif nav["mode"] == "SUPPLY_DELIVER":
                cmd = np.zeros(3, dtype=np.float32)
                nav["gait_mode"] = "DELIVERING"
                nav["prev_vx"] = 0.0
                nav["pivoting"] = False
                nav["stuck_anchor_t"] = sim_t
                if sim_t >= nav["goal_hold_until"]:
                    if victim_mgr.active_delivery is not None:
                        vc_done = victim_mgr.active_delivery
                        vc_done.delivered = True
                        victim_mgr.active_delivery = None
                        done_txt = f"요구조자 #{vc_done.cid} 구조물품 전달 완료 ({vc_done.x:.2f}, {vc_done.y:.2f})"
                        print(f"[SUPPLY DELIVERED] {done_txt} @ t={sim_t:.1f}s", flush=True)
                        publish_ui_event("robot2", "ok", done_txt)
                    nav["mode"] = "STANDBY"
                    mission_ui_state["state"] = "DONE" if explorer.completed else "SEARCHING"
                    dispatch_go2_2_next_victim(sim_t)
                    # If no further survivor is queued yet, return smoothly to the spacious Main Lobby supply base
                    # so all ward doorways & hallways remain 100% clear while Scout Go2_1 continues patrolling!
                    # (Pre-empts immediately mid-way if Go2_1 discovers another survivor!)
                    if nav["mode"] == "STANDBY" and math.hypot(float(pos[0]) - float(SPAWN_2_POS[0]), float(pos[1]) - float(SPAWN_2_POS[1])) > 1.25:
                        nav["mode"] = "SUPPLY_CLEAR"
                        nav["raw_goal"] = np.array([float(SPAWN_2_POS[0]), float(SPAWN_2_POS[1])], dtype=np.float32)
                        nav["goal"] = nav["raw_goal"].copy()
                        nav["replan_needed"] = True
                        nav["stuck_anchor_xy"] = (float(pos[0]), float(pos[1]))
                        nav["stuck_anchor_t"] = sim_t
                        nav["escape_until_t"] = 0.0
            elif nav["mode"] == "GOAL_HOLD":
                cmd = np.zeros(3, dtype=np.float32)
                nav["gait_mode"] = "GOAL_REACHED"
                nav["prev_vx"] = 0.0
                nav["pivoting"] = False
                nav["stuck_anchor_t"] = sim_t
                if sim_t >= nav["goal_hold_until"]:
                    if idx == 0 and (not ARGS.no_auto_explore) and (not explorer.completed):
                        nav["mode"] = "EXPLORE"
                        nav["goal"] = None
                        nav["replan_needed"] = True
                    else:
                        nav["mode"] = "STANDBY"
            elif nav["mode"] in ("RVIZ_GOAL", "EXPLORE", "SUPPLY_DISPATCH", "SUPPLY_CLEAR") and nav["goal"] is not None:
                arrival_tol = (
                    0.46 if nav["mode"] in ("SUPPLY_DISPATCH", "SUPPLY_CLEAR")
                    else (0.36 if nav["mode"] == "RVIZ_GOAL" else (0.48 if explorer.current_target_kind.startswith("ROOM:") else 0.58))
                )
                final_dist = float(np.linalg.norm(nav["goal"] - pos[:2]))
                if final_dist < arrival_tol:
                    cmd = np.zeros(3, dtype=np.float32)
                    nav["prev_vx"] = 0.0
                    nav["backup_timer"] = 0.0
                    nav["pivoting"] = False
                    if nav["mode"] == "SUPPLY_DISPATCH":
                        nav["mode"] = "SUPPLY_DELIVER"
                        nav["goal"] = None
                        nav["raw_goal"] = None
                        nav["path_pts"] = []
                        nav["gait_mode"] = "DELIVERING"
                        nav["goal_hold_until"] = sim_t + 2.4
                        mission_ui_state["state"] = "DELIVERING"
                    elif nav["mode"] == "SUPPLY_CLEAR":
                        nav["mode"] = "STANDBY"
                        nav["goal"] = None
                        nav["raw_goal"] = None
                        nav["path_pts"] = []
                        nav["gait_mode"] = "STANDBY"
                    elif nav["mode"] == "RVIZ_GOAL":
                        # Latch arrival immediately -> ZERO boundary oscillation!
                        nav["mode"] = "GOAL_HOLD"
                        nav["goal"] = None
                        nav["raw_goal"] = None
                        nav["path_pts"] = []
                        nav["gait_mode"] = "GOAL_REACHED"
                        nav["goal_hold_until"] = sim_t + 2.0
                    else:
                        nav["goal"] = None
                        nav["path_pts"] = []
                        nav["gait_mode"] = "WP_REACHED"
                else:
                    blocked_ahead = path_blocked_by_obstacles(nav["path_pts"], nav["path_idx"], dwa_obs)
                    if (
                        nav["replan_needed"]
                        or (blocked_ahead and sim_t - nav["last_replan_t"] > 0.35)
                        or (sim_t - nav["last_replan_t"] > 1.25)
                    ):
                        pg_i = cached_pgrid[idx]
                        if pg_i is not None:
                            use_snap = nav["mode"] in ("RVIZ_GOAL", "SUPPLY_DISPATCH", "SUPPLY_CLEAR")
                            target_req = nav["raw_goal"] if (use_snap and nav.get("raw_goal") is not None) else nav["goal"]
                            pts_new, snapped_g, ok_plan = rec.plan_astar_doorway_aware(
                                pg_i,
                                (float(pos[0]), float(pos[1])),
                                (float(target_req[0]), float(target_req[1])),
                                snap_to_reachable=use_snap,
                            )
                            # If peer Go2's 0.46m dynamic disc temporarily blocked a narrow room doorway in blocked_nav,
                            # verify against static walls (use_static_only=True) so we NEVER falsely blacklist frontiers
                            # or drop goals due to transient peer doorway occupancy!
                            peer_blocked_only = False
                            if (not ok_plan) or (
                                use_snap and math.hypot(snapped_g[0] - float(target_req[0]), snapped_g[1] - float(target_req[1])) > 1.45
                            ):
                                pts_st, snapped_st, ok_st = rec.plan_astar_doorway_aware(
                                    pg_i,
                                    (float(pos[0]), float(pos[1])),
                                    (float(target_req[0]), float(target_req[1])),
                                    snap_to_reachable=use_snap,
                                    use_static_only=True,
                                )
                                if ok_st and len(pts_st) >= 2:
                                    pts_new, snapped_g, ok_plan = pts_st, snapped_st, True
                                    peer_blocked_only = True

                            nav["goal"] = np.array([snapped_g[0], snapped_g[1]], dtype=np.float32)
                            if ok_plan and len(pts_new) >= 2:
                                nav["path_pts"] = pts_new
                                if peer_blocked_only and idx == 0:
                                    explorer._anchor_sim_t = sim_t
                            elif nav["mode"] == "EXPLORE":
                                explorer.add_blacklist(float(nav["goal"][0]), float(nav["goal"][1]), sim_t)
                                explorer.current_target = None
                                nav["goal"] = None
                                nav["path_pts"] = []
                            else:
                                # Never draw a wall-piercing straight line on unreachable RViz clicks; hold safely
                                nav["mode"] = "STANDBY"
                                nav["goal"] = None
                                nav["raw_goal"] = None
                                nav["path_pts"] = []
                                print(f"[NAV WARN -> {r['ns'].upper()}] Target completely isolated; holding position.", flush=True)
                            nav["path_idx"] = 0
                            nav["replan_needed"] = False
                            nav["last_replan_t"] = sim_t

                    peer_delivering_in_way = (
                        idx == 0
                        and robots[1]["nav"]["mode"] == "SUPPLY_DELIVER"
                        and float(np.linalg.norm(pos[:2] - peer_pos)) < 2.15
                    )
                    if nav["goal"] is None:
                        cmd = np.zeros(3, dtype=np.float32)
                        nav["gait_mode"] = "REPLAN"
                    elif peer_delivering_in_way:
                        cmd = np.zeros(3, dtype=np.float32)
                        nav["gait_mode"] = "WAIT_PEER_DOORWAY"
                        nav["prev_vx"] = 0.0
                        nav["pivoting"] = False
                        nav["stuck_anchor_t"] = sim_t
                        explorer._anchor_sim_t = sim_t
                    else:
                        pts = nav["path_pts"]
                        while nav["path_idx"] < len(pts) - 1:
                            wp = pts[nav["path_idx"]]
                            d_wp = math.hypot(wp[0] - float(pos[0]), wp[1] - float(pos[1]))
                            if d_wp < 0.68:
                                nav["path_idx"] += 1
                                continue
                            if d_wp < 1.55 and nav["path_idx"] + 1 < len(pts):
                                wp_nxt = pts[nav["path_idx"] + 1]
                                a1 = math.atan2(wp[1] - float(pos[1]), wp[0] - float(pos[0]))
                                a2 = math.atan2(wp_nxt[1] - wp[1], wp_nxt[0] - wp[0])
                                if abs(math.atan2(math.sin(a2 - a1), math.cos(a2 - a1))) < 0.50:
                                    nav["path_idx"] += 1
                                    continue
                            break
                        cur_la = np.array(pts[nav["path_idx"]], dtype=np.float32) if pts else nav["goal"]
                        if sim_t < nav["escape_until_t"]:
                            # Active Physical-Wedge Escape: steer smoothly backward toward incoming breadcrumb pocket!
                            crumbs = r["breadcrumbs"]
                            esc_xy = crumbs[-3] if len(crumbs) >= 3 else (crumbs[0] if crumbs else (float(pos[0]), float(pos[1])))
                            tail_yaw = math.atan2(float(pos[1]) - esc_xy[1], float(pos[0]) - esc_xy[0])
                            err_tail = math.atan2(math.sin(tail_yaw - yaw), math.cos(tail_yaw - yaw))
                            wz_unstuck = float(np.clip(-1.1 * err_tail, -0.70, 0.70))
                            cmd = np.array([-0.38, 0.0, wz_unstuck], dtype=np.float32)
                            nav["gait_mode"] = "WEDGE_ESCAPE"
                            nav["pivoting"] = False
                            nav["prev_vx"] = -0.38
                        else:
                            cmd, nav["gait_mode"], nav["backup_timer"], nav["pivoting"], nav["pivot_dir"] = compute_dwa_doorway_pivot_command(
                                pos, yaw, cur_la, nav["goal"], r["height_scan"], proj_g,
                                dwa_obs, fire_zones, peer_pos,
                                nav["prev_vx"], nav["backup_timer"], nav["pivoting"], nav["pivot_dir"], ARGS.speed_scale,
                                arrival_tol_m=arrival_tol,
                            )
                            nav["prev_vx"] = float(cmd[0])

                            # Physical Stuck Watchdog: if commanding motion/turn for > 1.10s with < 9cm move & < 10 deg turn,
                            # break out of ARC_TURN wedge immediately by reversing along breadcrumb trail!
                            moved_d = math.hypot(float(pos[0]) - nav["stuck_anchor_xy"][0], float(pos[1]) - nav["stuck_anchor_xy"][1])
                            turned_d = abs(math.atan2(math.sin(yaw - nav["stuck_anchor_yaw"]), math.cos(yaw - nav["stuck_anchor_yaw"])))
                            if moved_d > 0.09 or turned_d > 0.175 or float(np.linalg.norm(cmd)) < 0.10:
                                nav["stuck_anchor_xy"] = (float(pos[0]), float(pos[1]))
                                nav["stuck_anchor_yaw"] = yaw
                                nav["stuck_anchor_t"] = sim_t
                            elif sim_t - nav["stuck_anchor_t"] > 1.10:
                                nav["escape_until_t"] = sim_t + 1.30
                                nav["stuck_anchor_t"] = sim_t + 1.30
                                nav["escape_count"] += 1
                                nav["replan_needed"] = True
                                if nav["mode"] == "EXPLORE":
                                    if nav["goal"] is not None:
                                        explorer.add_blacklist(float(nav["goal"][0]), float(nav["goal"][1]), sim_t)
                                    explorer.add_blacklist(float(pos[0]), float(pos[1]), sim_t)
                                    explorer.current_target = None
                                    nav["goal"] = None
                                    nav["path_pts"] = []
            else:
                cmd = np.zeros(3, dtype=np.float32)
                nav["gait_mode"] = "EXPLORE_DONE" if (idx == 0 and explorer.completed) else "STANDBY"
                nav["prev_vx"] = 0.0
                nav["pivoting"] = False
                nav["stuck_anchor_xy"] = (float(pos[0]), float(pos[1]))
                nav["stuck_anchor_yaw"] = yaw
                nav["stuck_anchor_t"] = sim_t

            q_pol = q[r["sim_to_pol"]]
            qd_pol = qd[r["sim_to_pol"]]
            obs_batch[idx] = np.concatenate([
                lin_b, ang_b, proj_g, cmd,
                q_pol - r["default_pol"], qd_pol, r["last_action"], r["height_scan"]
            ]).astype(np.float32)
            blend = r["stand_gate"].update(cmd, lin_b, ang_b, 0.02)
            poses_info.append((pos, quat, yaw, lin_b, ang_b, blend))

        with torch.no_grad():
            acts = policy(torch.from_numpy(obs_batch)).numpy()

        for idx, r in enumerate(robots):
            blend = poses_info[idx][5]
            a_pol = (acts[idx] * blend).astype(np.float32)
            r["last_action"] = a_pol.copy()
            r["target_sim"][:] = (r["default_pol"] + ACTION_SCALE * a_pol)[r["pol_to_sim"]]

        if step % 2 == 0:
            t_f = now_mono - t_wall0
            for attr, base, phase in fire_lights:
                flicker = 1.0 + 0.22 * math.sin(7.0 * t_f + phase) + 0.14 * math.sin(14.3 * t_f + phase * 1.9)
                attr.Set(base * flicker)
            for attr, base, phase in emergency_lights:
                pulse = 0.20 + 0.80 * (0.5 + 0.5 * math.sin(4.0 * t_f + phase))
                attr.Set(base * pulse)

        p1, q1, yaw1, lin1, ang1, _ = poses_info[0]
        p2, q2, yaw2, lin2, ang2, _ = poses_info[1]
        update_head_gimbals_and_cameras()
        update_dead_center_follow_cams(p1, yaw1, p2, yaw2, 0.02, sq_ref=sq)

        if not ARGS.headless:
            world.step(render=True)
        elif ARGS.enable_yolo_headless and ((step + 1) % 5 in (0, 2)):
            world.step(render=True)
        else:
            for _sub in range(4):
                world.step(render=False)
        sim_t += 1.0 / 50.0
        step += 1

        sec, nsec = sim_stamp(sim_t)
        clk = Clock()
        clk.clock.sec = sec
        clk.clock.nanosec = nsec
        pub_clock.publish(clk)
        stamp_msg = clk.clock

        if step % 2 == 0:
            tfs = []
            for idx, r in enumerate(robots):
                pos, quat, _y, lb, ab, _bl = poses_info[idx]
                ns = r["ns"]
                tf_m = TransformStamped()
                tf_m.header.stamp = stamp_msg
                tf_m.header.frame_id = "odom"
                tf_m.child_frame_id = f"{ns}/base_link"
                tf_m.transform.translation.x = float(pos[0])
                tf_m.transform.translation.y = float(pos[1])
                tf_m.transform.translation.z = float(pos[2])
                tf_m.transform.rotation.w = float(quat[0])
                tf_m.transform.rotation.x = float(quat[1])
                tf_m.transform.rotation.y = float(quat[2])
                tf_m.transform.rotation.z = float(quat[3])
                tfs.append(tf_m)

                # Dynamic Pan-Tilt Head Camera TF (go2_X/base_link -> go2_X/head_camera_link)
                tf_h = TransformStamped()
                tf_h.header.stamp = stamp_msg
                tf_h.header.frame_id = f"{ns}/base_link"
                tf_h.child_frame_id = f"{ns}/head_camera_link"
                tf_h.transform.translation.x = 0.21
                tf_h.transform.translation.y = 0.0
                tf_h.transform.translation.z = 0.16
                cy_h = math.cos(0.5 * r["head_pan"])
                sy_h = math.sin(0.5 * r["head_pan"])
                cp_h = math.cos(-0.5 * r["head_tilt"])
                sp_h = math.sin(-0.5 * r["head_tilt"])
                tf_h.transform.rotation.w = float(cy_h * cp_h)
                tf_h.transform.rotation.x = float(-sy_h * sp_h)
                tf_h.transform.rotation.y = float(cy_h * sp_h)
                tf_h.transform.rotation.z = float(sy_h * cp_h)
                tfs.append(tf_h)

                od = Odometry()
                od.header.stamp = stamp_msg
                od.header.frame_id = "odom"
                od.child_frame_id = f"{ns}/base_link"
                od.pose.pose.position.x = float(pos[0])
                od.pose.pose.position.y = float(pos[1])
                od.pose.pose.position.z = float(pos[2])
                od.pose.pose.orientation = tf_m.transform.rotation
                od.twist.twist.linear.x = float(lb[0])
                od.twist.twist.linear.y = float(lb[1])
                od.twist.twist.angular.z = float(ab[2])
                r["pub_odom"].publish(od)
                od_ui = Odometry()
                od_ui.header.stamp = stamp_msg
                od_ui.header.frame_id = "map"
                od_ui.child_frame_id = f"robot{idx + 1}/base_link"
                od_ui.pose = od.pose
                od_ui.twist = od.twist
                r["pub_ui_odom"].publish(od_ui)
            tf_broadcaster.sendTransform(tfs)

        # Publish BOTH robots' 1st-person gimbal-stabilized YOLO+OpenCV RGB views (staggered 10 Hz) & 3D Gaze cones!
        if (not ARGS.headless) or ARGS.enable_yolo_headless:
            if step >= 15 and step % 5 == 0:
                publish_head_camera_image(0, stamp_msg, sim_t, [(p1, q1), (p2, q2)])
            elif step >= 15 and step % 5 == 2:
                publish_head_camera_image(1, stamp_msg, sim_t, [(p1, q1), (p2, q2)])
        if step % 5 == 0:
            publish_dual_active_gaze_cones(
                stamp_msg,
                [
                    (float(p1[0]), float(p1[1]), float(p1[2]), float(yaw1)),
                    (float(p2[0]), float(p2[1]), float(p2[2]), float(yaw2)),
                ],
            )

        for idx_c in (0, 1):
            if step % 10 == idx_c * 5:
                rc = robots[idx_c]
                pc, _qc, _yawc, _lbc, _abc, _blc = poses_info[idx_c]
                peerc = poses_info[1 - idx_c][0][:2]
                cm_grid, cm_ox, cm_oy = build_local_costmap_from_persistent(
                    mapper, pc, active_fires, peerc, grid_n=96, res_m=0.05
                )
                cm_msg = OccupancyGrid()
                cm_msg.header.stamp = stamp_msg
                cm_msg.header.frame_id = "map"
                cm_msg.info.resolution = 0.05
                cm_msg.info.width = 96
                cm_msg.info.height = 96
                cm_msg.info.origin.position.x = cm_ox
                cm_msg.info.origin.position.y = cm_oy
                cm_msg.info.origin.orientation.w = 1.0
                cm_msg.data = cm_grid.ravel().tolist()
                rc["pub_costmap"].publish(cm_msg)

                path_msg = RosPath()
                path_msg.header.stamp = stamp_msg
                path_msg.header.frame_id = "map"
                nav = rc["nav"]
                if nav["path_pts"]:
                    pts_show = [(float(pc[0]), float(pc[1]))] + list(nav["path_pts"][nav["path_idx"]:])
                else:
                    pts_show = []
                for px, py in pts_show:
                    ps = PoseStamped()
                    ps.header = path_msg.header
                    ps.pose.position.x = float(px)
                    ps.pose.position.y = float(py)
                    ps.pose.position.z = 0.16
                    ps.pose.orientation.w = 1.0
                    path_msg.poses.append(ps)
                rc["pub_plan"].publish(path_msg)
                rc["pub_ui_plan"].publish(path_msg)
                p_st = "FOLLOWING" if nav["path_pts"] else ("ARRIVED" if nav["mode"] in ("GOAL_HOLD", "SUPPLY_DELIVER") else "IDLE")
                rc["pub_ui_plan_status"].publish(String(data=p_st))

        if step % 25 == 0:
            occ, g_cost = mapper.build_map_and_global_costmap(active_fires)

            map_msg = OccupancyGrid()
            map_msg.header.stamp = stamp_msg
            map_msg.header.frame_id = "map"
            map_msg.info.map_load_time = stamp_msg
            map_msg.info.resolution = mapper.res
            map_msg.info.width = mapper.w
            map_msg.info.height = mapper.h
            map_msg.info.origin.position.x = mapper.ox
            map_msg.info.origin.position.y = mapper.oy
            map_msg.info.origin.orientation.w = 1.0
            map_msg.data = occ.ravel().tolist()
            pub_map.publish(map_msg)

            gcm_msg = OccupancyGrid()
            gcm_msg.header = map_msg.header
            gcm_msg.info = map_msg.info
            gcm_msg.data = g_cost.ravel().tolist()
            pub_global_costmap.publish(gcm_msg)

            publish_scene_and_exploration_markers(
                stamp_msg,
                [(float(p1[0]), float(p1[1]), float(p1[2])), (float(p2[0]), float(p2[1]), float(p2[2]))],
            )
            publish_ui_dashboard_state(stamp_msg)

        if now_mono - last_log >= 2.5:
            v1_spd = float(np.linalg.norm(lin1[:2]))
            v2_spd = float(np.linalg.norm(lin2[:2]))
            latched_cnt = int(np.count_nonzero(mapper.hard_occupied_mask()))
            print(
                f"[t={sim_t:5.1f}s] Go2_1=({p1[0]:6.2f},{p1[1]:5.2f}) v={v1_spd:.2f}m/s w={ang1[2]:+.2f} [{robots[0]['nav']['gait_mode']}] | "
                f"Go2_2=({p2[0]:6.2f},{p2[1]:5.2f}) v={v2_spd:.2f}m/s w={ang2[2]:+.2f} [{robots[1]['nav']['gait_mode']}] | "
                f"free={explorer.reachable_free_m2:.0f}m2 rooms_in={len(explorer.visited_rooms)} blk={len(explorer.confirmed_blocked_rooms)} obs={latched_cnt}",
                flush=True,
            )
            last_log = now_mono

        if ARGS.smoke_s > 0.0 and sim_t >= ARGS.smoke_s:
            if ARGS.verify_json:
                rep = {
                    "sim_t": round(sim_t, 2),
                    "go2_1_pos": [round(float(p1[0]), 3), round(float(p1[1]), 3), round(float(p1[2]), 3)],
                    "go2_2_pos": [round(float(p2[0]), 3), round(float(p2[1]), 3), round(float(p2[2]), 3)],
                    "go2_1_recoveries": robots[0]["recoveries"],
                    "go2_2_recoveries": robots[1]["recoveries"],
                    "reachable_free_m2": round(explorer.reachable_free_m2, 2),
                    "visited_rooms": sorted(explorer.visited_rooms),
                    "confirmed_blocked_rooms": sorted(explorer.confirmed_blocked_rooms),
                    "candidate_frontiers_remaining": len(explorer.candidate_frontiers),
                    "doorway_yield_events": doorway_yield_events,
                    "explorer_completed": explorer.completed,
                    "reported_victims": [
                        {
                            "id": v.cid,
                            "x": round(v.x, 2),
                            "y": round(v.y, 2),
                            "conf": round(v.max_conf, 2),
                            "path_distance_m": round(v.path_distance_m, 2),
                            "delivered": v.delivered,
                        }
                        for v in victim_mgr.reported_victims()
                    ],
                }
                Path(ARGS.verify_json).write_text(json.dumps(rep, indent=2), encoding="utf-8")
                for v in victim_mgr.reported_victims():
                    if v.best_jpeg:
                        (Path(ARGS.verify_json).parent / f"yolo_victim_{v.cid}_opencv.jpg").write_bytes(v.best_jpeg)
            print(f"[SMOKE PASS v4] Completed {sim_t:.2f}s cleanly.", flush=True)
            break

    node.destroy_node()
    rclpy.shutdown()
    simulation_app.close()


if __name__ == "__main__":
    main()
