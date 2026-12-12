#!/usr/bin/env python3
"""Hybrid Classical A* Path Planning + Frontier Exploration + Depth Safety for Go2 RL Running.

Architecture (Zero Nav2 overhead, real-time 30 Hz control):
1. Classical Frontier Exploration on live RTAB-Map 2D /map:
   Finds safe unmapped frontiers and checks reachability via 2D A* (skips unreachable spots behind walls).
2. Classical 2D A* Global Planner with soft wall-clearance cost:
   Plans smooth corridor-centering paths around walls/furniture and publishes /explorer_path for RViz.
3. Pure-Pursuit Lookahead + Depth Camera Safety:
   Follows the A* path smoothly (fast sprint on straightaways, crisp slow turns at corners),
   with immediate Depth-camera obstacle avoidance and automatic replanning.
4. Low-level Locomotion:
   Sends /cmd_vel to the Unitree Go2 RL policy (model_500.pt 2.0m/s RUN or RSS 2026 MoE-CTS).
"""

import argparse
import heapq
import math
import subprocess
import sys
import time
from collections import deque
from datetime import datetime
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import Point, PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid, Path as NavPath
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_srvs.srv import Empty
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

SCRIPT_DIR = Path(__file__).resolve().parent
PROJECT_ROOT = SCRIPT_DIR.parent.parent


def dilate_mask(mask: np.ndarray, radius_cells: int) -> np.ndarray:
    """Fast separable binary dilation in pure NumPy."""
    if radius_cells <= 0 or not np.any(mask):
        return mask
    h, w = mask.shape
    padded = np.pad(mask, radius_cells, mode="constant", constant_values=False)
    horiz = np.zeros((h + 2 * radius_cells, w), dtype=bool)
    for dx in range(2 * radius_cells + 1):
        horiz |= padded[:, dx : dx + w]
    out = np.zeros_like(mask, dtype=bool)
    for dy in range(2 * radius_cells + 1):
        out |= horiz[dy : dy + h, :]
    return out


def astar_2d(
    blocked: np.ndarray,
    soft_cost: np.ndarray,
    start: tuple[int, int],
    goal: tuple[int, int],
    max_expansions: int = 25000,
) -> list[tuple[int, int]] | None:
    """8-connected 2D A* on grid coordinates (gx, gy). Returns list of (gx, gy) or None."""
    h, w = blocked.shape
    sx, sy = start
    gx, gy = goal
    if not (0 <= sx < w and 0 <= sy < h and 0 <= gx < w and 0 <= gy < h):
        return None
    if blocked[gy, gx]:
        return None

    # Allow escaping if robot start cell happens to be inside inflation margin
    start_idx = sy * w + sx
    goal_idx = gy * w + gx
    if start_idx == goal_idx:
        return [start]

    g_score = {start_idx: 0.0}
    came_from: dict[int, int] = {}
    heap: list[tuple[float, int]] = [(math.hypot(gx - sx, gy - sy), start_idx)]
    closed: set[int] = set()

    neighbors = (
        (1, 0, 1.0),
        (-1, 0, 1.0),
        (0, 1, 1.0),
        (0, -1, 1.0),
        (1, 1, 1.4142),
        (1, -1, 1.4142),
        (-1, 1, 1.4142),
        (-1, -1, 1.4142),
    )

    expansions = 0
    while heap and expansions < max_expansions:
        _, cur = heapq.heappop(heap)
        if cur in closed:
            continue
        if cur == goal_idx:
            path = []
            node = cur
            while node in came_from:
                path.append((node % w, node // w))
                node = came_from[node]
            path.append(start)
            path.reverse()
            return path

        closed.add(cur)
        expansions += 1
        cx, cy = cur % w, cur // w
        cur_g = g_score[cur]

        for dx, dy, step_cost in neighbors:
            nx, ny = cx + dx, cy + dy
            if nx < 0 or nx >= w or ny < 0 or ny >= h:
                continue
            n_idx = ny * w + nx
            if n_idx in closed:
                continue
            if blocked[ny, nx]:
                # Only allow stepping out of start inflation within 4 cells of start
                if abs(nx - sx) > 4 or abs(ny - sy) > 4:
                    continue
            tentative_g = cur_g + step_cost + float(soft_cost[ny, nx])
            if tentative_g < g_score.get(n_idx, float("inf")):
                g_score[n_idx] = tentative_g
                came_from[n_idx] = cur
                f = tentative_g + math.hypot(gx - nx, gy - ny)
                heapq.heappush(heap, (f, n_idx))

    return None


def smooth_path(points: list[tuple[float, float]], iterations: int = 3) -> list[tuple[float, float]]:
    """Simple corner-preserving path smoothing for crisp Pure Pursuit tracking."""
    if len(points) <= 2:
        return points
    pts = [list(p) for p in points]
    for _ in range(iterations):
        new_pts = [pts[0]]
        for i in range(1, len(pts) - 1):
            x = 0.25 * pts[i - 1][0] + 0.50 * pts[i][0] + 0.25 * pts[i + 1][0]
            y = 0.25 * pts[i - 1][1] + 0.50 * pts[i][1] + 0.25 * pts[i + 1][1]
            new_pts.append([x, y])
        new_pts.append(pts[-1])
        pts = new_pts
    return [(p[0], p[1]) for p in pts]


class HybridAStarCameraExplorer(Node):
    def __init__(
        self,
        base_frame: str = "base",
        depth_topic: str = "/go2/camera/depth/image_raw",
        min_cluster_cells: int = 6,
        lethal_clearance_m: float = 0.35,
        soft_clearance_m: float = 0.65,
        goal_timeout: float = 25.0,
        scan_duration: float = 2.0,
        max_travel_between_scans: float = 3.5,
        stop_and_scan: bool = True,
        save_map: bool = True,
    ) -> None:
        super().__init__("camera_map_explorer")
        self._base_frame = base_frame
        self._depth_topic = depth_topic
        self._min_cluster_cells = min_cluster_cells
        self._lethal_clearance_m = lethal_clearance_m
        self._soft_clearance_m = soft_clearance_m
        self._goal_timeout = goal_timeout
        self._scan_duration = scan_duration
        self._max_travel_between_scans = max_travel_between_scans
        self._stop_and_scan = stop_and_scan
        self._save_map = save_map

        # Producer-Consumer Map Snapshot Queue:
        # Producer (_on_map) pushes validated RTAB-Map OccupancyGrid snapshots into _map_queue.
        # Consumer (_control_tick) latches a frozen snapshot into _active_map before planning & walking,
        # so navigation NEVER suffers from mid-walk SLAM flicker or CPU/GPU contention.
        self._map_queue: deque[tuple[int, OccupancyGrid]] = deque(maxlen=5)
        self._active_map: OccupancyGrid | None = None
        self._map_seq: int = 0
        self._cam_info: tuple[float, float, float, float, str] | None = None  # (fx, fy, cx, cy, frame_id)
        self._depth_clearance: tuple[float, float, float] | None = None
        self._high_depth_clearance: tuple[float, float, float] | None = None
        # Persistent 2D local obstacle costmap built from 3D height-filtered Depth points
        # (catches BOTH low floor obstacles z>=0.05m AND tall walls/furniture z<=1.50m)
        self._depth_obs_res: float = 0.05
        self._depth_obs_cells: dict[tuple[int, int], float] = {}  # (ix, iy) -> expire_wall
        self._temp_obstacles: list[tuple[float, float, float]] = []  # (wx, wy, expire_wall)
        self._last_high_reroute_wall: float = 0.0
        self._last_path_check_wall: float = 0.0
        self._start_wall: float = time.monotonic()
        self._target: tuple[float, float] | None = None
        self._path_world: list[tuple[float, float]] = []
        self._target_assigned_wall: float = 0.0
        self._last_replan_wall: float = 0.0
        self._candidates: list[tuple[float, float, int]] = []
        self._blacklist: list[tuple[float, float]] = []
        self._no_frontier_since_wall: float | None = None
        self._finished = False

        # Stop-and-Scan state machine: "SCANNING" (RTAB-Map ON -> push queue) <-> "MOVING" (RTAB-Map PAUSED -> read queue)
        self._mode: str = "SCANNING" if stop_and_scan else "MOVING"
        self._slam_paused: bool = False
        self._scan_started_wall: float = 0.0
        self._scan_start_map_seq: int = 0
        self._scan_needs_spin: bool = False
        self._last_scan_pos: tuple[float, float] | None = None

        self._smooth_vx = 0.0
        self._smooth_vy = 0.0
        self._smooth_ang = 0.0
        self._committed_turn = 0.0
        self._commit_until_wall = 0.0
        self._last_log_wall = 0.0
        self._step_count = 0

        self._tf_buffer = Buffer(cache_time=Duration(seconds=30.0))
        self._tf_listener = TransformListener(self._tf_buffer, self)

        self._pause_client = self.create_client(Empty, "/rtabmap/pause")
        self._resume_client = self.create_client(Empty, "/rtabmap/resume")

        tl_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(OccupancyGrid, "/map", self._on_map, tl_qos)
        self.create_subscription(
            CameraInfo,
            "/go2/camera/camera_info",
            self._on_camera_info,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            Image,
            self._depth_topic,
            self._on_depth,
            qos_profile_sensor_data,
        )
        self._cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self._path_pub = self.create_publisher(NavPath, "/explorer_path", 10)
        self._marker_pub = self.create_publisher(MarkerArray, "/frontier_markers", 10)
        self._timer = self.create_timer(1.0 / 30.0, self._control_tick)
        mode_str = "Stop-and-Scan (On-Demand /rtabmap/pause & /resume)" if stop_and_scan else "Continuous SLAM"
        self.get_logger().info(
            f"[HYBRID A*+RL] Mode={mode_str} | Waiting for /map, {self._depth_topic}, and map->{self._base_frame} TF..."
        )

    def _on_map(self, msg: OccupancyGrid) -> None:
        if msg.info.width > 0 and msg.info.height > 0:
            self._map_seq += 1
            # Push into bounded snapshot queue (Producer)
            self._map_queue.append((self._map_seq, msg))
            if self._active_map is None or not self._stop_and_scan:
                self._active_map = msg

    def _consume_latest_map_snapshot(self) -> bool:
        """Consumer: drain queued SLAM snapshots and latch the newest complete map into _active_map."""
        if not self._map_queue:
            return self._active_map is not None
        latest_seq, latest_msg = self._map_queue[-1]
        q_len = len(self._map_queue)
        self._map_queue.clear()
        self._active_map = latest_msg
        self.get_logger().info(
            f"[MAP QUEUE] Consumed snapshot #{latest_seq} (drained {q_len} queued frame(s), "
            f"{latest_msg.info.width}x{latest_msg.info.height})"
        )
        return True

    def _set_rtabmap_paused(self, paused: bool, reason: str) -> None:
        if not self._stop_and_scan or self._slam_paused == paused:
            return
        client = self._pause_client if paused else self._resume_client
        srv_name = "/rtabmap/pause" if paused else "/rtabmap/resume"
        if client.service_is_ready():
            client.call_async(Empty.Request())
            self._slam_paused = paused
            tag = "SLAM PAUSE" if paused else "SLAM RESUME"
            self.get_logger().info(f"[{tag}] Called {srv_name} ({reason})")
        else:
            self.get_logger().debug(f"Waiting for {srv_name} service...")

    def _on_camera_info(self, msg: CameraInfo) -> None:
        fx, fy, cx, cy = float(msg.k[0]), float(msg.k[4]), float(msg.k[2]), float(msg.k[5])
        if fx > 1.0 and fy > 1.0:
            frame = msg.header.frame_id or "FrontCamera"
            self._cam_info = (fx, fy, cx, cy, frame)

    def _enter_scanning(self, now_wall: float, reason: str, spin: bool = False) -> None:
        self._mode = "SCANNING"
        self._scan_started_wall = now_wall
        self._scan_start_map_seq = self._map_seq
        self._scan_needs_spin = spin
        self._smooth_vx = 0.0
        self._smooth_vy = 0.0
        self._smooth_ang = 0.0
        self._publish_cmd(0.0, 0.0, 0.0)
        self._set_rtabmap_paused(False, reason)

    def _is_in_unknown_zone(self, rx: float, ry: float, yaw: float) -> bool:
        """Return True if the path 1.2m ahead has entered unmapped (-1) space of the latched snapshot.

        NOTE: Never check 0.0m directly under the robot's belly (front camera blind spot) —
        only check forward lookahead after moving away from the last scan position.
        """
        m = self._active_map
        if m is None:
            return False
        w, h = m.info.width, m.info.height
        grid = np.asarray(m.data, dtype=np.int8).reshape((h, w))
        px = rx + 1.20 * math.cos(yaw)
        py = ry + 1.20 * math.sin(yaw)
        gx, gy = self._world_to_grid(m, px, py)
        if gx < 0 or gx >= w or gy < 0 or gy >= h:
            return True
        return bool(grid[gy, gx] == -1)

    def _on_depth(self, msg: Image) -> None:
        if msg.height < 10 or msg.width < 10 or msg.encoding != "32FC1":
            return
        dtype = np.dtype(">f4" if msg.is_bigendian else "<f4")
        row_elems = msg.step // 4
        buf = np.frombuffer(msg.data, dtype=dtype)
        if buf.size < msg.height * row_elems:
            return
        d = buf[: msg.height * row_elems].reshape(msg.height, row_elems)[:, : msg.width]
        h, w = d.shape

        # Preferred path: 3D Height-Based Obstacle Detection using CameraInfo + live TF(map -> FrontCamera)
        # Separates flat floor (wz < 0.05m) from REAL low floor debris (0.05m <= wz <= 1.50m) & walls!
        if self._cam_info is not None:
            fx, fy, cx, cy, cam_frame = self._cam_info
            pose = self._get_robot_pose()
            try:
                tf_cam = self._tf_buffer.lookup_transform("map", cam_frame, Time())
            except TransformException:
                tf_cam = None

            if tf_cam is not None and pose is not None:
                rx, ry, yaw = pose
                t = tf_cam.transform.translation
                q = tf_cam.transform.rotation
                qx, qy, qz, qw = q.x, q.y, q.z, q.w
                R = np.array(
                    [
                        [1.0 - 2.0 * (qy * qy + qz * qz), 2.0 * (qx * qy - qz * qw), 2.0 * (qx * qz + qy * qw)],
                        [2.0 * (qx * qy + qz * qw), 1.0 - 2.0 * (qx * qx + qz * qz), 2.0 * (qy * qz - qx * qw)],
                        [2.0 * (qx * qz - qy * qw), 2.0 * (qy * qz + qx * qw), 1.0 - 2.0 * (qx * qx + qy * qy)],
                    ],
                    dtype=np.float32,
                )
                # Subsample by 4x4 for <0.5ms CPU latency
                stride = 4
                vs, us = np.mgrid[0:h:stride, 0:w:stride]
                ds = d[vs, us]
                valid = np.isfinite(ds) & (ds >= 0.20) & (ds <= 4.0)
                if np.any(valid):
                    Z = ds[valid]
                    X = (us[valid] - cx) * Z / fx
                    Y = (vs[valid] - cy) * Z / fy
                    pts_map = R @ np.vstack((X, Y, Z)) + np.array([[t.x], [t.y], [t.z]], dtype=np.float32)
                    wx = pts_map[0]
                    wy = pts_map[1]
                    wz = pts_map[2]

                    # Robot-relative forward (rel_x) and left (rel_y)
                    dx = wx - rx
                    dy = wy - ry
                    c_y, s_y = math.cos(yaw), math.sin(yaw)
                    rel_x = c_y * dx + s_y * dy
                    rel_y = -s_y * dx + c_y * dy

                    # Exclude Go2's own front legs/body footprint
                    not_self = (rel_x > 0.28) | (np.abs(rel_y) > 0.28)

                    # Low + High real obstacles: 5cm above floor up to 1.50m (ignores flat floor & ceiling)
                    obs_mask = not_self & (wz >= 0.05) & (wz <= 1.50) & (rel_x > 0.22) & (rel_x < 3.6)
                    high_mask = not_self & (wz >= 0.35) & (wz <= 1.50) & (rel_x > 0.22) & (rel_x < 3.6)

                    # Stamp 3D obstacles into persistent local costmap cache (quantized 5cm cells, >=2 hits)
                    now_wall = time.monotonic()
                    if np.any(obs_mask):
                        inv_res = 1.0 / self._depth_obs_res
                        ixs = np.floor(wx[obs_mask] * inv_res).astype(np.int32)
                        iys = np.floor(wy[obs_mask] * inv_res).astype(np.int32)
                        coords = np.column_stack((ixs, iys))
                        uniq, counts = np.unique(coords, axis=0, return_counts=True)
                        expire = now_wall + 25.0
                        for (ux, uy), cnt in zip(uniq.tolist(), counts.tolist()):
                            if cnt >= 2:
                                self._depth_obs_cells[(ux, uy)] = expire

                    # Prune expired cells periodically
                    if len(self._depth_obs_cells) > 1500:
                        self._depth_obs_cells = {
                            k: v for k, v in self._depth_obs_cells.items() if v > now_wall
                        }

                    def sector_dist(mask: np.ndarray, y_min: float, y_max: float) -> float:
                        sel = mask & (rel_y >= y_min) & (rel_y <= y_max)
                        if int(np.count_nonzero(sel)) < 3:
                            return 4.0
                        return float(np.percentile(rel_x[sel], 10))

                    # Robot width is ~0.38m -> center corridor [-0.30, +0.30], left [+0.25, +1.05], right [-1.05, -0.25]
                    self._depth_clearance = (
                        sector_dist(obs_mask, 0.25, 1.05),
                        sector_dist(obs_mask, -0.30, 0.30),
                        sector_dist(obs_mask, -1.05, -0.25),
                    )
                    self._high_depth_clearance = (
                        sector_dist(high_mask, 0.25, 1.05),
                        sector_dist(high_mask, -0.30, 0.30),
                        sector_dist(high_mask, -1.05, -0.25),
                    )
                    return

        # Fallback if CameraInfo/TF not ready yet
        high_band = d[int(h * 0.15) : int(h * 0.50), :]
        band = d[int(h * 0.20) : int(h * 0.65), :]
        c1, c2 = w // 3, (2 * w) // 3

        def pct15(patch: np.ndarray) -> float:
            vals = patch[np.isfinite(patch) & (patch >= 0.15) & (patch <= 12.0)]
            if vals.size < 10:
                return 4.0
            return float(np.percentile(vals, 15))

        self._high_depth_clearance = (
            pct15(high_band[:, :c1]),
            pct15(high_band[:, c1:c2]),
            pct15(high_band[:, c2:]),
        )
        self._depth_clearance = (
            pct15(band[:, :c1]),
            pct15(band[:, c1:c2]),
            pct15(band[:, c2:]),
        )

    def _get_robot_pose(self) -> tuple[float, float, float] | None:
        try:
            tf = self._tf_buffer.lookup_transform("map", self._base_frame, Time())
        except TransformException:
            return None
        t = tf.transform.translation
        q = tf.transform.rotation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )
        return float(t.x), float(t.y), yaw

    def _is_blacklisted(self, x: float, y: float, radius: float = 1.0) -> bool:
        return any(math.hypot(x - bx, y - by) < radius for bx, by in self._blacklist)

    def _world_to_grid(self, m: OccupancyGrid, x: float, y: float) -> tuple[int, int]:
        gx = int((x - m.info.origin.position.x) / m.info.resolution)
        gy = int((y - m.info.origin.position.y) / m.info.resolution)
        return gx, gy

    def _grid_to_world(self, m: OccupancyGrid, gx: int, gy: int) -> tuple[float, float]:
        x = m.info.origin.position.x + (gx + 0.5) * m.info.resolution
        y = m.info.origin.position.y + (gy + 0.5) * m.info.resolution
        return x, y

    def _build_cost_layers(self, m: OccupancyGrid) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Return (grid, blocked_mask, soft_cost_grid) fusing SLAM /map + 3D Depth low/high obstacles."""
        w, h = m.info.width, m.info.height
        res = max(m.info.resolution, 1e-3)
        grid = np.asarray(m.data, dtype=np.int8).reshape((h, w))

        occupied = (grid >= 50).copy()

        # Fuse persistent 3D Depth-detected obstacles (including low floor debris z>=0.05m!)
        # BEFORE dilation so A* costmap inflates & routes around floor obstacles just like walls!
        now_wall = time.monotonic()
        self._depth_obs_cells = {k: v for k, v in self._depth_obs_cells.items() if v > now_wall}
        ox0 = m.info.origin.position.x
        oy0 = m.info.origin.position.y
        obs_res = self._depth_obs_res
        for ix, iy in self._depth_obs_cells:
            wx = (ix + 0.5) * obs_res
            wy = (iy + 0.5) * obs_res
            gx = int((wx - ox0) / res)
            gy = int((wy - oy0) / res)
            if 0 <= gx < w and 0 <= gy < h:
                occupied[gy, gx] = True

        lethal_r = max(1, int(self._lethal_clearance_m / res))
        soft_r = max(lethal_r + 1, int(self._soft_clearance_m / res))

        lethal_mask = dilate_mask(occupied, lethal_r)
        soft_mask = dilate_mask(occupied, soft_r)

        # Stamp recent emergency high-obstacle points into blocked mask
        self._temp_obstacles = [o for o in self._temp_obstacles if o[2] > now_wall]
        obs_r_cells = max(2, int(0.55 / res))
        for ox, oy, _ in self._temp_obstacles:
            gx, gy = self._world_to_grid(m, ox, oy)
            x0, x1 = max(0, gx - obs_r_cells), min(w, gx + obs_r_cells + 1)
            y0, y1 = max(0, gy - obs_r_cells), min(h, gy + obs_r_cells + 1)
            if x0 < x1 and y0 < y1:
                lethal_mask[y0:y1, x0:x1] = True

        # Unknown cells are softly penalized so A* prefers known free corridors
        soft_cost = np.zeros((h, w), dtype=np.float32)
        soft_cost[soft_mask] += 3.5
        soft_cost[grid == -1] += 2.0
        return grid, lethal_mask, soft_cost

    def _is_path_blocked_by_depth_obs(self, rx: float, ry: float, lookahead_m: float = 2.2) -> bool:
        """Check if any newly detected 3D floor/wall obstacle intersects our upcoming A* path."""
        if not self._path_world or not self._depth_obs_cells:
            return False
        closest_i = min(
            range(len(self._path_world)),
            key=lambda i: (self._path_world[i][0] - rx) ** 2 + (self._path_world[i][1] - ry) ** 2,
        )
        inv_res = 1.0 / self._depth_obs_res
        check_r = max(2, int(0.28 * inv_res))
        dist_acc = 0.0
        prev_x, prev_y = self._path_world[closest_i]
        for px, py in self._path_world[closest_i + 1 :]:
            dist_acc += math.hypot(px - prev_x, py - prev_y)
            prev_x, prev_y = px, py
            if dist_acc > lookahead_m:
                break
            cx = int(math.floor(px * inv_res))
            cy = int(math.floor(py * inv_res))
            for dx in range(-check_r, check_r + 1, 2):
                for dy in range(-check_r, check_r + 1, 2):
                    if (cx + dx, cy + dy) in self._depth_obs_cells:
                        return True
        return False

    def _has_unknown_nearby(self, x: float, y: float, radius: float = 0.75) -> bool:
        m = self._active_map
        if m is None:
            return True
        w, h = m.info.width, m.info.height
        res = m.info.resolution
        cx, cy = self._world_to_grid(m, x, y)
        r_cells = max(1, int(radius / res))
        x0, x1 = max(0, cx - r_cells), min(w, cx + r_cells + 1)
        y0, y1 = max(0, cy - r_cells), min(h, cy + r_cells + 1)
        if x0 >= x1 or y0 >= y1:
            return False
        grid = np.asarray(m.data, dtype=np.int8).reshape((h, w))
        return bool(np.any(grid[y0:y1, x0:x1] == -1))

    def _find_frontiers(
        self, m: OccupancyGrid, grid: np.ndarray, lethal_mask: np.ndarray, rx: float, ry: float
    ) -> list[tuple[float, float, int]]:
        w, h = m.info.width, m.info.height
        free = (grid >= 0) & (grid < 50)
        unknown = grid == -1

        adj_unknown = np.zeros_like(free)
        adj_unknown[1:, :] |= unknown[:-1, :]
        adj_unknown[:-1, :] |= unknown[1:, :]
        adj_unknown[:, 1:] |= unknown[:, :-1]
        adj_unknown[:, :-1] |= unknown[:, 1:]

        frontier_mask = free & (~lethal_mask) & adj_unknown
        fy, fx = np.nonzero(frontier_mask)
        if len(fx) == 0:
            return []

        visited = np.zeros((h, w), dtype=bool)
        clusters: list[tuple[float, float, int]] = []
        for sy, sx in zip(fy.tolist(), fx.tolist()):
            if visited[sy, sx]:
                continue
            q = deque([(sy, sx)])
            visited[sy, sx] = True
            cells: list[tuple[int, int]] = []
            while q:
                cy, cx = q.popleft()
                cells.append((cy, cx))
                for dy in (-1, 0, 1):
                    for dx in (-1, 0, 1):
                        if dy == 0 and dx == 0:
                            continue
                        ny, nx = cy + dy, cx + dx
                        if 0 <= ny < h and 0 <= nx < w and not visited[ny, nx] and frontier_mask[ny, nx]:
                            visited[ny, nx] = True
                            q.append((ny, nx))

            if len(cells) < self._min_cluster_cells:
                continue

            # Pick cell closest to cluster centroid (guaranteed free & safe!)
            mean_cx = sum(c[1] for c in cells) / len(cells)
            mean_cy = sum(c[0] for c in cells) / len(cells)
            best_c = min(cells, key=lambda c: (c[1] - mean_cx) ** 2 + (c[0] - mean_cy) ** 2)
            gx, gy = self._grid_to_world(m, best_c[1], best_c[0])
            dist = math.hypot(gx - rx, gy - ry)
            if dist < 0.75 or self._is_blacklisted(gx, gy):
                continue
            clusters.append((gx, gy, len(cells)))

        clusters.sort(key=lambda c: math.hypot(c[0] - rx, c[1] - ry))
        return clusters

    def _plan_to(
        self,
        m: OccupancyGrid,
        blocked: np.ndarray,
        soft_cost: np.ndarray,
        rx: float,
        ry: float,
        tx: float,
        ty: float,
    ) -> list[tuple[float, float]] | None:
        start = self._world_to_grid(m, rx, ry)
        goal = self._world_to_grid(m, tx, ty)
        grid_path = astar_2d(blocked, soft_cost, start, goal)
        if grid_path is None or len(grid_path) < 2:
            return None
        # Subsample every 2 cells then smooth
        sampled = grid_path[::2]
        if sampled[-1] != grid_path[-1]:
            sampled.append(grid_path[-1])
        world_pts = [self._grid_to_world(m, gx, gy) for gx, gy in sampled]
        return smooth_path(world_pts, iterations=3)

    def _publish_path(self) -> None:
        msg = NavPath()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        for px, py in self._path_world:
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x = px
            ps.pose.position.y = py
            ps.pose.position.z = 0.08
            ps.pose.orientation.w = 1.0
            msg.poses.append(ps)
        self._path_pub.publish(msg)

    def _publish_markers(self, robot_xy: tuple[float, float] | None = None) -> None:
        arr = MarkerArray()
        stamp = self.get_clock().now().to_msg()

        cand = Marker()
        cand.header.frame_id = "map"
        cand.header.stamp = stamp
        cand.ns = "frontier_candidates"
        cand.id = 0
        cand.type = Marker.SPHERE_LIST
        cand.action = Marker.ADD
        cand.scale.x = 0.22
        cand.scale.y = 0.22
        cand.scale.z = 0.22
        cand.color.r = 1.0
        cand.color.g = 0.85
        cand.color.b = 0.1
        cand.color.a = 0.85
        for fx, fy, _ in self._candidates[:25]:
            cand.points.append(Point(x=fx, y=fy, z=0.12))
        arr.markers.append(cand)

        sel = Marker()
        sel.header.frame_id = "map"
        sel.header.stamp = stamp
        sel.ns = "frontier_target"
        sel.id = 1
        sel.type = Marker.CYLINDER
        if self._target is not None:
            sel.action = Marker.ADD
            sel.pose.position.x = self._target[0]
            sel.pose.position.y = self._target[1]
            sel.pose.position.z = 0.30
            sel.pose.orientation.w = 1.0
            sel.scale.x = 0.35
            sel.scale.y = 0.35
            sel.scale.z = 0.60
            sel.color.r = 0.0
            sel.color.g = 0.9
            sel.color.b = 1.0
            sel.color.a = 0.9
        else:
            sel.action = Marker.DELETE
        arr.markers.append(sel)

        if robot_xy is not None:
            status_txt = Marker()
            status_txt.header.frame_id = "map"
            status_txt.header.stamp = stamp
            status_txt.ns = "slam_mode"
            status_txt.id = 2
            status_txt.type = Marker.TEXT_VIEW_FACING
            status_txt.action = Marker.ADD
            status_txt.pose.position.x = robot_xy[0]
            status_txt.pose.position.y = robot_xy[1]
            status_txt.pose.position.z = 1.1
            status_txt.pose.orientation.w = 1.0
            status_txt.scale.z = 0.32
            if self._mode == "SCANNING":
                status_txt.text = "SCANNING [RTAB-Map ON]"
                status_txt.color.r = 1.0
                status_txt.color.g = 0.6
                status_txt.color.b = 0.0
            else:
                status_txt.text = "MOVING [RTAB-Map PAUSED]"
                status_txt.color.r = 0.1
                status_txt.color.g = 1.0
                status_txt.color.b = 0.4
            status_txt.color.a = 0.95
            arr.markers.append(status_txt)

        # Visualize 3D Depth-detected low/high obstacles fused into A* costmap (red squares in RViz)
        obs_m = Marker()
        obs_m.header.frame_id = "map"
        obs_m.header.stamp = stamp
        obs_m.ns = "depth_obstacles"
        obs_m.id = 3
        obs_m.type = Marker.CUBE_LIST
        obs_m.action = Marker.ADD
        obs_m.scale.x = self._depth_obs_res
        obs_m.scale.y = self._depth_obs_res
        obs_m.scale.z = 0.08
        obs_m.color.r = 1.0
        obs_m.color.g = 0.15
        obs_m.color.b = 0.15
        obs_m.color.a = 0.85
        obs_res = self._depth_obs_res
        for idx, (ix, iy) in enumerate(self._depth_obs_cells.keys()):
            if idx >= 800:
                break
            obs_m.points.append(Point(x=(ix + 0.5) * obs_res, y=(iy + 0.5) * obs_res, z=0.05))
        arr.markers.append(obs_m)

        self._marker_pub.publish(arr)

    def _publish_cmd(self, lin_x: float, ang_z: float, lin_y: float = 0.0) -> None:
        msg = Twist()
        msg.linear.x = float(lin_x)
        msg.linear.y = float(lin_y)
        msg.angular.z = float(ang_z)
        self._cmd_pub.publish(msg)

    def _save_2d_map(self) -> None:
        maps_dir = PROJECT_ROOT / "ares_maps"
        maps_dir.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        prefix = maps_dir / f"hospital_2d_map_{stamp}"
        self.get_logger().info(f"[MAP SAVE] Saving completed 2D map to {prefix}.{{pgm,yaml}}")
        subprocess.run(
            [
                "ros2",
                "run",
                "nav2_map_server",
                "map_saver_cli",
                "-f",
                str(prefix),
                "--ros-args",
                "-p",
                "use_sim_time:=true",
            ],
            check=False,
        )

    def _select_new_target_with_astar(self, rx: float, ry: float, now_wall: float) -> None:
        m = self._active_map
        if m is None:
            return
        grid, blocked, soft_cost = self._build_cost_layers(m)
        self._candidates = self._find_frontiers(m, grid, blocked, rx, ry)

        # Try up to 12 nearest frontiers and pick the FIRST one with a valid A* path!
        for gx, gy, size in self._candidates[:12]:
            path = self._plan_to(m, blocked, soft_cost, rx, ry, gx, gy)
            if path is not None:
                self._no_frontier_since_wall = None
                self._target = (gx, gy)
                self._path_world = path
                self._target_assigned_wall = now_wall
                self._last_replan_wall = now_wall
                self._step_count += 1
                self._publish_markers((rx, ry))
                self._publish_path()
                dist = math.hypot(gx - rx, gy - ry)
                self.get_logger().info(
                    f"[A* TARGET #{self._step_count:03d}] ({gx:.2f}, {gy:.2f}) "
                    f"dist={dist:.2f}m path_pts={len(path)} cells={size}"
                )
                return
            else:
                self._blacklist.append((gx, gy))

        self._target = None
        self._path_world = []
        self._publish_markers((rx, ry))
        self._publish_path()
        if self._no_frontier_since_wall is None:
            self._no_frontier_since_wall = now_wall
            self.get_logger().info("[SCAN] No A*-reachable frontier -> rotating 360 deg to scan...")
        elif now_wall - self._no_frontier_since_wall >= 18.0:
            # First retry by clearing stale blacklist so transient obstacles don't prematurely end mapping
            if self._blacklist:
                self.get_logger().info(
                    f"[RETRY] Clearing {len(self._blacklist)} blacklisted frontier(s) and continuing scan..."
                )
                self._blacklist.clear()
                self._no_frontier_since_wall = now_wall
            elif (now_wall - self._start_wall) >= 90.0 and not self._finished:
                self._finished = True
                self._publish_cmd(0.0, 0.0, 0.0)
                self.get_logger().info("[EXPLORER DONE] All reachable areas mapped!")
                if self._save_map:
                    self._save_2d_map()
            else:
                self._no_frontier_since_wall = now_wall

    def _get_lookahead_point(self, rx: float, ry: float, lookahead_m: float) -> tuple[float, float]:
        if not self._path_world:
            return self._target if self._target is not None else (rx, ry)
        # Find closest point on path, then march forward by lookahead_m
        closest_i = min(
            range(len(self._path_world)),
            key=lambda i: (self._path_world[i][0] - rx) ** 2 + (self._path_world[i][1] - ry) ** 2,
        )
        for i in range(closest_i, len(self._path_world)):
            px, py = self._path_world[i]
            if math.hypot(px - rx, py - ry) >= lookahead_m:
                return px, py
        return self._path_world[-1]

    def _control_tick(self) -> None:
        if self._finished:
            self._publish_cmd(0.0, 0.0)
            return

        pose = self._get_robot_pose()
        if pose is None or self._active_map is None or self._depth_clearance is None:
            return

        rx, ry, yaw = pose
        now_wall = time.monotonic()
        d_left, d_center, d_right = self._depth_clearance
        h_left, h_center, h_right = (
            self._high_depth_clearance if self._high_depth_clearance is not None else self._depth_clearance
        )

        # ---- STATE 1: SCANNING (Producer: RTAB-Map ACTIVE -> push snapshots to _map_queue) ----
        if self._stop_and_scan and self._mode == "SCANNING":
            if self._scan_started_wall == 0.0:
                self._enter_scanning(now_wall, "initial map scan", spin=False)
            elapsed = now_wall - self._scan_started_wall
            got_fresh_map = len(self._map_queue) > 0 and self._map_seq > self._scan_start_map_seq
            self._publish_markers((rx, ry))

            # Stand steady for clean RGB-D capture (or rotate slowly if previous scan found no frontier)
            if self._scan_needs_spin:
                self._publish_cmd(0.0, 0.55)
            else:
                self._publish_cmd(0.0, 0.0)

            if elapsed >= self._scan_duration and (got_fresh_map or elapsed >= self._scan_duration + 1.5):
                # Consumer: pop & latch the latest snapshot from the SLAM queue
                self._consume_latest_map_snapshot()
                self._last_scan_pos = (rx, ry)
                self._select_new_target_with_astar(rx, ry, now_wall)
                if self._target is not None:
                    # Freeze RTAB-Map while moving -> ZERO SLAM bottleneck & ZERO map flicker!
                    self._mode = "MOVING"
                    self._scan_needs_spin = False
                    self._set_rtabmap_paused(True, f"moving on queued snapshot to {self._target}")
                    self._publish_markers((rx, ry))
                else:
                    # No reachable frontier yet -> keep RTAB-Map ON and spin slowly to reveal surroundings
                    self._scan_needs_spin = True
                    self._scan_started_wall = now_wall
                    self._scan_start_map_seq = self._map_seq
            return

        # ---- STATE 2: MOVING (RTAB-Map PAUSED, fused A* Costmap + 3D Depth + Holonomic Go2 tracking) ----
        need_new_target = self._target is None

        # Immediate A* replan whenever newly detected 3D floor/wall obstacles block our planned path!
        if (
            self._target is not None
            and (now_wall - self._last_path_check_wall >= 0.25)
            and self._is_path_blocked_by_depth_obs(rx, ry, lookahead_m=2.2)
        ):
            self._last_path_check_wall = now_wall
            m = self._active_map
            _, blocked, soft_cost = self._build_cost_layers(m)
            gx, gy = self._target
            new_path = self._plan_to(m, blocked, soft_cost, rx, ry, gx, gy)
            if new_path is not None:
                self._path_world = new_path
                self._publish_path()
                self._publish_markers((rx, ry))
                self.get_logger().info(
                    f"[OBSTACLE REPLAN] 3D Depth obstacle on path -> A* rerouted ({len(new_path)} pts)"
                )
            else:
                self._blacklist.append((gx, gy))
                self._target = None
                self.get_logger().info("[OBSTACLE REROUTE] Current target blocked -> selecting alternate frontier")
                need_new_target = True

        high_blocked_ahead = (0.15 < h_center < 1.15)
        if high_blocked_ahead and (now_wall - self._last_high_reroute_wall >= 2.5):
            self._last_high_reroute_wall = now_wall
            ox = rx + h_center * math.cos(yaw)
            oy = ry + h_center * math.sin(yaw)
            self._temp_obstacles.append((ox, oy, now_wall + 25.0))
            if self._target is not None and not need_new_target:
                gx, gy = self._target
                to_goal_yaw = math.atan2(gy - ry, gx - rx)
                rel_angle = abs(math.atan2(math.sin(to_goal_yaw - yaw), math.cos(to_goal_yaw - yaw)))
                if rel_angle < 0.70:
                    self._blacklist.append((gx, gy))
                    self.get_logger().info(
                        f"[HIGH-OBS REROUTE] Tall obstacle at {h_center:.2f}m ahead -> replanning A*!"
                    )
                    need_new_target = True

        if self._stop_and_scan and self._target is not None:
            gx, gy = self._target
            dist = math.hypot(gx - rx, gy - ry)
            travelled = (
                math.hypot(rx - self._last_scan_pos[0], ry - self._last_scan_pos[1])
                if self._last_scan_pos is not None
                else 0.0
            )
            if dist < 0.70:
                self.get_logger().info(f"[REACHED] ({gx:.2f}, {gy:.2f}) -> stopping to scan new area")
                self._target = None
                self._enter_scanning(now_wall, "reached frontier target", spin=False)
                return
            if travelled >= 0.85 and self._is_in_unknown_zone(rx, ry, yaw):
                self.get_logger().info(f"[UNMAPPED AHEAD] pos=({rx:.2f},{ry:.2f}) -> resuming RTAB-Map to queue new map")
                self._target = None
                self._enter_scanning(now_wall, "approached unmapped frontier", spin=False)
                return
            if travelled >= self._max_travel_between_scans:
                self.get_logger().info(f"[CHECKPOINT {travelled:.1f}m] Periodic scan to stitch map")
                self._target = None
                self._enter_scanning(now_wall, "periodic distance checkpoint", spin=False)
                return
            if now_wall - self._target_assigned_wall > self._goal_timeout:
                self.get_logger().warning(f"[TIMEOUT] ({gx:.2f}, {gy:.2f}) -> blacklisting & rescanning")
                self._blacklist.append((gx, gy))
                self._target = None
                self._enter_scanning(now_wall, "goal timeout", spin=True)
                return

        if not self._stop_and_scan and self._target is not None and not need_new_target:
            gx, gy = self._target
            dist = math.hypot(gx - rx, gy - ry)
            if dist < 0.70:
                self.get_logger().info(f"[REACHED] ({gx:.2f}, {gy:.2f}) -> next A* frontier")
                need_new_target = True
            elif not self._has_unknown_nearby(gx, gy, radius=0.70):
                self.get_logger().info(f"[MAPPED] ({gx:.2f}, {gy:.2f}) mapped -> next A* frontier")
                need_new_target = True
            elif now_wall - self._target_assigned_wall > self._goal_timeout:
                self.get_logger().warning(f"[TIMEOUT] ({gx:.2f}, {gy:.2f}) -> blacklisting")
                self._blacklist.append((gx, gy))
                need_new_target = True
            elif now_wall - self._last_replan_wall >= 1.5:
                # Replan A* on updated map to adapt to newly discovered walls/furniture
                m = self._active_map
                _, blocked, soft_cost = self._build_cost_layers(m)
                new_path = self._plan_to(m, blocked, soft_cost, rx, ry, gx, gy)
                self._last_replan_wall = now_wall
                if new_path is not None:
                    self._path_world = new_path
                    self._publish_path()
                else:
                    self._blacklist.append((gx, gy))
                    need_new_target = True

        if need_new_target:
            self._select_new_target_with_astar(rx, ry, now_wall)
            if self._target is None:
                if not self._finished:
                    self._smooth_vx = 0.0
                    self._smooth_vy = 0.0
                    self._smooth_ang = 0.55
                    self._publish_cmd(0.0, 0.55, 0.0)
                else:
                    self._publish_cmd(0.0, 0.0, 0.0)
                return

        gx, gy = self._target
        goal_dist = math.hypot(gx - rx, gy - ry)

        # Tight Pure Pursuit lookahead (0.42~0.75m, shrinks near obstacles to eliminate corner cutting!)
        near_obs = min(d_left, d_center, d_right) < 1.25
        lookahead = 0.42 if near_obs else float(np.clip(0.45 + 0.25 * abs(self._smooth_vx), 0.45, 0.75))
        lx, ly = self._get_lookahead_point(rx, ry, lookahead)
        desired_yaw = math.atan2(ly - ry, lx - rx)
        yaw_err = math.atan2(math.sin(desired_yaw - yaw), math.cos(desired_yaw - yaw))

        # Robot-frame lateral offset to lookahead point (for holonomic quadruped side-stepping vy!)
        dx_l, dy_l = lx - rx, ly - ry
        lat_err = -math.sin(yaw) * dx_l + math.cos(yaw) * dy_l

        # 3D Depth obstacle avoidance + tight holonomic A* Pure Pursuit (vx, vy, wz)
        target_vy = 0.0
        if d_center < 0.55:
            # Immediate floor/wall obstacle right in front -> pause forward motion & sidestep + turn cleanly
            if now_wall >= self._commit_until_wall or self._committed_turn == 0.0:
                if abs(d_left - d_right) < 0.20:
                    self._committed_turn = 1.0 if yaw_err >= 0.0 else -1.0
                else:
                    self._committed_turn = 1.0 if d_left > d_right else -1.0
                self._commit_until_wall = now_wall + 0.7
            target_vx = -0.15 if d_center < 0.38 else 0.05
            target_vy = 0.38 * self._committed_turn
            target_ang = 0.85 * self._committed_turn
        elif d_center < 1.05 or min(d_left, d_right) < 0.52:
            # Close floor/wall obstacle -> slow down & sidestep laterally around it
            if now_wall >= self._commit_until_wall or self._committed_turn == 0.0:
                if abs(d_left - d_right) < 0.25:
                    self._committed_turn = 1.0 if yaw_err >= 0.0 else -1.0
                else:
                    self._committed_turn = 1.0 if d_left > d_right else -1.0
                self._commit_until_wall = now_wall + 0.45
            target_vx = 0.35
            target_vy = 0.32 * self._committed_turn
            target_ang = 0.75 * self._committed_turn
        else:
            self._committed_turn = 0.0
            if abs(yaw_err) > 0.70:
                # Sharp corner -> rotate smoothly in place / slow pivot so Go2 doesn't cut the corner
                target_vx = 0.20
                target_vy = float(np.clip(0.35 * lat_err, -0.25, 0.25))
                target_ang = 0.85 if yaw_err >= 0.0 else -0.85
            elif abs(yaw_err) > 0.25:
                # Curve along A* avoidance detour -> combine yaw + lateral tracking
                target_vx = min(0.75, max(0.45, goal_dist * 0.65))
                target_vy = float(np.clip(0.50 * lat_err, -0.30, 0.30))
                target_ang = float(np.clip(1.25 * yaw_err, -0.80, 0.80))
            else:
                # Open straight corridor -> steady athletic trot/run (up to 1.15 m/s) locked onto A* centerline
                target_vx = min(1.15, max(0.60, goal_dist * 0.85))
                target_vy = float(np.clip(0.45 * lat_err, -0.22, 0.22))
                target_ang = float(np.clip(1.05 * yaw_err, -0.55, 0.55))

        # Crisp single-stage smoothing (responsive dodging without sluggish lag)
        alpha = 0.40
        self._smooth_vx = (1.0 - alpha) * self._smooth_vx + alpha * target_vx
        self._smooth_vy = (1.0 - alpha) * self._smooth_vy + alpha * target_vy
        self._smooth_ang = (1.0 - alpha) * self._smooth_ang + alpha * target_ang
        self._publish_cmd(self._smooth_vx, self._smooth_ang, self._smooth_vy)

        if now_wall - self._last_log_wall >= 3.0:
            self._last_log_wall = now_wall
            self.get_logger().info(
                f"[A* TRACK] pos=({rx:.2f},{ry:.2f}) -> goal=({gx:.2f},{gy:.2f}) dist={goal_dist:.2f}m "
                f"obs3D(L/C/R)=({d_left:.2f}/{d_center:.2f}/{d_right:.2f})m cells={len(self._depth_obs_cells)} "
                f"cmd=(vx={self._smooth_vx:.2f},vy={self._smooth_vy:.2f},wz={self._smooth_ang:.2f})"
            )


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--base-frame", default="base", help="Robot base TF frame (default: base for Go2)")
    parser.add_argument(
        "--depth-topic",
        default="/go2/camera/depth/image_raw",
        help="Depth image topic (default: /go2/camera/depth/image_raw)",
    )
    parser.add_argument("--goal-timeout", type=float, default=25.0)
    parser.add_argument("--scan-duration", type=float, default=2.0, help="Seconds to pause and scan with RTAB-Map")
    parser.add_argument(
        "--max-travel-between-scans",
        type=float,
        default=3.5,
        help="Max meters to travel with RTAB-Map paused before taking a fresh scan",
    )
    parser.add_argument(
        "--continuous-slam",
        action="store_true",
        help="Disable Stop-and-Scan pausing and keep RTAB-Map running continuously",
    )
    parser.add_argument("--no-save-map", action="store_true")
    args, ros_args = parser.parse_known_args()

    rclpy.init(args=ros_args)
    node = HybridAStarCameraExplorer(
        base_frame=args.base_frame,
        depth_topic=args.depth_topic,
        goal_timeout=args.goal_timeout,
        scan_duration=args.scan_duration,
        max_travel_between_scans=args.max_travel_between_scans,
        stop_and_scan=not args.continuous_slam,
        save_map=not args.no_save_map,
    )
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            try:
                node._publish_cmd(0.0, 0.0)
            except Exception:
                pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
