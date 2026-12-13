#!/usr/bin/env python3
"""Ultra-Lightweight 360° LiDAR + 2.5D Depth-to-2D OccupancyGrid Mapper.

Key features:
1. Sensor Fusion (Best of both worlds):
   - 360° 2D LiDAR (/scan): maps full 360° walls and measured corridors; no-return rays clear up to 4m.
   - Optional support LiDAR (/robot2/scan): adds coverage around the second Go2 using its own TF frame.
   - Front Downward Depth (/go2/camera/depth/image_raw): 3D height-filtered (0.05m <= wz <= 1.65m)
     low floor debris & obstacle detection. Confirmed floor obstacles are LATCHED so high horizontal
     LiDAR rays passing over low floor debris NEVER erase them!
2. Exact Time Synchronization:
   - Uses ROS clock (use_sim_time compatible) exclusively — zero wall-clock drift.
   - Looks up TF at exact sensor message timestamp (msg.header.stamp), falling back to latest TF
     only if extrapolation fails -> crisp, un-smeared walls during fast Go2 sprints & turns.
3. Zero RViz Flicker:
   - Publishes a fixed-size OccupancyGrid (32m x 20m @ 0.05m/cell = 640x400) with fixed origin,
     so RViz allocates the texture ONCE and updates cells smoothly in place.
4. Reliable Auto-Save (.pgm + .yaml):
   - Periodically saves cropped standard ROS 2 map files every 20s sim-time and on clean shutdown
     directly via pure Python/NumPy (no external map_saver_cli hang).
"""

import argparse
import json
import math
import sys
import threading
from datetime import datetime
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformException, TransformListener

SCRIPT_DIR = Path(__file__).resolve().parent
PROJECT_ROOT = SCRIPT_DIR.parent.parent


def _classify_scan_rays(
    ranges: np.ndarray,
    range_min: float,
    range_max: float,
    no_return_free_range: float,
) -> tuple[np.ndarray, np.ndarray]:
    """Keep invalid readings unknown and conservatively cap finite no-return rays."""
    valid_hit = np.isfinite(ranges) & (ranges >= range_min) & (ranges < range_max - 0.15)
    no_return = np.isfinite(ranges) & ((ranges < 0.0) | (ranges >= range_max - 0.15))
    free_ray_len = np.zeros_like(ranges, dtype=np.float32)
    free_ray_len[valid_hit] = np.minimum(ranges[valid_hit], 8.5)
    free_ray_len[no_return] = min(no_return_free_range, 8.5)
    return valid_hit, free_ray_len


class LightweightFusion2DMapper(Node):
    def __init__(
        self,
        depth_topic: str = "/go2/camera/depth/image_raw",
        camera_info_topic: str = "/go2/camera/camera_info",
        scan_topic: str = "/scan",
        support_scan_topic: str | None = None,
        odom_frame: str = "world",
        base_frame: str = "base",
        map_frame: str = "map",
        resolution: float = 0.05,
        x_min: float = -20.0,
        x_max: float = 12.0,
        y_min: float = -8.0,
        y_max: float = 12.0,
        min_obstacle_z: float = 0.12,
        max_obstacle_z: float = 1.65,
        depth_max_range: float = 2.8,
        lidar_max_range: float = 12.0,
        lidar_no_return_range: float = 4.0,
        stride: int = 3,
        autosave_interval_s: float = 20.0,
    ) -> None:
        super().__init__("lightweight_depth_mapper")
        self._odom_frame = odom_frame
        self._base_frame = base_frame
        self._map_frame = map_frame
        self._res = float(resolution)
        self._inv_res = 1.0 / self._res
        self._x_min = float(x_min)
        self._y_min = float(y_min)
        self._w = int(math.ceil((x_max - x_min) / self._res))
        self._h = int(math.ceil((y_max - y_min) / self._res))
        self._min_obs_z = float(min_obstacle_z)
        self._max_obs_z = float(max_obstacle_z)
        self._depth_max_range = float(depth_max_range)
        self._lidar_max_range = float(lidar_max_range)
        self._lidar_no_return_range = float(lidar_no_return_range)
        self._stride = max(1, int(stride))
        self._autosave_interval_s = float(autosave_interval_s)

        # 2-Layer Fixed-size Costmap Grids (Nav2 Layered-Costmap concept, zero RViz flicker!):
        # Layer 1 (_lidar_lo): 360° LiDAR walls & free corridors (z >= 0.45m).
        # Layer 2 (_depth_lo): Front downward Depth floor & mid obstacles (0.12m <= z <= 1.65m).
        # Separating the two layers guarantees that high horizontal LiDAR beams (z=0.45m)
        # passing OVER low floor obstacles NEVER erase the Depth obstacle layer!
        self._lock = threading.Lock()
        self._lidar_lo = np.zeros((self._h, self._w), dtype=np.float32)
        self._lidar_seen = np.zeros((self._h, self._w), dtype=bool)
        self._wall_latch = np.zeros((self._h, self._w), dtype=bool)

        self._depth_lo = np.zeros((self._h, self._w), dtype=np.float32)
        self._depth_seen = np.zeros((self._h, self._w), dtype=bool)
        self._depth_tall_lo = np.zeros((self._h, self._w), dtype=np.float32)
        self._dirty = False

        self._cam_info: tuple[float, float, float, float, str] | None = None
        self._detected_people: list[dict] = []
        self._depth_frames = 0
        self._scan_frames = 0
        self._last_log_sim = 0.0
        self._last_save_sim = 0.0

        self._tf_buffer = Buffer(cache_time=Duration(seconds=30.0))
        self._tf_listener = TransformListener(self._tf_buffer, self)

        # Dedicated CallbackGroups: LiDAR / Depth / Map-Publish+Disk-Save run concurrently!
        self._lidar_cb_group = MutuallyExclusiveCallbackGroup()
        self._depth_cb_group = MutuallyExclusiveCallbackGroup()
        self._pub_cb_group = MutuallyExclusiveCallbackGroup()

        # Static identity map -> world TF
        self._static_tf_broadcaster = StaticTransformBroadcaster(self)
        st = TransformStamped()
        st.header.stamp = self.get_clock().now().to_msg()
        st.header.frame_id = self._map_frame
        st.child_frame_id = self._odom_frame
        st.transform.rotation.w = 1.0
        self._static_tf_broadcaster.sendTransform(st)

        tl_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._map_pub = self.create_publisher(OccupancyGrid, "/map", tl_qos)
        self._publish_map(force=True)
        self.get_logger().info(
            "[MAP RESET] Published an empty map for this run; saved maps are not loaded."
        )

        self.create_subscription(
            CameraInfo,
            camera_info_topic,
            self._on_camera_info,
            qos_profile_sensor_data,
            callback_group=self._depth_cb_group,
        )
        self.create_subscription(
            Image,
            depth_topic,
            self._on_depth,
            qos_profile_sensor_data,
            callback_group=self._depth_cb_group,
        )
        self.create_subscription(
            LaserScan,
            scan_topic,
            self._on_scan,
            qos_profile_sensor_data,
            callback_group=self._lidar_cb_group,
        )
        if support_scan_topic:
            self.create_subscription(
                LaserScan,
                support_scan_topic,
                lambda msg: self._on_scan(msg, base_frame="robot2/base"),
                qos_profile_sensor_data,
                callback_group=self._lidar_cb_group,
            )
        self.create_subscription(
            String,
            "/detected_people",
            self._on_detected_people,
            tl_qos,
            callback_group=self._pub_cb_group,
        )
        # Fixed-size /map published at 5 Hz (sim clock) in dedicated publish/autosave thread
        self._pub_timer = self.create_timer(0.20, self._publish_map, callback_group=self._pub_cb_group)

        self.get_logger().info(
            f"[FUSION-MAP] 360° LiDAR ({scan_topic}"
            f"{f' + {support_scan_topic}' if support_scan_topic else ''}) + 2.5D Depth ({depth_topic}) "
            f"-> fixed {self._w}x{self._h} /map "
            f"(no-return free-space <= {self._lidar_no_return_range:.1f}m, "
            f"obs_z=[{self._min_obs_z:.2f}, {self._max_obs_z:.2f}]m, "
            f"auto-save every {self._autosave_interval_s:.0f}s)"
        )

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _lookup_tf_at(self, target: str, source: str, stamp_msg):
        """Look up TF at exact message timestamp; gracefully fall back to latest TF if needed."""
        try:
            t_req = Time.from_msg(stamp_msg)
            if t_req.nanoseconds > 0:
                return self._tf_buffer.lookup_transform(target, source, t_req)
        except TransformException:
            pass
        try:
            return self._tf_buffer.lookup_transform(target, source, Time())
        except TransformException:
            return None

    def _on_detected_people(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            if isinstance(data, list):
                with self._lock:
                    self._detected_people = data
        except Exception:
            pass

    def _on_camera_info(self, msg: CameraInfo) -> None:
        fx, fy, cx, cy = float(msg.k[0]), float(msg.k[4]), float(msg.k[2]), float(msg.k[5])
        if fx > 1.0 and fy > 1.0:
            frame = msg.header.frame_id or "FrontCamera"
            self._cam_info = (fx, fy, cx, cy, frame)

    @staticmethod
    def _quat_to_rot(qx: float, qy: float, qz: float, qw: float) -> np.ndarray:
        return np.array(
            [
                [1.0 - 2.0 * (qy * qy + qz * qz), 2.0 * (qx * qy - qz * qw), 2.0 * (qx * qz + qy * qw)],
                [2.0 * (qx * qy + qz * qw), 1.0 - 2.0 * (qx * qx + qz * qz), 2.0 * (qy * qz - qx * qw)],
                [2.0 * (qx * qz - qy * qw), 2.0 * (qy * qz + qx * qw), 1.0 - 2.0 * (qx * qx + qy * qy)],
            ],
            dtype=np.float32,
        )

    def _mark_self_footprint_free(self, bx: float, by: float) -> None:
        bgx = int(math.floor((bx - self._x_min) * self._inv_res))
        bgy = int(math.floor((by - self._y_min) * self._inv_res))
        r_self = max(2, int(0.30 * self._inv_res))
        y0, y1 = max(0, bgy - r_self), min(self._h, bgy + r_self + 1)
        x0, x1 = max(0, bgx - r_self), min(self._w, bgx + r_self + 1)
        if x0 < x1 and y0 < y1:
            self._lidar_seen[y0:y1, x0:x1] = True
            self._wall_latch[y0:y1, x0:x1] = False
            self._lidar_lo[y0:y1, x0:x1] = np.clip(self._lidar_lo[y0:y1, x0:x1] - 0.8, -4.0, 5.0)
            self._depth_seen[y0:y1, x0:x1] = True
            self._depth_lo[y0:y1, x0:x1] = np.clip(self._depth_lo[y0:y1, x0:x1] - 0.8, -3.5, 4.5)
            self._depth_tall_lo[y0:y1, x0:x1] = np.clip(self._depth_tall_lo[y0:y1, x0:x1] - 0.8, -3.5, 4.5)

    def _on_scan(self, msg: LaserScan, base_frame: str | None = None) -> None:
        """Fuse 360° 2D LiDAR walls & free corridors into the 2D OccupancyGrid."""
        n = len(msg.ranges)
        if n < 10:
            return
        scan_frame = msg.header.frame_id or "Lidar360"
        tf_scan = self._lookup_tf_at(self._odom_frame, scan_frame, msg.header.stamp)
        tf_base = self._lookup_tf_at(
            self._odom_frame, base_frame or self._base_frame, msg.header.stamp
        )
        if tf_scan is None or tf_base is None:
            return

        # Skip scan if robot is heavily tilted (>25 deg) so angled LiDAR beams don't hit the floor
        qb = tf_base.transform.rotation
        up_z = 1.0 - 2.0 * (qb.x * qb.x + qb.y * qb.y)
        if up_z < 0.90:
            return

        ranges = np.asarray(msg.ranges, dtype=np.float32)
        angles = msg.angle_min + np.arange(n, dtype=np.float32) * msg.angle_increment

        r_min = max(0.32, float(msg.range_min))
        r_max = min(self._lidar_max_range, float(msg.range_max))

        # Keep measured hit ranges, but limit no-return clearing and ignore invalid NaN/Inf readings.
        valid_hit, free_ray_len = _classify_scan_rays(
            ranges, r_min, r_max, self._lidar_no_return_range
        )
        valid_ray = free_ray_len >= r_min

        ts = tf_scan.transform.translation
        qs = tf_scan.transform.rotation
        R = self._quat_to_rot(qs.x, qs.y, qs.z, qs.w)
        sx, sy = float(ts.x), float(ts.y)

        # Keep ~720 beams (0.5 deg angular resolution) for crisp wall outlines & hole-free free space
        step = max(1, n // 720)
        idx = np.arange(0, n, step)

        # 1) Mark hit walls/columns & 2) Dense 5cm-step 360° ray-clearing (NO dotted rings!)
        hit_gx = hit_gy = np.empty(0, dtype=np.int32)
        hit_idx = idx[valid_hit[idx]]
        if hit_idx.size > 0:
            hr = ranges[hit_idx]
            ha = angles[hit_idx]
            pts_l = np.vstack((hr * np.cos(ha), hr * np.sin(ha), np.zeros_like(hr)))
            pts_w = R @ pts_l + np.array([[sx], [sy], [float(ts.z)]], dtype=np.float32)
            ok_z = pts_w[2] >= 0.08
            gx = np.floor((pts_w[0, ok_z] - self._x_min) * self._inv_res).astype(np.int32)
            gy = np.floor((pts_w[1, ok_z] - self._y_min) * self._inv_res).astype(np.int32)
            in_b = (gx >= 0) & (gx < self._w) & (gy >= 0) & (gy < self._h)
            hit_gx, hit_gy = gx[in_b], gy[in_b]

        ray_gx = ray_gy = np.empty(0, dtype=np.int32)
        ray_idx = idx[valid_ray[idx]]
        if ray_idx.size > 0:
            rr = np.minimum(free_ray_len[ray_idx], 8.5)
            ra = angles[ray_idx]
            pts_l = np.vstack((rr * np.cos(ra), rr * np.sin(ra), np.zeros_like(rr)))
            pts_w = R @ pts_l + np.array([[sx], [sy], [float(ts.z)]], dtype=np.float32)
            ex = pts_w[0]
            ey = pts_w[1]
            # 160 dense samples along up to 8.5m (~5cm = 1 cell step!) -> solid, gap-free white corridors!
            t_steps = np.linspace(0.04, 0.94, 160, dtype=np.float32)[:, None]
            rx_s = sx + t_steps * (ex[None, :] - sx)
            ry_s = sy + t_steps * (ey[None, :] - sy)
            rgx = np.floor((rx_s - self._x_min) * self._inv_res).astype(np.int32).ravel()
            rgy = np.floor((ry_s - self._y_min) * self._inv_res).astype(np.int32).ravel()
            ok_r = (rgx >= 0) & (rgx < self._w) & (rgy >= 0) & (rgy < self._h)
            ray_gx, ray_gy = rgx[ok_r], rgy[ok_r]

        bx = float(tf_base.transform.translation.x)
        by = float(tf_base.transform.translation.y)
        with self._lock:
            # Update ONLY Layer 1 (_lidar_lo) — NEVER touches Layer 2 (_depth_lo)!
            if hit_gx.size > 0:
                self._lidar_seen[hit_gy, hit_gx] = True
                self._lidar_lo[hit_gy, hit_gx] = np.clip(self._lidar_lo[hit_gy, hit_gx] + 1.50, -4.0, 5.0)
                self._wall_latch[hit_gy, hit_gx] |= self._lidar_lo[hit_gy, hit_gx] >= 2.5
            if ray_gx.size > 0:
                clearable = ~self._wall_latch[ray_gy, ray_gx]
                rgx, rgy = ray_gx[clearable], ray_gy[clearable]
                self._lidar_seen[rgy, rgx] = True
                self._lidar_lo[rgy, rgx] = np.clip(self._lidar_lo[rgy, rgx] - 0.35, -4.0, 5.0)
            self._mark_self_footprint_free(bx, by)
            self._dirty = True
            self._scan_frames += 1

    def _on_depth(self, msg: Image) -> None:
        """Fuse front downward wide-angle Depth for 5cm+ low floor debris & local free floor."""
        if self._cam_info is None:
            return
        if msg.height < 10 or msg.width < 10 or msg.encoding != "32FC1":
            return

        fx, fy, cx, cy, cam_frame = self._cam_info
        tf_cam = self._lookup_tf_at(self._odom_frame, cam_frame, msg.header.stamp)
        tf_base = self._lookup_tf_at(self._odom_frame, self._base_frame, msg.header.stamp)
        if tf_cam is None or tf_base is None:
            return

        # Guard against smeared floor readings when body pitches sharply (>10 deg -> up_z < 0.985)
        qb = tf_base.transform.rotation
        up_z = 1.0 - 2.0 * (qb.x * qb.x + qb.y * qb.y)
        if up_z < 0.97:
            return

        dtype = np.dtype(">f4" if msg.is_bigendian else "<f4")
        row_elems = msg.step // 4
        buf = np.frombuffer(msg.data, dtype=dtype)
        if buf.size < msg.height * row_elems:
            return
        d = buf[: msg.height * row_elems].reshape(msg.height, row_elems)[:, : msg.width]
        h, w = d.shape

        vs, us = np.mgrid[0 : h : self._stride, 0 : w : self._stride]
        ds = d[vs, us]
        valid = np.isfinite(ds) & (ds >= 0.20) & (ds <= self._depth_max_range)
        if not np.any(valid):
            return

        Z = ds[valid]
        X = (us[valid] - cx) * Z / fx
        Y = (vs[valid] - cy) * Z / fy

        tc = tf_cam.transform.translation
        qc = tf_cam.transform.rotation
        R = self._quat_to_rot(qc.x, qc.y, qc.z, qc.w)
        pts_w = R @ np.vstack((X, Y, Z)) + np.array([[tc.x], [tc.y], [tc.z]], dtype=np.float32)
        wx = pts_w[0]
        wy = pts_w[1]
        wz = pts_w[2]

        bx = float(tf_base.transform.translation.x)
        by = float(tf_base.transform.translation.y)
        not_self = ((wx - bx) ** 2 + (wy - by) ** 2) > (0.30 * 0.30)

        gx = np.floor((wx - self._x_min) * self._inv_res).astype(np.int32)
        gy = np.floor((wy - self._y_min) * self._inv_res).astype(np.int32)
        in_bounds = not_self & (gx >= 0) & (gx < self._w) & (gy >= 0) & (gy < self._h)
        if not np.any(in_bounds):
            return

        gx = gx[in_bounds]
        gy = gy[in_bounds]
        wz = wz[in_bounds]
        flat_idx = gy * self._w + gx

        # Layer 2 (Depth Obstacle Layer):
        # - Low floor debris (0.12m <= wz < 0.24m) -> recorded as value 65 (avoidable/climbable)
        # - Tall obstacles   (0.24m <= wz <= 1.65m) -> recorded as value 100 (hard lethal)
        obs_mask = (wz >= self._min_obs_z) & (wz <= self._max_obs_z)
        tall_mask = (wz >= 0.24) & (wz <= self._max_obs_z)
        floor_mask = (wz >= -0.10) & (wz < min(0.07, self._min_obs_z))

        obs_flat = flat_idx[obs_mask]
        obs_cells = np.empty(0, dtype=np.int32)
        if obs_flat.size > 0:
            uniq_obs, counts_obs = np.unique(obs_flat, return_counts=True)
            obs_cells = uniq_obs[counts_obs >= 2]

        tall_flat = flat_idx[tall_mask]
        tall_cells = np.empty(0, dtype=np.int32)
        if tall_flat.size > 0:
            uniq_t, counts_t = np.unique(tall_flat, return_counts=True)
            tall_cells = uniq_t[counts_t >= 2]

        floor_flat = flat_idx[floor_mask]
        valid_fl = np.empty(0, dtype=np.int32)
        if floor_flat.size > 0:
            uniq_fl, counts_fl = np.unique(floor_flat, return_counts=True)
            valid_fl = uniq_fl[counts_fl >= 2]
            if obs_cells.size > 0 and valid_fl.size > 0:
                valid_fl = np.setdiff1d(valid_fl, obs_cells, assume_unique=True)

        with self._lock:
            self._mark_self_footprint_free(bx, by)
            if obs_cells.size > 0:
                oy = obs_cells // self._w
                ox = obs_cells % self._w
                self._depth_seen[oy, ox] = True
                self._depth_lo[oy, ox] = np.clip(self._depth_lo[oy, ox] + 1.35, -3.5, 4.5)
            if tall_cells.size > 0:
                ty = tall_cells // self._w
                tx = tall_cells % self._w
                self._depth_seen[ty, tx] = True
                self._depth_tall_lo[ty, tx] = np.clip(self._depth_tall_lo[ty, tx] + 1.35, -3.5, 4.5)
            if valid_fl.size > 0:
                fy_i = valid_fl // self._w
                fx_i = valid_fl % self._w
                self._depth_seen[fy_i, fx_i] = True
                self._depth_lo[fy_i, fx_i] = np.clip(self._depth_lo[fy_i, fx_i] - 0.50, -3.5, 4.5)
                self._depth_tall_lo[fy_i, fx_i] = np.clip(self._depth_tall_lo[fy_i, fx_i] - 0.50, -3.5, 4.5)
            self._dirty = True
            self._depth_frames += 1

    def _build_occupancy_array(self) -> tuple[np.ndarray, int, int]:
        """Fuse Layer 1 (LiDAR walls) + Layer 2 (Depth tall=100, low floor debris=65) into /map."""
        seen = self._lidar_seen | self._depth_seen
        lidar_occ = self._lidar_seen & ((self._lidar_lo >= 1.00) | self._wall_latch)
        depth_tall_occ = self._depth_seen & (self._depth_tall_lo >= 1.15)
        depth_low_occ = self._depth_seen & (self._depth_lo >= 1.15) & (~depth_tall_occ) & (~lidar_occ)

        hard_occ = lidar_occ | depth_tall_occ
        any_occ = hard_occ | depth_low_occ
        any_free = (
            (self._lidar_seen & (self._lidar_lo <= -0.25))
            | (self._depth_seen & (self._depth_lo <= -0.25))
        ) & (~any_occ)

        grid = np.full((self._h, self._w), -1, dtype=np.int8)
        grid[seen & any_free] = 0
        grid[depth_low_occ] = 65
        grid[hard_occ] = 100
        return grid, int(np.count_nonzero(lidar_occ)), int(np.count_nonzero(depth_tall_occ | depth_low_occ))

    def save_map_files(self, tag: str = "latest") -> Path | None:
        """Write cropped ROS-standard .pgm + .yaml map directly (fast, zero map_saver_cli hang)."""
        with self._lock:
            seen_any = self._lidar_seen | self._depth_seen
            if not np.any(seen_any):
                return None
            grid, _, _ = self._build_occupancy_array()
            seen_copy = seen_any.copy()
        ys, xs = np.nonzero(seen_copy)
        pad = int(0.8 * self._inv_res)
        x0 = max(0, int(xs.min()) - pad)
        x1 = min(self._w, int(xs.max()) + pad + 1)
        y0 = max(0, int(ys.min()) - pad)
        y1 = min(self._h, int(ys.max()) + pad + 1)

        sub = grid[y0:y1, x0:x1]
        h_s, w_s = sub.shape
        # ROS PGM convention: row 0 is TOP (flipud), free=254, unknown=205, occupied=0
        img = np.full((h_s, w_s), 205, dtype=np.uint8)
        img[sub == 0] = 254
        img[sub >= 50] = 0
        img_pgm = np.flipud(img)

        maps_dir = PROJECT_ROOT / "ares_maps"
        maps_dir.mkdir(parents=True, exist_ok=True)
        base_name = f"hospital_light_{tag}"
        pgm_path = maps_dir / f"{base_name}.pgm"
        yaml_path = maps_dir / f"{base_name}.yaml"

        ox = self._x_min + x0 * self._res
        oy = self._y_min + y0 * self._res
        with open(pgm_path, "wb") as f:
            f.write(f"P5\n{w_s} {h_s}\n255\n".encode("ascii"))
            f.write(img_pgm.tobytes())
        yaml_text = (
            f"image: {pgm_path.name}\n"
            f"mode: trinary\n"
            f"resolution: {self._res:.4f}\n"
            f"origin: [{ox:.4f}, {oy:.4f}, 0.0]\n"
            f"negate: 0\n"
            f"occupied_thresh: 0.65\n"
            f"free_thresh: 0.25\n"
        )
        yaml_path.write_text(yaml_text, encoding="utf-8")

        # Also save a color PNG overlay with detected survivor pins baked right onto the 2D map!
        with self._lock:
            people = list(self._detected_people)
        try:
            from PIL import Image as PilImage, ImageDraw

            rgb = np.stack((img_pgm, img_pgm, img_pgm), axis=-1)
            pil_img = PilImage.fromarray(rgb, mode="RGB")
            draw = ImageDraw.Draw(pil_img)
            for p in people:
                px = float(p.get("map_x", 0.0))
                py = float(p.get("map_y", 0.0))
                pid = p.get("id", "?")
                gx_p = int((px - ox) / self._res)
                gy_p = h_s - 1 - int((py - oy) / self._res)
                if 0 <= gx_p < w_s and 0 <= gy_p < h_s:
                    r_px = 6
                    draw.ellipse(
                        (gx_p - r_px, gy_p - r_px, gx_p + r_px, gy_p + r_px),
                        fill=(255, 35, 20),
                        outline=(255, 220, 0),
                        width=2,
                    )
                    draw.text(
                        (min(w_s - 60, gx_p + 8), max(2, gy_p - 8)),
                        f"P{pid}({px:.1f},{py:.1f})",
                        fill=(220, 0, 0),
                    )
            pil_img.save(maps_dir / f"{base_name}_with_people.png")
        except Exception:
            pass
        return pgm_path

    def _publish_map(self, force: bool = False) -> None:
        with self._lock:
            has_seen = np.any(self._lidar_seen | self._depth_seen)
            if not force and (not self._dirty or not has_seen):
                return
            grid, lidar_occ_n, depth_occ_n = self._build_occupancy_array()
            scan_f = self._scan_frames
            depth_f = self._depth_frames
            self._dirty = False

        msg = OccupancyGrid()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self._map_frame
        msg.info.resolution = self._res
        msg.info.width = self._w
        msg.info.height = self._h
        msg.info.origin.position.x = self._x_min
        msg.info.origin.position.y = self._y_min
        msg.info.origin.position.z = 0.0
        msg.info.origin.orientation.w = 1.0
        msg.data = grid.ravel().tolist()
        self._map_pub.publish(msg)

        now_sim = self._now_sec()
        if self._autosave_interval_s > 0.0 and (now_sim - self._last_save_sim >= self._autosave_interval_s):
            self._last_save_sim = now_sim
            saved = self.save_map_files("latest")
            if saved is not None:
                self.get_logger().info(f"[AUTO-SAVE] Updated {saved.name} (.pgm/.yaml)")

        if now_sim - self._last_log_sim >= 5.0:
            self._last_log_sim = now_sim
            free_n = int(np.count_nonzero(grid == 0))
            occ_n = int(np.count_nonzero(grid == 100))
            self.get_logger().info(
                f"[2-LAYER MAP] lidar={scan_f} depth={depth_f} free={free_n} "
                f"total_occ={occ_n} (lidar_walls={lidar_occ_n} | depth_obs={depth_occ_n})"
            )


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--depth-topic", default="/go2/camera/depth/image_raw")
    parser.add_argument("--camera-info-topic", default="/go2/camera/camera_info")
    parser.add_argument("--scan-topic", default="/scan")
    parser.add_argument("--support-scan-topic", default="")
    parser.add_argument("--odom-frame", default="world")
    parser.add_argument("--base-frame", default="base")
    parser.add_argument("--map-frame", default="map")
    parser.add_argument("--resolution", type=float, default=0.05)
    parser.add_argument("--min-obstacle-z", type=float, default=0.12)
    parser.add_argument("--max-obstacle-z", type=float, default=1.65)
    parser.add_argument("--depth-max-range", type=float, default=2.8)
    parser.add_argument("--lidar-max-range", type=float, default=12.0)
    parser.add_argument("--lidar-no-return-range", type=float, default=4.0)
    parser.add_argument("--stride", type=int, default=3)
    parser.add_argument("--autosave-interval", type=float, default=20.0)
    args, ros_args = parser.parse_known_args()

    rclpy.init(args=ros_args)
    node = LightweightFusion2DMapper(
        depth_topic=args.depth_topic,
        camera_info_topic=args.camera_info_topic,
        scan_topic=args.scan_topic,
        support_scan_topic=args.support_scan_topic or None,
        odom_frame=args.odom_frame,
        base_frame=args.base_frame,
        map_frame=args.map_frame,
        resolution=args.resolution,
        min_obstacle_z=args.min_obstacle_z,
        max_obstacle_z=args.max_obstacle_z,
        depth_max_range=args.depth_max_range,
        lidar_max_range=args.lidar_max_range,
        lidar_no_return_range=args.lidar_no_return_range,
        stride=args.stride,
        autosave_interval_s=args.autosave_interval,
    )
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # Always save final map on exit so work is never lost!
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        saved = node.save_map_files(stamp)
        node.save_map_files("latest")
        if saved is not None:
            print(f"[FUSION-MAP] Saved final 2D map to {saved}", flush=True)
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
