#!/usr/bin/env python3
"""Process 2 (Top-Priority 30 Hz Local Controller): MultiThreaded DWA + 3D Depth + 360° LiDAR Shield.

Fixes spinning-in-place completely:
- NO reactive 'if obstacle < 0.95m -> blind force-spin' rule that fights A*!
- Instead, evaluates 25 candidate headings across [-110 deg, +110 deg] in vectorized NumPy (<0.3ms)
  against live 360° LiDAR + 3D Depth (z >= 0.24m) obstacle points:
    * Picks the passable open heading closest to the A* path with smooth heading hysteresis.
    * Glides smoothly past obstacles without stopping or spinning!
    * Climbable low floor debris (0.08m <= z < 0.24m) is stepped right over by Go2's mixed_74k RL policy.
- Thread architecture:
    * MultiThreadedExecutor(num_threads=4) with 3 dedicated MutuallyExclusiveCallbackGroups:
      1) Control group (30 Hz /cmd_vel — highest priority, never blocked by sensor callbacks)
      2) Depth group (3D height-filtered Depth projection at exact TF timestamp)
      3) LiDAR/Path group (360° LaserScan + /explorer_path + /planner/state)
    * Thread-safe snapshot sharing via threading.Lock.
"""

import argparse
import json
import math
import os
import sys
import threading
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Point, PointStamped, Twist
from nav_msgs.msg import Path as NavPath
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from std_msgs.msg import Float32MultiArray, String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray


# 시험용 설정 (E36): 환경변수 ARES_DWA 에 JSON 으로 바꿀 값만 준다. 없으면 아래 기본값 = 원래 코드 값 그대로
DWA_DEFAULTS = dict(
    n_headings=25,        # 방향 후보 수 (-110 ~ +110 도)
    max_look=2.4,         # 후보 방향 띠를 내다보는 거리 [m]
    half_width=0.33,      # 띠 반폭 = 몸 반폭 0.19 + 여유 [m]
    w_goal=1.75,          # 경로 방향과 다르면 깎는 가중치
    w_free=0.70,          # 열린 거리 (장애물까지) 가중치
    w_prev=0.30,          # 이전 방향과 다르면 깎는 가중치
    wz_gain=1.25,         # 고른 방향 → 회전 속도 비례값
    wz_max=0.95,          # 최대 회전 [rad/s]
    depth_memory=0.0,     # 0 = 깊이 장애물은 그 순간 한 장만. >0 = 그 초 안에 본 깊이 장애물 칸 (5 cm) 도 채점에 넣는다
    depth_z_min=0.14,     # 깊이 장애물로 보는 가장 낮은 높이 [m]
    step_cells=False,     # True = 매퍼의 딛을 수 없는 칸 (E39 안 B, /robot1/step_cells) 도 장애물 점으로 채점 (run.py --step-dwa)
)
DWA = {**DWA_DEFAULTS, **json.loads(os.environ.get("ARES_DWA") or "{}")}
if os.environ.get("INT4_STEP_DWA", "") not in ("", "0"):
    DWA["step_cells"] = True
unknown = set(DWA) - set(DWA_DEFAULTS)
if unknown:
    raise SystemExit(f"ARES_DWA: 모르는 이름 {sorted(unknown)} (쓸 수 있는 것: {sorted(DWA_DEFAULTS)})")


class Go2LocalController(Node):
    def __init__(
        self,
        base_frame: str = "base",
        depth_topic: str = "/go2/camera/depth/image_raw",
        camera_info_topic: str = "/go2/camera/camera_info",
        scan_topic: str = "/scan",
        max_vx: float = 1.50,
        wall_side: str = "left",
    ) -> None:
        super().__init__("go2_local_controller")
        self._base_frame = base_frame
        self._max_vx = float(max_vx)
        self._wall_side = "right" if wall_side == "right" else "left"
        self._wall_sign = 1.0 if self._wall_side == "left" else -1.0

        # Thread synchronization lock for shared state across CallbackGroups
        self._lock = threading.Lock()

        self._cam_info: tuple[float, float, float, float, str] | None = None
        self._path_world: list[tuple[float, float]] = []
        self._retreat_point: tuple[float, float] | None = None
        self._planner_state: str = "SCAN"

        # Live robot-frame obstacle points (N, 2) = [rel_x, rel_y] for vectorized DWA corridor scoring
        self._lidar_obs_xy: np.ndarray = np.empty((0, 2), dtype=np.float32)
        self._depth_obs_xy: np.ndarray = np.empty((0, 2), dtype=np.float32)
        self._lidar_clr: tuple[float, float, float, float] = (5.0, 5.0, 5.0, 5.0)
        self._rough_ahead: bool = False
        self._has_sensor: bool = False

        # Short-term local 3D obstacle memory (for instant path-blocked check & RViz visualization)
        self._obs_res: float = 0.05
        self._local_obs_cells: dict[tuple[int, int], float] = {}  # (ix, iy) -> expire_sim

        # Precomputed 25 candidate headings [-110 deg .. +110 deg] for ultra-fast DWA evaluation
        self._cand_angles = np.deg2rad(np.linspace(-110.0, 110.0, int(DWA["n_headings"]))).astype(np.float32)
        self._cand_cos = np.cos(self._cand_angles).astype(np.float32)
        self._cand_sin = np.sin(self._cand_angles).astype(np.float32)
        self._prev_best_theta: float = 0.0

        self._smooth_vx: float = 0.0
        self._smooth_vy: float = 0.0
        self._smooth_wz: float = 0.0
        self._last_replan_req_sim: float = 0.0
        self._last_marker_sim: float = 0.0
        self._last_robot_marker_sim: float = 0.0
        self._last_log_sim: float = 0.0

        # Sim-time stuck detection & back-out recovery
        self._progress_anchor: tuple[float, float] | None = None
        self._progress_anchor_sim: float = 0.0
        self._recover_until_sim: float = 0.0
        self._recover_dir: float = 1.0

        self._tf_buffer = Buffer(cache_time=Duration(seconds=30.0))
        self._tf_listener = TransformListener(self._tf_buffer, self)

        # Dedicated CallbackGroups for MultiThreadedExecutor
        self._ctrl_cb_group = MutuallyExclusiveCallbackGroup()
        self._depth_cb_group = MutuallyExclusiveCallbackGroup()
        self._lidar_cb_group = MutuallyExclusiveCallbackGroup()

        tl_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            NavPath, "/explorer_path", self._on_path, tl_qos, callback_group=self._lidar_cb_group
        )
        self.create_subscription(
            String, "/planner/state", self._on_planner_state, tl_qos, callback_group=self._lidar_cb_group
        )
        self.create_subscription(
            PointStamped, "/planner/retreat_point", self._on_retreat_point, tl_qos, callback_group=self._lidar_cb_group
        )
        self.create_subscription(
            LaserScan, scan_topic, self._on_scan, qos_profile_sensor_data, callback_group=self._lidar_cb_group
        )
        self.create_subscription(
            CameraInfo,
            camera_info_topic,
            self._on_camera_info,
            qos_profile_sensor_data,
            callback_group=self._depth_cb_group,
        )
        self.create_subscription(
            Image, depth_topic, self._on_depth, qos_profile_sensor_data, callback_group=self._depth_cb_group
        )
        self._step_xy = np.zeros((0, 2), np.float32)            # 매퍼의 딛을 수 없는 칸 중심 (map, x · y)
        self._step_t = -1e9
        if DWA["step_cells"]:
            self.create_subscription(Float32MultiArray, "/robot1/step_cells", self._on_step_cells, 1, callback_group=self._lidar_cb_group)

        self._cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self._replan_pub = self.create_publisher(String, "/planner/replan_request", 10)
        self._marker_pub = self.create_publisher(MarkerArray, "/frontier_markers", 10)
        self._robot_pose_marker_pub = self.create_publisher(MarkerArray, "/robot_pose_marker", 10)

        # Dedicated 30 Hz real-time control loop in its own thread group (sim clock)
        # 계산 시간 기록 (INT4_OUT 이 있으면 dwa_ticks.csv: 1 초 묶음의 평균 · 최대 ms)
        self._tick_ms: list[float] = []
        out = os.environ.get("INT4_OUT")
        self._tick_log = None
        if out:
            os.makedirs(out, exist_ok=True)
            self._tick_log = open(os.path.join(out, "dwa_ticks.csv"), "a")
            self._tick_log.write("t,mean_ms,max_ms,n\n")
        if os.environ.get("ARES_DWA"):
            self.get_logger().info(f"[LOCAL-CTRL] ARES_DWA {json.dumps(DWA)}")
        self._timer = self.create_timer(1.0 / 30.0, self._control_tick, callback_group=self._ctrl_cb_group)
        self.get_logger().info(
            f"[LOCAL-CTRL] MultiThreaded (4 threads, 3 CallbackGroups) DWA 30 Hz controller ready! "
            f"max_vx={self._max_vx:.2f}m/s (3D Depth >=0.24m + 360° LiDAR, no spin override)"
        )

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _lookup_tf_at(self, target: str, source: str, stamp_msg):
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

    def _on_path(self, msg: NavPath) -> None:
        pts = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        with self._lock:
            self._path_world = pts

    def _on_planner_state(self, msg: String) -> None:
        st = msg.data.strip().upper()
        with self._lock:
            self._planner_state = st

    def _on_retreat_point(self, msg: PointStamped) -> None:
        pt = (float(msg.point.x), float(msg.point.y))
        with self._lock:
            self._retreat_point = pt

    def _on_camera_info(self, msg: CameraInfo) -> None:
        fx, fy, cx, cy = float(msg.k[0]), float(msg.k[4]), float(msg.k[2]), float(msg.k[5])
        if fx > 1.0 and fy > 1.0:
            frame = msg.header.frame_id or "FrontCamera"
            with self._lock:
                self._cam_info = (fx, fy, cx, cy, frame)

    def _on_scan(self, msg: LaserScan) -> None:
        """Parse 360° LiDAR into robot-frame obstacle points (for DWA) & sector clearances."""
        n = len(msg.ranges)
        if n < 10:
            return
        ranges = np.asarray(msg.ranges, dtype=np.float32)
        angles = msg.angle_min + np.arange(n, dtype=np.float32) * msg.angle_increment
        angles = np.arctan2(np.sin(angles), np.cos(angles))

        valid = np.isfinite(ranges) & (ranges >= max(0.32, float(msg.range_min))) & (ranges <= 4.5)
        if not np.any(valid):
            with self._lock:
                self._lidar_obs_xy = np.empty((0, 2), dtype=np.float32)
                self._lidar_clr = (5.0, 5.0, 5.0, 5.0)
                self._has_sensor = True
            return

        r_v = ranges[valid]
        a_v = angles[valid]

        # Subsample to <= 180 points for <0.1ms DWA corridor projection
        step = max(1, r_v.size // 180)
        rs = r_v[::step]
        ang_s = a_v[::step]
        obs_xy = np.column_stack((rs * np.cos(ang_s), rs * np.sin(ang_s))).astype(np.float32)

        def sector_p10(mask: np.ndarray) -> float:
            vals = r_v[mask]
            if vals.size < 2:
                return 5.0
            return float(np.percentile(vals, 10))

        front = sector_p10(np.abs(a_v) <= 0.45)
        left = sector_p10((a_v > 0.45) & (a_v <= 2.25))
        right = sector_p10((a_v < -0.45) & (a_v >= -2.25))
        rear = sector_p10(np.abs(a_v) > 2.25)

        with self._lock:
            self._lidar_obs_xy = obs_xy
            self._lidar_clr = (front, left, right, rear)
            self._has_sensor = True

    def _on_step_cells(self, msg: Float32MultiArray) -> None:
        self._step_xy = np.asarray(msg.data, dtype=np.float32).reshape(-1, 2)
        self._step_t = self._now_sec()

    def _on_depth(self, msg: Image) -> None:
        """3D height-filtered Depth obstacles (z >= 0.24m) + climbable rough-floor detector."""
        with self._lock:
            cam_info = self._cam_info
        if cam_info is None:
            return
        if msg.height < 10 or msg.width < 10 or msg.encoding != "32FC1":
            return

        fx, fy, cx, cy, cam_frame = cam_info
        tf_cam = self._lookup_tf_at("map", cam_frame, msg.header.stamp)
        tf_base = self._lookup_tf_at("map", self._base_frame, msg.header.stamp)
        if tf_cam is None or tf_base is None:
            return

        # Skip Depth obstacle update during sharp body pitch (>10 deg) to avoid floor false positives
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

        stride = 4
        vs, us = np.mgrid[0:h:stride, 0:w:stride]
        ds = d[vs, us]
        valid = np.isfinite(ds) & (ds >= 0.22) & (ds <= 2.8)
        if not np.any(valid):
            with self._lock:
                self._depth_obs_xy = np.empty((0, 2), dtype=np.float32)
                self._rough_ahead = False
                self._has_sensor = True
            return

        Z = ds[valid]
        X = (us[valid] - cx) * Z / fx
        Y = (vs[valid] - cy) * Z / fy

        tc = tf_cam.transform.translation
        qc = tf_cam.transform.rotation
        qx, qy, qz, qw = qc.x, qc.y, qc.z, qc.w
        R = np.array(
            [
                [1.0 - 2.0 * (qy * qy + qz * qz), 2.0 * (qx * qy - qz * qw), 2.0 * (qx * qz + qy * qw)],
                [2.0 * (qx * qy + qz * qw), 1.0 - 2.0 * (qx * qx + qz * qz), 2.0 * (qy * qz - qx * qw)],
                [2.0 * (qx * qz - qy * qw), 2.0 * (qy * qz + qx * qw), 1.0 - 2.0 * (qx * qx + qy * qy)],
            ],
            dtype=np.float32,
        )
        pts_map = R @ np.vstack((X, Y, Z)) + np.array([[tc.x], [tc.y], [tc.z]], dtype=np.float32)
        wx, wy, wz = pts_map[0], pts_map[1], pts_map[2]

        tb = tf_base.transform.translation
        qb = tf_base.transform.rotation
        yaw = math.atan2(2.0 * (qb.w * qb.z + qb.x * qb.y), 1.0 - 2.0 * (qb.y * qb.y + qb.z * qb.z))
        dx = wx - float(tb.x)
        dy = wy - float(tb.y)
        c_y, s_y = math.cos(yaw), math.sin(yaw)
        rel_x = c_y * dx + s_y * dy
        rel_y = -s_y * dx + c_y * dy

        not_self = (rel_x > 0.28) | (np.abs(rel_y) > 0.28)
        # Real obstacles (z >= 0.14m within 2.6m) -> DWA smoothly skirts around them without spinning!
        obs_mask = not_self & (wz >= float(DWA["depth_z_min"])) & (wz <= 1.50) & (rel_x > 0.22) & (rel_x < 2.6)
        # Low climbable bumps (0.07m <= z < 0.14m): mixed_74k RL steps right over them!
        rough_mask = not_self & (wz >= 0.07) & (wz < float(DWA["depth_z_min"])) & (rel_x > 0.25) & (rel_x < 1.35) & (np.abs(rel_y) <= 0.32)
        rough_ahead = int(np.count_nonzero(rough_mask)) >= 8

        depth_xy = np.empty((0, 2), dtype=np.float32)
        new_cells: list[tuple[int, int]] = []
        now_sim = self._now_sec()
        if np.any(obs_mask):
            ox_r = rel_x[obs_mask]
            oy_r = rel_y[obs_mask]
            step = max(1, ox_r.size // 160)
            depth_xy = np.column_stack((ox_r[::step], oy_r[::step])).astype(np.float32)

            inv_res = 1.0 / self._obs_res
            ixs = np.floor(wx[obs_mask] * inv_res).astype(np.int32)
            iys = np.floor(wy[obs_mask] * inv_res).astype(np.int32)
            uniq, counts = np.unique(np.column_stack((ixs, iys)), axis=0, return_counts=True)
            for (ux, uy), cnt in zip(uniq.tolist(), counts.tolist()):
                if cnt >= 2:
                    new_cells.append((ux, uy))

        with self._lock:
            self._depth_obs_xy = depth_xy
            self._rough_ahead = rough_ahead
            self._has_sensor = True
            expire = now_sim + 8.0
            for cell in new_cells:
                self._local_obs_cells[cell] = expire
            if len(self._local_obs_cells) > 1200:
                self._local_obs_cells = {k: v for k, v in self._local_obs_cells.items() if v > now_sim}

    def _evaluate_dwa_headings(
        self, obs_xy: np.ndarray, desired_yaw_err: float
    ) -> tuple[float, float, float]:
        """Vectorized DWA corridor scoring across 25 headings [-110..+110 deg].

        Returns:
            (best_theta, best_free_dist, desired_dir_free_dist)
        """
        max_look = float(DWA["max_look"])
        half_width = float(DWA["half_width"])  # Go2 body half-width (~0.19m) + safety margin

        # Include exact desired_yaw_err (clamped to [-110, 110] deg) as an extra candidate!
        clamped_des = float(np.clip(desired_yaw_err, -1.92, 1.92))
        angles = np.append(self._cand_angles, np.float32(clamped_des))
        cos_a = np.append(self._cand_cos, np.float32(math.cos(clamped_des)))
        sin_a = np.append(self._cand_sin, np.float32(math.sin(clamped_des)))

        free_dists = np.full(angles.shape, max_look, dtype=np.float32)

        if obs_xy.shape[0] > 0:
            # Broadcast: (K, N) projection of every obstacle point onto each candidate corridor
            ox = obs_xy[:, 0][None, :]
            oy = obs_xy[:, 1][None, :]
            along = cos_a[:, None] * ox + sin_a[:, None] * oy
            perp = -sin_a[:, None] * ox + cos_a[:, None] * oy
            in_corridor = (along > 0.15) & (along < max_look) & (np.abs(perp) < half_width)
            masked_along = np.where(in_corridor, along, max_look)
            free_dists = masked_along.min(axis=1)

        desired_free = float(free_dists[-1])

        # Score every candidate heading:
        #   + strong alignment with A* lookahead (follows A* faithfully!)
        #   + bonus for open corridor depth (smoothly skirts obstacle edges)
        #   + hysteresis bonus for previous heading (eliminates left-right oscillation/spinning!)
        ang_diff_goal = np.abs(np.arctan2(np.sin(angles - desired_yaw_err), np.cos(angles - desired_yaw_err)))
        ang_diff_prev = np.abs(np.arctan2(np.sin(angles - self._prev_best_theta), np.cos(angles - self._prev_best_theta)))

        scores = (
            -float(DWA["w_goal"]) * ang_diff_goal
            + float(DWA["w_free"]) * np.minimum(free_dists, 2.0)
            - float(DWA["w_prev"]) * ang_diff_prev
        )
        # Penalize blocked corridors (< 0.55m) heavily so Go2 only picks genuinely passable gaps
        scores = np.where(free_dists < 0.55, scores - 10.0, scores)

        best_i = int(np.argmax(scores))
        return float(angles[best_i]), float(free_dists[best_i]), desired_free

    def _is_path_blocked(
        self, path_world: list[tuple[float, float]], obs_cells: dict[tuple[int, int], float], rx: float, ry: float, now_sim: float
    ) -> bool:
        if not path_world or not obs_cells:
            return False
        closest_i = min(
            range(len(path_world)),
            key=lambda i: (path_world[i][0] - rx) ** 2 + (path_world[i][1] - ry) ** 2,
        )
        inv_res = 1.0 / self._obs_res
        check_r = max(2, int(0.24 * inv_res))
        dist_acc = 0.0
        prev_x, prev_y = path_world[closest_i]
        for px, py in path_world[closest_i + 1 :]:
            dist_acc += math.hypot(px - prev_x, py - prev_y)
            prev_x, prev_y = px, py
            if dist_acc > 1.8:
                break
            cx, cy = int(math.floor(px * inv_res)), int(math.floor(py * inv_res))
            for dx in range(-check_r, check_r + 1, 2):
                for dy in range(-check_r, check_r + 1, 2):
                    exp = obs_cells.get((cx + dx, cy + dy))
                    if exp is not None and exp > now_sim:
                        return True
        return False

    @staticmethod
    def _get_lookahead_point(
        path_world: list[tuple[float, float]], rx: float, ry: float, lookahead_m: float
    ) -> tuple[float, float]:
        if not path_world:
            return rx, ry
        closest_i = min(
            range(len(path_world)),
            key=lambda i: (path_world[i][0] - rx) ** 2 + (path_world[i][1] - ry) ** 2,
        )
        for i in range(closest_i, len(path_world)):
            px, py = path_world[i]
            if math.hypot(px - rx, py - ry) >= lookahead_m:
                return px, py
        return path_world[-1]

    def _request_replan(self, kind: str, now_sim: float) -> None:
        if now_sim - self._last_replan_req_sim < 0.8:
            return
        self._last_replan_req_sim = now_sim
        msg = String()
        msg.data = kind
        self._replan_pub.publish(msg)

    def _publish_cmd(self, vx: float, wz: float, vy: float = 0.0) -> None:
        msg = Twist()
        msg.linear.x = float(vx)
        msg.linear.y = float(vy)
        msg.angular.z = float(wz)
        self._cmd_pub.publish(msg)

    def _publish_local_obs_markers(self, now_sim: float, cells_snapshot: list[tuple[int, int]]) -> None:
        if now_sim - self._last_marker_sim < 0.40:
            return
        self._last_marker_sim = now_sim
        arr = MarkerArray()
        obs_m = Marker()
        obs_m.header.frame_id = "map"
        obs_m.header.stamp = self.get_clock().now().to_msg()
        obs_m.ns = "depth_obstacles"
        obs_m.id = 3
        obs_m.type = Marker.CUBE_LIST
        obs_m.action = Marker.ADD
        obs_m.scale.x = self._obs_res
        obs_m.scale.y = self._obs_res
        obs_m.scale.z = 0.08
        obs_m.color.r = 1.0
        obs_m.color.g = 0.15
        obs_m.color.b = 0.15
        obs_m.color.a = 0.85
        for ix, iy in cells_snapshot[:800]:
            obs_m.points.append(Point(x=(ix + 0.5) * self._obs_res, y=(iy + 0.5) * self._obs_res, z=0.05))
        arr.markers.append(obs_m)
        self._marker_pub.publish(arr)

    def _publish_robot_pose_marker(self, rx: float, ry: float, yaw: float, now_sim: float) -> None:
        if now_sim - self._last_robot_marker_sim < 0.20:
            return
        self._last_robot_marker_sim = now_sim

        stamp = self.get_clock().now().to_msg()
        arr = MarkerArray()
        fov = Marker()
        fov.header.frame_id = "map"
        fov.header.stamp = stamp
        fov.ns = "go2_camera_fov"
        fov.id = 0
        fov.type = Marker.TRIANGLE_LIST
        fov.action = Marker.ADD
        fov.pose.orientation.w = 1.0
        fov.scale.x = 1.0
        fov.scale.y = 1.0
        fov.scale.z = 1.0
        fov.color.r = 0.10
        fov.color.g = 0.75
        fov.color.b = 1.0
        fov.color.a = 0.22
        fov.lifetime.sec = 1

        camera_x = rx + 0.32 * math.cos(yaw)
        camera_y = ry + 0.32 * math.sin(yaw)
        half_fov = math.radians(87.0 / 2.0)
        range_m = 3.5
        segments = 20
        for index in range(segments):
            angle0 = yaw - half_fov + 2.0 * half_fov * index / segments
            angle1 = yaw - half_fov + 2.0 * half_fov * (index + 1) / segments
            fov.points.extend(
                (
                    Point(x=camera_x, y=camera_y, z=0.03),
                    Point(
                        x=camera_x + range_m * math.cos(angle0),
                        y=camera_y + range_m * math.sin(angle0),
                        z=0.03,
                    ),
                    Point(
                        x=camera_x + range_m * math.cos(angle1),
                        y=camera_y + range_m * math.sin(angle1),
                        z=0.03,
                    ),
                )
            )
        arr.markers.append(fov)

        robot = Marker()
        robot.header.frame_id = "map"
        robot.header.stamp = stamp
        robot.ns = "go2_pose"
        robot.id = 1
        robot.type = Marker.SPHERE
        robot.action = Marker.ADD
        robot.pose.position.x = rx
        robot.pose.position.y = ry
        robot.pose.position.z = 0.12
        robot.pose.orientation.w = 1.0
        robot.scale.x = 0.28
        robot.scale.y = 0.28
        robot.scale.z = 0.20
        robot.color.r = 1.0
        robot.color.g = 0.42
        robot.color.b = 0.04
        robot.color.a = 1.0
        robot.lifetime.sec = 1
        arr.markers.append(robot)
        self._robot_pose_marker_pub.publish(arr)

    def _control_tick(self) -> None:
        t0 = time.perf_counter()
        try:
            self._control_tick_body()
        finally:
            if self._tick_log is not None:
                self._tick_ms.append((time.perf_counter() - t0) * 1e3)
                if len(self._tick_ms) >= 30:
                    a = np.asarray(self._tick_ms)
                    self._tick_log.write(f"{self._now_sec():.2f},{a.mean():.3f},{a.max():.3f},{len(a)}\n")
                    self._tick_log.flush()
                    self._tick_ms = []

    def _control_tick_body(self) -> None:
        now_sim = self._now_sec()
        if now_sim <= 0.0:
            return

        # Lock-protected fast snapshot of sensor & path state
        with self._lock:
            if not self._has_sensor:
                return
            path_world = list(self._path_world)
            retreat_pt = self._retreat_point
            planner_state = self._planner_state
            lidar_xy = self._lidar_obs_xy
            depth_xy = self._depth_obs_xy
            l_front, l_left, l_right, l_rear = self._lidar_clr
            rough_ahead = self._rough_ahead
            obs_cells = dict(self._local_obs_cells)

        pose = self._get_robot_pose()
        if pose is None:
            return
        rx, ry, yaw = pose
        self._publish_robot_pose_marker(rx, ry, yaw, now_sim)
        self._publish_local_obs_markers(now_sim, list(obs_cells.keys()))

        if planner_state == "DONE":
            self._publish_cmd(0.0, 0.0, 0.0)
            return

        if planner_state in ("DEAD_END_LEFT", "DEAD_END_RIGHT", "LOOK_AROUND"):
            # Crisp camera verification sweep (Left then Right) at genuine dead-ends only!
            self._progress_anchor = None
            wz_sweep = -0.95 if planner_state == "DEAD_END_RIGHT" else 0.95
            self._smooth_vx = 0.0
            self._smooth_vy = 0.0
            self._smooth_wz = wz_sweep
            self._publish_cmd(0.0, wz_sweep, 0.0)
            return

        if planner_state == "SCAN" or not path_world:
            self._progress_anchor = None
            self._smooth_vx = 0.0
            self._smooth_vy = 0.0
            self._smooth_wz = 0.55
            self._publish_cmd(0.0, 0.55, 0.0)
            return

        # Sim-time stuck detection (4.5s) -> Breadcrumb Back-Out Retreat toward proven entry doorway!
        if self._progress_anchor is None:
            self._progress_anchor = (rx, ry)
            self._progress_anchor_sim = now_sim
        elif math.hypot(rx - self._progress_anchor[0], ry - self._progress_anchor[1]) >= 0.35:
            self._progress_anchor = (rx, ry)
            self._progress_anchor_sim = now_sim
        elif now_sim - self._progress_anchor_sim >= 4.5:
            self._progress_anchor = (rx, ry)
            self._progress_anchor_sim = now_sim
            self._recover_dir = 1.0 if l_left >= l_right else -1.0
            self._recover_until_sim = now_sim + 1.8
            self._request_replan("blacklist", now_sim)
            self.get_logger().warning(
                f"[BREADCRUMB-RETREAT] Stuck 4.5s sim -> retreating along entry trail toward {retreat_pt}"
            )

        if now_sim < self._recover_until_sim:
            # Retreat directly toward safe entry Breadcrumb using 4-legged holonomic vx/vy + 360° LiDAR guard!
            if retreat_pt is not None:
                dx_r = retreat_pt[0] - rx
                dy_r = retreat_pt[1] - ry
                rel_rx = math.cos(yaw) * dx_r + math.sin(yaw) * dy_r
                rel_ry = -math.sin(yaw) * dx_r + math.cos(yaw) * dy_r
                norm = max(0.2, math.hypot(rel_rx, rel_ry))
                ret_vx = float(np.clip(0.45 * (rel_rx / norm), -0.40, 0.35))
                ret_vy = float(np.clip(0.40 * (rel_ry / norm), -0.35, 0.35))
                if ret_vx < 0.0 and l_rear < 0.50:
                    ret_vx = 0.0
                if ret_vx > 0.0 and l_front < 0.50:
                    ret_vx = 0.0
                if ret_vy > 0.0 and l_left < 0.45:
                    ret_vy = 0.0
                if ret_vy < 0.0 and l_right < 0.45:
                    ret_vy = 0.0
                ret_ang = math.atan2(rel_ry, rel_rx)
                ret_wz = float(np.clip(0.85 * ret_ang, -0.80, 0.80))
                self._publish_cmd(ret_vx, ret_wz, ret_vy)
            else:
                back_vx = -0.35 if l_rear > 0.55 else 0.0
                side_vy = 0.30 * self._recover_dir if (l_left if self._recover_dir > 0 else l_right) > 0.50 else 0.0
                self._publish_cmd(back_vx, 0.70 * self._recover_dir, side_vy)
            return

        # Notify background planner if newly seen obstacles intersect upcoming A* path
        if self._is_path_blocked(path_world, obs_cells, rx, ry, now_sim):
            self._request_replan("replan", now_sim)

        gx, gy = path_world[-1]
        goal_dist = math.hypot(gx - rx, gy - ry)

        # Pure Pursuit lookahead on A* path
        lookahead = float(np.clip(0.55 + 0.25 * abs(self._smooth_vx), 0.55, 0.90))
        lx, ly = self._get_lookahead_point(path_world, rx, ry, lookahead)
        desired_yaw = math.atan2(ly - ry, lx - rx)
        yaw_err = math.atan2(math.sin(desired_yaw - yaw), math.cos(desired_yaw - yaw))

        # Fuse 360° LiDAR + 3D Depth obstacle points for vectorized DWA heading selection
        if lidar_xy.shape[0] > 0 and depth_xy.shape[0] > 0:
            obs_xy = np.vstack((lidar_xy, depth_xy))
        elif lidar_xy.shape[0] > 0:
            obs_xy = lidar_xy
        else:
            obs_xy = depth_xy
        if DWA["depth_memory"] > 0 and obs_cells:
            # 최근 depth_memory 초 안에 본 깊이 장애물 칸 (칸의 만료 = 본 시각 + 8 초) 을 몸 기준으로 바꿔 함께 채점
            keep = [c for c, exp in obs_cells.items() if now_sim - (exp - 8.0) <= DWA["depth_memory"]]
            if keep:
                cw = (np.asarray(keep, dtype=np.float32) + 0.5) * self._obs_res
                dx, dy = cw[:, 0] - rx, cw[:, 1] - ry
                mx = math.cos(yaw) * dx + math.sin(yaw) * dy
                my = -math.sin(yaw) * dx + math.cos(yaw) * dy
                near = (np.hypot(mx, my) < 2.6)
                if np.any(near):
                    obs_xy = np.vstack((obs_xy.reshape(-1, 2), np.column_stack((mx[near], my[near])).astype(np.float32)))

        step_xy = self._step_xy          # 한 번만 읽는다: 받는 쪽 (다른 스레드) 이 중간에 바꾸면 x, y 길이가 달라져 죽는다 (12/16 V0_C4_2)
        if DWA["step_cells"] and step_xy.shape[0] and now_sim - self._step_t < 2.0:
            # 매퍼가 5 Hz 로 주는 로봇 둘레 3 m 의 딛을 수 없는 칸 (E39 안 B). 부풀리기 없이 점으로 넣고 몸 폭 띠 검사에 맡긴다
            dx, dy = step_xy[:, 0] - rx, step_xy[:, 1] - ry
            mx = math.cos(yaw) * dx + math.sin(yaw) * dy
            my = -math.sin(yaw) * dx + math.cos(yaw) * dy
            near = np.hypot(mx, my) < 2.6
            if np.any(near):
                obs_xy = np.vstack((obs_xy.reshape(-1, 2), np.column_stack((mx[near], my[near])).astype(np.float32)))

        best_theta, best_free, _ = self._evaluate_dwa_headings(obs_xy, yaw_err)
        self._prev_best_theta = best_theta

        speed_cap = 0.90 if rough_ahead else self._max_vx

        if best_free < 0.50:
            # Genuine dead-end pocket across all [-110..+110 deg] -> back up & turn toward open side
            turn_dir = 1.0 if l_left >= l_right else -1.0
            target_vx = -0.30 if l_rear > 0.50 else 0.0
            target_vy = 0.25 * turn_dir if (l_left if turn_dir > 0 else l_right) > 0.50 else 0.0
            target_wz = 0.85 * turn_dir
            self._request_replan("replan", now_sim)
        else:
            # Smooth DWA motion along the chosen OPEN corridor (NO blind spin override!)
            # Scale forward speed gracefully by corridor depth & heading alignment
            corridor_speed = min(speed_cap, max(0.35, 0.72 * best_free))
            goal_speed = max(0.45, goal_dist * 0.95)
            align_scale = max(0.28, math.cos(best_theta))
            target_vx = min(corridor_speed, goal_speed) * align_scale

            # Holonomic lateral nudge: combine DWA edge glide + gentle wall-distance keeping (0.65~1.0m)
            l_wall = l_left if self._wall_side == "left" else l_right
            wall_nudge = 0.0
            if 0.38 < l_wall < 1.35:
                # Gently maintain ~0.78m comfort gap from the followed wall without scraping
                wall_err = l_wall - 0.78
                wall_nudge = float(np.clip(0.22 * wall_err * self._wall_sign, -0.14, 0.14))
            target_vy = float(np.clip(0.45 * math.sin(best_theta) + wall_nudge, -0.32, 0.32))
            if l_left < 0.48 and target_vy > 0.0:
                target_vy = 0.0
            elif l_right < 0.48 and target_vy < 0.0:
                target_vy = 0.0

            # Proportional smooth turning toward the open DWA heading (no jerky bang-bang spins!)
            target_wz = float(np.clip(float(DWA["wz_gain"]) * best_theta, -float(DWA["wz_max"]), float(DWA["wz_max"])))

        alpha = 0.38
        self._smooth_vx = (1.0 - alpha) * self._smooth_vx + alpha * target_vx
        self._smooth_vy = (1.0 - alpha) * self._smooth_vy + alpha * target_vy
        self._smooth_wz = (1.0 - alpha) * self._smooth_wz + alpha * target_wz
        self._publish_cmd(self._smooth_vx, self._smooth_wz, self._smooth_vy)

        if now_sim - self._last_log_sim >= 3.0:
            self._last_log_sim = now_sim
            self.get_logger().info(
                f"[DWA-30Hz] pos=({rx:.2f},{ry:.2f}) dist={goal_dist:.2f}m "
                f"yaw_err={math.degrees(yaw_err):+.0f}deg -> dwa_theta={math.degrees(best_theta):+.0f}deg "
                f"(free={best_free:.2f}m) lidar(F/L/R/B)=({l_front:.1f}/{l_left:.1f}/{l_right:.1f}/{l_rear:.1f}) "
                f"cmd=({self._smooth_vx:.2f},{self._smooth_vy:.2f},{self._smooth_wz:.2f})"
            )


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--base-frame", default="base")
    parser.add_argument("--depth-topic", default="/go2/camera/depth/image_raw")
    parser.add_argument("--camera-info-topic", default="/go2/camera/camera_info")
    parser.add_argument("--scan-topic", default="/scan")
    parser.add_argument("--max-vx", type=float, default=1.50)
    parser.add_argument("--wall-side", choices=("left", "right"), default="left")
    args, ros_args = parser.parse_known_args()

    rclpy.init(args=ros_args)
    node = Go2LocalController(
        base_frame=args.base_frame,
        depth_topic=args.depth_topic,
        camera_info_topic=args.camera_info_topic,
        scan_topic=args.scan_topic,
        max_vx=args.max_vx,
        wall_side=args.wall_side,
    )
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            try:
                node._publish_cmd(0.0, 0.0, 0.0)
            except Exception:
                pass
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
