#!/usr/bin/env python3
"""Stage 2 Reconnaissance Navigator: High-Speed A* Patrol & Goal Navigation on a Saved 2D Map.

Zero live SLAM/mapping overhead!
1. Loads a saved ROS 2 .yaml/.pgm map (e.g., ares_maps/hospital_light_latest.yaml).
2. Publishes static TF (map -> world) and /map (TRANSIENT_LOCAL) for RViz.
3. Precomputes inflated A* costmap ONCE at startup.
4. Supports BOTH:
   - Auto-Patrol mode (default): automatically selects spread-out safe patrol waypoints across
     the entire mapped hospital and continuously patrols at high speed via go2_local_controller.py.
   - Interactive RViz '2D Goal Pose' (/goal_pose): clicking any point on the saved map immediately
     dispatches Go2 straight to that coordinate via A*!
"""

import argparse
import math
import sys
from pathlib import Path

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import Point, PoseStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid, Path as NavPath
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from go2_global_planner import astar_2d, dilate_mask, smooth_path

SCRIPT_DIR = Path(__file__).resolve().parent
PROJECT_ROOT = SCRIPT_DIR.parent.parent


def load_ros_pgm_map(yaml_path: Path) -> tuple[np.ndarray, float, float, float]:
    """Load standard ROS 2 map (.yaml + P5/P2 .pgm) -> (grid[H,W] int8, res, origin_x, origin_y)."""
    meta = yaml.safe_load(yaml_path.read_text(encoding="utf-8"))
    img_rel = Path(meta["image"])
    pgm_path = img_rel if img_rel.is_absolute() else (yaml_path.parent / img_rel)
    if not pgm_path.is_file():
        raise FileNotFoundError(f"Map PGM image not found: {pgm_path}")

    res = float(meta["resolution"])
    origin = meta["origin"]
    ox, oy = float(origin[0]), float(origin[1])
    negate = int(meta.get("negate", 0))
    occ_th = float(meta.get("occupied_thresh", 0.65))
    free_th = float(meta.get("free_thresh", 0.25))

    raw = pgm_path.read_bytes()
    pos = 0

    def next_token() -> bytes:
        nonlocal pos
        n = len(raw)
        while pos < n:
            if raw[pos : pos + 1] == b"#":
                nl = raw.find(b"\n", pos)
                pos = n if nl < 0 else nl + 1
            elif raw[pos : pos + 1] in b" \t\r\n":
                pos += 1
            else:
                break
        start = pos
        while pos < n and raw[pos : pos + 1] not in b" \t\r\n#":
            pos += 1
        return raw[start:pos]

    magic = next_token()
    w = int(next_token())
    h = int(next_token())
    maxval = int(next_token())
    if magic == b"P5":
        # Skip single whitespace byte after maxval
        pos += 1
        img = np.frombuffer(raw[pos : pos + w * h], dtype=np.uint8).reshape((h, w))
    elif magic == b"P2":
        vals = [int(next_token()) for _ in range(w * h)]
        img = np.asarray(vals, dtype=np.uint8).reshape((h, w))
    else:
        raise ValueError(f"Unsupported PGM format: {magic!r}")

    # Flip vertically from image coords (top-down) to ROS map coords (bottom-up)
    img_ros = np.flipud(img).astype(np.float32) / max(float(maxval), 1.0)
    occ_prob = img_ros if negate else (1.0 - img_ros)

    grid = np.full((h, w), -1, dtype=np.int8)
    grid[occ_prob >= occ_th] = 100
    grid[occ_prob <= free_th] = 0
    return grid, res, ox, oy


class Go2SavedMapNavigator(Node):
    def __init__(
        self,
        map_yaml: Path,
        base_frame: str = "base",
        odom_frame: str = "world",
        map_frame: str = "map",
        lethal_clearance_m: float = 0.36,
        soft_clearance_m: float = 0.68,
        auto_patrol: bool = True,
        patrol_spacing_m: float = 3.2,
    ) -> None:
        super().__init__("go2_saved_map_navigator")
        self._base_frame = base_frame
        self._odom_frame = odom_frame
        self._map_frame = map_frame
        self._auto_patrol = auto_patrol

        self._grid, self._res, self._ox, self._oy = load_ros_pgm_map(map_yaml)
        self._h, self._w = self._grid.shape

        occupied = self._grid >= 50
        lethal_r = max(1, int(lethal_clearance_m / self._res))
        soft_r = max(lethal_r + 1, int(soft_clearance_m / self._res))
        self._blocked = dilate_mask(occupied, lethal_r)
        soft_mask = dilate_mask(occupied, soft_r)
        self._soft_cost = np.zeros((self._h, self._w), dtype=np.float32)
        self._soft_cost[soft_mask] += 3.5
        self._soft_cost[self._grid == -1] += 8.0

        # Extract spread-out safe patrol waypoints across the entire saved free space
        self._patrol_points: list[tuple[float, float]] = self._extract_patrol_waypoints(patrol_spacing_m)
        self._patrol_idx: int = 0
        self._manual_goal: tuple[float, float] | None = None
        self._current_goal: tuple[float, float] | None = None
        self._path_world: list[tuple[float, float]] = []
        self._pending_req: str | None = None
        self._last_replan_sim: float = 0.0
        self._goal_assigned_sim: float = 0.0

        self._tf_buffer = Buffer(cache_time=Duration(seconds=30.0))
        self._tf_listener = TransformListener(self._tf_buffer, self)

        # Static identity map -> world TF
        self._static_tf = StaticTransformBroadcaster(self)
        st = TransformStamped()
        st.header.stamp = self.get_clock().now().to_msg()
        st.header.frame_id = self._map_frame
        st.child_frame_id = self._odom_frame
        st.transform.rotation.w = 1.0
        self._static_tf.sendTransform(st)

        tl_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._map_pub = self.create_publisher(OccupancyGrid, "/map", tl_qos)
        self._path_pub = self.create_publisher(NavPath, "/explorer_path", tl_qos)
        self._state_pub = self.create_publisher(String, "/planner/state", tl_qos)
        self._marker_pub = self.create_publisher(MarkerArray, "/frontier_markers", 10)

        self.create_subscription(PoseStamped, "/goal_pose", self._on_goal_pose, 10)
        self.create_subscription(String, "/planner/replan_request", self._on_replan_req, 10)

        self._publish_static_map()
        self._timer = self.create_timer(0.40, self._nav_tick)

        self.get_logger().info(
            f"[SAVED-MAP-NAV] Loaded {map_yaml.name} ({self._w}x{self._h}, res={self._res:.2f}m) | "
            f"auto_patrol={self._auto_patrol} ({len(self._patrol_points)} waypoints) | "
            f"RViz '2D Goal Pose' (/goal_pose) active!"
        )

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _extract_patrol_waypoints(self, spacing_m: float) -> list[tuple[float, float]]:
        safe = (self._grid == 0) & (~self._blocked)
        ys, xs = np.nonzero(safe)
        if xs.size == 0:
            return []
        # Subsample candidate free cells and greedily pick well-spaced patrol points
        step = max(1, int(0.4 / self._res))
        cands = []
        for gy, gx in zip(ys[::step].tolist(), xs[::step].tolist()):
            wx = self._ox + (gx + 0.5) * self._res
            wy = self._oy + (gy + 0.5) * self._res
            cands.append((wx, wy))
        chosen: list[tuple[float, float]] = []
        for wx, wy in cands:
            if all(math.hypot(wx - px, wy - py) >= spacing_m for px, py in chosen):
                chosen.append((wx, wy))
                if len(chosen) >= 16:
                    break
        return chosen

    def _publish_static_map(self) -> None:
        msg = OccupancyGrid()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self._map_frame
        msg.info.resolution = self._res
        msg.info.width = self._w
        msg.info.height = self._h
        msg.info.origin.position.x = self._ox
        msg.info.origin.position.y = self._oy
        msg.info.origin.position.z = 0.0
        msg.info.origin.orientation.w = 1.0
        msg.data = self._grid.ravel().tolist()
        self._map_pub.publish(msg)

    def _on_goal_pose(self, msg: PoseStamped) -> None:
        gx = float(msg.pose.position.x)
        gy = float(msg.pose.position.y)
        self._manual_goal = (gx, gy)
        self._current_goal = None
        self.get_logger().info(f"[RVIZ GOAL] Received 2D Goal Pose -> ({gx:.2f}, {gy:.2f})")

    def _on_replan_req(self, msg: String) -> None:
        req = msg.data.strip().lower()
        if req == "blacklist":
            self._pending_req = "blacklist"
        elif self._pending_req != "blacklist":
            self._pending_req = "replan"

    def _get_robot_xy(self) -> tuple[float, float] | None:
        try:
            tf = self._tf_buffer.lookup_transform(self._map_frame, self._base_frame, Time())
        except TransformException:
            return None
        return float(tf.transform.translation.x), float(tf.transform.translation.y)

    def _plan(self, rx: float, ry: float, tx: float, ty: float) -> list[tuple[float, float]] | None:
        sx, sy = int((rx - self._ox) / self._res), int((ry - self._oy) / self._res)
        gx, gy = int((tx - self._ox) / self._res), int((ty - self._oy) / self._res)
        # If goal cell sits slightly inside wall inflation, snap to nearest safe cell within 0.6m
        if 0 <= gx < self._w and 0 <= gy < self._h and self._blocked[gy, gx]:
            r = max(2, int(0.6 / self._res))
            best = None
            best_d2 = 1e9
            for ny in range(max(0, gy - r), min(self._h, gy + r + 1)):
                for nx in range(max(0, gx - r), min(self._w, gx + r + 1)):
                    if not self._blocked[ny, nx] and self._grid[ny, nx] == 0:
                        d2 = (nx - gx) ** 2 + (ny - gy) ** 2
                        if d2 < best_d2:
                            best_d2 = d2
                            best = (nx, ny)
            if best is None:
                return None
            gx, gy = best

        gpath = astar_2d(self._blocked, self._soft_cost, (sx, sy), (gx, gy), max_expansions=60000)
        if gpath is None or len(gpath) < 2:
            return None
        sampled = gpath[::2]
        if sampled[-1] != gpath[-1]:
            sampled.append(gpath[-1])
        pts = [(self._ox + (px + 0.5) * self._res, self._oy + (py + 0.5) * self._res) for px, py in sampled]
        return smooth_path(pts, iterations=3)

    def _publish_state(self, state: str) -> None:
        m = String()
        m.data = state
        self._state_pub.publish(m)

    def _publish_path(self) -> None:
        msg = NavPath()
        msg.header.frame_id = self._map_frame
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

    def _publish_markers(self, rx: float, ry: float, label: str) -> None:
        arr = MarkerArray()
        stamp = self.get_clock().now().to_msg()

        pts = Marker()
        pts.header.frame_id = self._map_frame
        pts.header.stamp = stamp
        pts.ns = "frontier_candidates"
        pts.id = 0
        pts.type = Marker.SPHERE_LIST
        pts.action = Marker.ADD
        pts.scale.x = 0.25
        pts.scale.y = 0.25
        pts.scale.z = 0.25
        pts.color.r = 0.2
        pts.color.g = 0.85
        pts.color.b = 1.0
        pts.color.a = 0.75
        for px, py in self._patrol_points:
            pts.points.append(Point(x=px, y=py, z=0.14))
        arr.markers.append(pts)

        sel = Marker()
        sel.header.frame_id = self._map_frame
        sel.header.stamp = stamp
        sel.ns = "frontier_target"
        sel.id = 1
        sel.type = Marker.CYLINDER
        if self._current_goal is not None:
            sel.action = Marker.ADD
            sel.pose.position.x = self._current_goal[0]
            sel.pose.position.y = self._current_goal[1]
            sel.pose.position.z = 0.32
            sel.pose.orientation.w = 1.0
            sel.scale.x = 0.36
            sel.scale.y = 0.36
            sel.scale.z = 0.64
            sel.color.r = 0.0
            sel.color.g = 1.0
            sel.color.b = 0.5
            sel.color.a = 0.9
        else:
            sel.action = Marker.DELETE
        arr.markers.append(sel)

        txt = Marker()
        txt.header.frame_id = self._map_frame
        txt.header.stamp = stamp
        txt.ns = "planner_status"
        txt.id = 2
        txt.type = Marker.TEXT_VIEW_FACING
        txt.action = Marker.ADD
        txt.pose.position.x = rx
        txt.pose.position.y = ry
        txt.pose.position.z = 1.15
        txt.pose.orientation.w = 1.0
        txt.scale.z = 0.30
        txt.text = label
        txt.color.r = 0.1
        txt.color.g = 1.0
        txt.color.b = 0.6
        txt.color.a = 0.95
        arr.markers.append(txt)
        self._marker_pub.publish(arr)

    def _nav_tick(self) -> None:
        xy = self._get_robot_xy()
        now_sim = self._now_sec()
        if xy is None or now_sim <= 0.0:
            return
        rx, ry = xy

        req = self._pending_req
        self._pending_req = None

        if req == "blacklist" and self._current_goal is not None:
            if self._manual_goal is not None:
                self.get_logger().warning("[RVIZ GOAL] Unreachable/stuck -> clearing manual goal")
                self._manual_goal = None
            elif self._patrol_points:
                self._patrol_idx = (self._patrol_idx + 1) % len(self._patrol_points)
            self._current_goal = None

        # Check arrival on current goal
        if self._current_goal is not None:
            gx, gy = self._current_goal
            dist = math.hypot(gx - rx, gy - ry)
            if dist < 0.75:
                self.get_logger().info(f"[ARRIVED] ({gx:.2f}, {gy:.2f})!")
                if self._manual_goal is not None:
                    self._manual_goal = None
                    self._current_goal = None
                else:
                    self._patrol_idx = (self._patrol_idx + 1) % max(1, len(self._patrol_points))
                    self._current_goal = None
            elif now_sim - self._goal_assigned_sim > 40.0:
                self.get_logger().warning(f"[TIMEOUT] ({gx:.2f}, {gy:.2f}) -> advancing patrol waypoint")
                self._manual_goal = None
                self._patrol_idx = (self._patrol_idx + 1) % max(1, len(self._patrol_points))
                self._current_goal = None
            elif req == "replan" or (now_sim - self._last_replan_sim >= 2.0):
                p = self._plan(rx, ry, gx, gy)
                self._last_replan_sim = now_sim
                if p is not None:
                    self._path_world = p
                    self._publish_path()
                self._publish_state("ACTIVE")
                tag = "RVIZ GOAL" if self._manual_goal is not None else f"PATROL WP#{self._patrol_idx + 1}"
                self._publish_markers(rx, ry, f"{tag} ({dist:.1f}m)")
                return

        # Select next goal (Manual RViz Goal has priority over Auto-Patrol)
        if self._current_goal is None:
            if self._manual_goal is not None:
                gx, gy = self._manual_goal
                p = self._plan(rx, ry, gx, gy)
                if p is not None:
                    self._current_goal = (gx, gy)
                    self._path_world = p
                    self._goal_assigned_sim = now_sim
                    self._last_replan_sim = now_sim
                    self._publish_path()
                    self._publish_state("ACTIVE")
                    self._publish_markers(rx, ry, f"RVIZ GOAL ({math.hypot(gx - rx, gy - ry):.1f}m)")
                    self.get_logger().info(f"[PATH READY] RViz goal ({gx:.2f}, {gy:.2f}), pts={len(p)}")
                    return
                else:
                    self.get_logger().warning(f"[NO PATH] RViz goal ({gx:.2f}, {gy:.2f}) unreachable")
                    self._manual_goal = None

            if self._auto_patrol and self._patrol_points:
                for _ in range(len(self._patrol_points)):
                    gx, gy = self._patrol_points[self._patrol_idx]
                    if math.hypot(gx - rx, gy - ry) < 1.2:
                        self._patrol_idx = (self._patrol_idx + 1) % len(self._patrol_points)
                        continue
                    p = self._plan(rx, ry, gx, gy)
                    if p is not None:
                        self._current_goal = (gx, gy)
                        self._path_world = p
                        self._goal_assigned_sim = now_sim
                        self._last_replan_sim = now_sim
                        self._publish_path()
                        self._publish_state("ACTIVE")
                        dist = math.hypot(gx - rx, gy - ry)
                        self._publish_markers(rx, ry, f"PATROL WP#{self._patrol_idx + 1} ({dist:.1f}m)")
                        self.get_logger().info(
                            f"[PATROL WP#{self._patrol_idx + 1}/{len(self._patrol_points)}] "
                            f"({gx:.2f}, {gy:.2f}) dist={dist:.2f}m pts={len(p)}"
                        )
                        return
                    self._patrol_idx = (self._patrol_idx + 1) % len(self._patrol_points)

            # Idle waiting for RViz 2D Goal Pose
            self._path_world = []
            self._publish_path()
            self._publish_state("DONE")
            self._publish_markers(rx, ry, "READY (Click 2D Goal Pose)")


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--map",
        default=str(PROJECT_ROOT / "ares_maps" / "hospital_light_latest.yaml"),
        help="Path to saved ROS 2 map .yaml file",
    )
    parser.add_argument("--base-frame", default="base")
    parser.add_argument("--no-auto-patrol", action="store_true", help="Wait for RViz 2D Goal Pose clicks only")
    parser.add_argument("--patrol-spacing", type=float, default=3.2)
    args, ros_args = parser.parse_known_args()

    map_yaml = Path(args.map)
    if not map_yaml.is_file():
        print(f"[ERROR] Saved map YAML not found: {map_yaml}", file=sys.stderr)
        return 1

    rclpy.init(args=ros_args)
    node = Go2SavedMapNavigator(
        map_yaml=map_yaml,
        base_frame=args.base_frame,
        auto_patrol=not args.no_auto_patrol,
        patrol_spacing_m=args.patrol_spacing,
    )
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
