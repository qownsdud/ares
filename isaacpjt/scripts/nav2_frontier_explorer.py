#!/usr/bin/env python3
"""Conservative frontier-based autonomous SLAM exploration using Nav2 + Depth Camera Costmap.

Continuously inspects the live SLAM /map and /global_costmap/costmap:
1. Finds free cells bordering unknown space (frontiers) with conservative obstacle clearance.
2. Clusters frontiers and selects the closest safe frontier from the robot's current pose.
3. Sends the frontier goal to Nav2 /navigate_to_pose and visualizes it in RViz (/frontier_markers).
4. Re-plans dynamically once the current frontier is mapped, and saves the map when exploration finishes.
"""

import argparse
import math
import subprocess
import sys
import time
from collections import deque
from datetime import datetime
from pathlib import Path

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Point, PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

SCRIPT_DIR = Path(__file__).resolve().parent
PROJECT_ROOT = SCRIPT_DIR.parent.parent


class ConservativeFrontierExplorer(Node):
    def __init__(
        self,
        min_cluster_cells: int = 8,
        min_goal_dist: float = 0.8,
        max_goal_dist: float = 8.0,
        max_cost: int = 20,
        goal_timeout: float = 45.0,
        save_map: bool = True,
    ) -> None:
        super().__init__("nav2_frontier_explorer")
        self._min_cluster_cells = min_cluster_cells
        self._min_goal_dist = min_goal_dist
        self._max_goal_dist = max_goal_dist
        self._max_cost = max_cost
        self._goal_timeout = goal_timeout
        self._save_map = save_map

        self._slam_map: OccupancyGrid | None = None
        self._costmap: OccupancyGrid | None = None
        self._blacklist: list[tuple[float, float]] = []

        self._tf_buffer = Buffer(cache_time=Duration(seconds=30.0))
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._nav_client = ActionClient(self, NavigateToPose, "navigate_to_pose")

        tl_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(OccupancyGrid, "/map", self._on_map, tl_qos)
        self.create_subscription(OccupancyGrid, "/global_costmap/costmap", self._on_costmap, tl_qos)
        self._marker_pub = self.create_publisher(MarkerArray, "/frontier_markers", 10)

    def _on_map(self, msg: OccupancyGrid) -> None:
        if msg.info.width > 0 and msg.info.height > 0:
            self._slam_map = msg

    def _on_costmap(self, msg: OccupancyGrid) -> None:
        if msg.info.width > 0 and msg.info.height > 0:
            self._costmap = msg

    def _spin_until(self, predicate, timeout_sec: float, label: str) -> bool:
        deadline = time.monotonic() + timeout_sec
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.2)
            if predicate():
                return True
        self.get_logger().error(f"Timed out waiting for {label}")
        return False

    def _get_robot_xy(self) -> tuple[float, float] | None:
        try:
            tf = self._tf_buffer.lookup_transform("map", "chassis_link", Time())
            return (
                float(tf.transform.translation.x),
                float(tf.transform.translation.y),
            )
        except TransformException:
            return None

    def _is_blacklisted(self, x: float, y: float, radius: float = 1.0) -> bool:
        return any(math.hypot(x - bx, y - by) < radius for bx, by in self._blacklist)

    def _cost_at_world(self, x: float, y: float) -> int:
        cm = self._costmap
        if cm is None:
            return 0
        gx = int((x - cm.info.origin.position.x) / cm.info.resolution)
        gy = int((y - cm.info.origin.position.y) / cm.info.resolution)
        if gx < 0 or gy < 0 or gx >= cm.info.width or gy >= cm.info.height:
            return 100
        val = int(cm.data[gy * cm.info.width + gx])
        return val if val >= 0 else 50

    def _find_frontiers(self, robot_xy: tuple[float, float]) -> list[tuple[float, float, int]]:
        """Return list of (x, y, cluster_size) for safe frontier clusters."""
        m = self._slam_map
        if m is None:
            return []

        w, h = m.info.width, m.info.height
        res = m.info.resolution
        ox = m.info.origin.position.x
        oy = m.info.origin.position.y
        grid = np.asarray(m.data, dtype=np.int8).reshape((h, w))

        free = grid == 0
        unknown = grid == -1

        # 4-connected unknown adjacency check
        adj_unknown = np.zeros_like(free)
        adj_unknown[1:, :] |= unknown[:-1, :]
        adj_unknown[:-1, :] |= unknown[1:, :]
        adj_unknown[:, 1:] |= unknown[:, :-1]
        adj_unknown[:, :-1] |= unknown[:, 1:]

        frontier_mask = free & adj_unknown
        fy, fx = np.nonzero(frontier_mask)
        if len(fx) == 0:
            return []

        # Cluster frontier cells via 8-connected BFS
        visited = np.zeros((h, w), dtype=bool)
        clusters: list[tuple[float, float, int]] = []
        rx, ry = robot_xy

        for start_y, start_x in zip(fy.tolist(), fx.tolist()):
            if visited[start_y, start_x]:
                continue
            q = deque([(start_y, start_x)])
            visited[start_y, start_x] = True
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

            mean_x = ox + (sum(c[1] for c in cells) / len(cells) + 0.5) * res
            mean_y = oy + (sum(c[0] for c in cells) / len(cells) + 0.5) * res

            # Pull goal slightly back toward robot into known safe free space (conservative)
            dist = math.hypot(mean_x - rx, mean_y - ry)
            if dist < self._min_goal_dist:
                continue

            backoff = min(0.45, max(0.0, dist - 0.5))
            gx = mean_x - (mean_x - rx) / dist * backoff
            gy = mean_y - (mean_y - ry) / dist * backoff

            if self._is_blacklisted(gx, gy):
                continue
            if self._cost_at_world(gx, gy) > self._max_cost:
                # Fallback: try pulling back a bit more into free space
                gx2 = mean_x - (mean_x - rx) / dist * min(0.85, max(0.0, dist - 0.5))
                gy2 = mean_y - (mean_y - ry) / dist * min(0.85, max(0.0, dist - 0.5))
                if self._cost_at_world(gx2, gy2) > self._max_cost or self._is_blacklisted(gx2, gy2):
                    continue
                gx, gy = gx2, gy2

            clusters.append((gx, gy, len(cells)))

        # Sort conservatively: prefer closest frontier within max_goal_dist first
        clusters.sort(key=lambda c: math.hypot(c[0] - rx, c[1] - ry))
        return clusters

    def _has_unknown_nearby(self, x: float, y: float, radius: float = 0.7) -> bool:
        m = self._slam_map
        if m is None:
            return True
        w, h = m.info.width, m.info.height
        res = m.info.resolution
        cx = int((x - m.info.origin.position.x) / res)
        cy = int((y - m.info.origin.position.y) / res)
        r_cells = max(1, int(radius / res))
        x0, x1 = max(0, cx - r_cells), min(w, cx + r_cells + 1)
        y0, y1 = max(0, cy - r_cells), min(h, cy + r_cells + 1)
        if x0 >= x1 or y0 >= y1:
            return False
        grid = np.asarray(m.data, dtype=np.int8).reshape((h, w))
        return bool(np.any(grid[y0:y1, x0:x1] == -1))

    def _publish_markers(
        self,
        candidates: list[tuple[float, float, int]],
        selected: tuple[float, float] | None,
    ) -> None:
        arr = MarkerArray()
        stamp = self.get_clock().now().to_msg()

        # Candidate frontier dots (yellow)
        cand = Marker()
        cand.header.frame_id = "map"
        cand.header.stamp = stamp
        cand.ns = "frontier_candidates"
        cand.id = 0
        cand.type = Marker.SPHERE_LIST
        cand.action = Marker.ADD
        cand.scale.x = 0.25
        cand.scale.y = 0.25
        cand.scale.z = 0.25
        cand.color.r = 1.0
        cand.color.g = 0.85
        cand.color.b = 0.1
        cand.color.a = 0.85
        for fx, fy, _ in candidates[:30]:
            p = Point(x=fx, y=fy, z=0.15)
            cand.points.append(p)
        arr.markers.append(cand)

        # Active selected target (bright cyan pillar)
        sel = Marker()
        sel.header.frame_id = "map"
        sel.header.stamp = stamp
        sel.ns = "frontier_target"
        sel.id = 1
        sel.type = Marker.CYLINDER
        if selected is not None:
            sel.action = Marker.ADD
            sel.pose.position.x = selected[0]
            sel.pose.position.y = selected[1]
            sel.pose.position.z = 0.35
            sel.pose.orientation.w = 1.0
            sel.scale.x = 0.40
            sel.scale.y = 0.40
            sel.scale.z = 0.70
            sel.color.r = 0.0
            sel.color.g = 0.9
            sel.color.b = 1.0
            sel.color.a = 0.9
        else:
            sel.action = Marker.DELETE
        arr.markers.append(sel)
        self._marker_pub.publish(arr)

    def _navigate_to_frontier(self, gx: float, gy: float, rx: float, ry: float) -> str:
        yaw = math.atan2(gy - ry, gx - rx)
        goal = NavigateToPose.Goal()
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = gx
        pose.pose.position.y = gy
        pose.pose.orientation.z = math.sin(yaw * 0.5)
        pose.pose.orientation.w = math.cos(yaw * 0.5)
        goal.pose = pose

        send_future = self._nav_client.send_goal_async(goal)
        if not self._spin_until(send_future.done, 10.0, "frontier goal acceptance"):
            return "SEND_TIMEOUT"

        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            return "REJECTED"

        result_future = goal_handle.get_result_async()
        deadline = time.monotonic() + self._goal_timeout
        last_check = time.monotonic()

        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.2)
            if result_future.done():
                status = result_future.result().status
                if status == GoalStatus.STATUS_SUCCEEDED:
                    return "SUCCEEDED"
                if status == GoalStatus.STATUS_CANCELED:
                    return "CANCELED"
                return f"ABORTED({status})"

            # If this frontier has already been mapped as we approached, switch to next frontier early!
            if time.monotonic() - last_check >= 2.0:
                last_check = time.monotonic()
                if not self._has_unknown_nearby(gx, gy, radius=0.65):
                    cancel_future = goal_handle.cancel_goal_async()
                    self._spin_until(cancel_future.done, 3.0, "early frontier preempt")
                    return "MAPPED_EARLY"

        cancel_future = goal_handle.cancel_goal_async()
        self._spin_until(cancel_future.done, 5.0, "frontier goal timeout cancel")
        return "TIMEOUT"

    def _save_slam_map(self) -> None:
        maps_dir = PROJECT_ROOT / "ares_maps"
        maps_dir.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        output_prefix = maps_dir / f"hospital_frontier_map_{stamp}"
        self.get_logger().info(f"[MAP SAVE] Saving SLAM map to {output_prefix}.{{pgm,yaml}}")
        result = subprocess.run(
            [
                "ros2",
                "run",
                "nav2_map_server",
                "map_saver_cli",
                "-f",
                str(output_prefix),
                "--ros-args",
                "-p",
                "use_sim_time:=true",
            ],
            check=False,
        )
        if result.returncode == 0:
            self.get_logger().info(f"[MAP SAVE] Saved successfully: {output_prefix}.yaml")
        else:
            self.get_logger().warning(f"[MAP SAVE] map_saver_cli exited with code {result.returncode}")

    def run_exploration(self) -> int:
        self.get_logger().info("[EXPLORE] Waiting for /map, /global_costmap/costmap, TF, and Nav2...")
        if not self._spin_until(
            lambda: self._slam_map is not None
            and self._costmap is not None
            and self._get_robot_xy() is not None,
            180.0,
            "SLAM map, costmap, and TF",
        ):
            return 1

        if not self._spin_until(
            lambda: self._nav_client.wait_for_server(timeout_sec=0.2),
            120.0,
            "Nav2 /navigate_to_pose action server",
        ):
            return 1

        self.get_logger().info(
            "[EXPLORE] Starting conservative map-driven Frontier Exploration "
            "(SLAM + Depth Camera Costmap)."
        )

        step = 0
        no_frontier_streak = 0

        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.2)
            robot_xy = self._get_robot_xy()
            if robot_xy is None:
                continue

            frontiers = self._find_frontiers(robot_xy)
            if not frontiers:
                no_frontier_streak += 1
                self._publish_markers([], None)
                if no_frontier_streak >= 5:
                    self.get_logger().info("[EXPLORE DONE] No reachable unmapped frontiers remain!")
                    break
                time.sleep(1.0)
                continue

            no_frontier_streak = 0
            # Pick closest frontier (prefer within conservative local horizon first)
            near = [f for f in frontiers if math.hypot(f[0] - robot_xy[0], f[1] - robot_xy[1]) <= self._max_goal_dist]
            chosen = near[0] if near else frontiers[0]
            gx, gy, size = chosen
            dist = math.hypot(gx - robot_xy[0], gy - robot_xy[1])
            step += 1

            self._publish_markers(frontiers, (gx, gy))
            self.get_logger().info(
                f"[EXPLORE #{step:03d}] Target frontier=({gx:.2f}, {gy:.2f}) "
                f"dist={dist:.2f}m cells={size} (candidates={len(frontiers)})"
            )

            outcome = self._navigate_to_frontier(gx, gy, robot_xy[0], robot_xy[1])
            if outcome in ("SUCCEEDED", "MAPPED_EARLY"):
                self.get_logger().info(f"[EXPLORE #{step:03d}] {outcome} -> selecting next frontier")
            else:
                self.get_logger().warning(
                    f"[EXPLORE #{step:03d}] {outcome} at ({gx:.2f}, {gy:.2f}) -> blacklisting and trying next"
                )
                self._blacklist.append((gx, gy))

        if self._save_map and rclpy.ok():
            self._save_slam_map()
        return 0


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--goal-timeout", type=float, default=45.0)
    parser.add_argument("--no-save-map", action="store_true")
    args, ros_args = parser.parse_known_args()

    rclpy.init(args=ros_args)
    node = ConservativeFrontierExplorer(
        goal_timeout=args.goal_timeout,
        save_map=not args.no_save_map,
    )
    try:
        return node.run_exploration()
    except (KeyboardInterrupt, ExternalShutdownException):
        return 0
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
