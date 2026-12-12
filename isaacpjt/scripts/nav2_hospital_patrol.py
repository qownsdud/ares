#!/usr/bin/env python3
"""Autonomously patrol the hospital zones via Nav2 NavigateToPose and save the SLAM map."""

import argparse
import math
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

SCRIPT_DIR = Path(__file__).resolve().parent
PROJECT_ROOT = SCRIPT_DIR.parent.parent
sys.path.insert(0, str(SCRIPT_DIR))
from hospital_zone_data import build_hospital_patrol_route


def transform_xy(tf_msg, x: float, y: float) -> tuple[float, float]:
    """Transform a 2D point using a TransformStamped (map <- world)."""
    t = tf_msg.transform.translation
    q = tf_msg.transform.rotation
    yaw = math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )
    cos_y = math.cos(yaw)
    sin_y = math.sin(yaw)
    mx = cos_y * x - sin_y * y + t.x
    my = sin_y * x + cos_y * y + t.y
    return mx, my


class Nav2HospitalPatrol(Node):
    def __init__(self, goal_timeout: float, max_waypoints: int, save_map: bool) -> None:
        super().__init__("nav2_hospital_patrol")
        self._goal_timeout = goal_timeout
        self._max_waypoints = max_waypoints
        self._save_map = save_map

        self._tf_buffer = Buffer(cache_time=Duration(seconds=30.0))
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._nav_client = ActionClient(self, NavigateToPose, "navigate_to_pose")

    def _spin_until(self, predicate, timeout_sec: float, label: str) -> bool:
        deadline = time.monotonic() + timeout_sec
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.2)
            if predicate():
                return True
        self.get_logger().error(f"Timed out waiting for {label}")
        return False

    def _get_tf(self, target: str, source: str):
        try:
            return self._tf_buffer.lookup_transform(target, source, Time())
        except TransformException:
            return None

    def _build_filtered_route(self) -> list[tuple[str, float, float]]:
        raw_route = build_hospital_patrol_route()
        filtered: list[tuple[str, float, float]] = []
        last_xy: tuple[float, float] | None = None
        for idx, (name, x, y) in enumerate(raw_route):
            if last_xy is not None and math.hypot(x - last_xy[0], y - last_xy[1]) < 0.6:
                continue
            label = name if name is not None else f"connector_{idx:03d}"
            filtered.append((label, float(x), float(y)))
            last_xy = (float(x), float(y))
        if self._max_waypoints > 0:
            filtered = filtered[: self._max_waypoints]
        return filtered

    def _send_and_wait(self, label: str, map_x: float, map_y: float, yaw: float) -> str:
        goal_msg = NavigateToPose.Goal()
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = map_x
        pose.pose.position.y = map_y
        pose.pose.position.z = 0.0
        pose.pose.orientation.z = math.sin(yaw * 0.5)
        pose.pose.orientation.w = math.cos(yaw * 0.5)
        goal_msg.pose = pose

        send_future = self._nav_client.send_goal_async(goal_msg)
        if not self._spin_until(send_future.done, 15.0, f"goal acceptance ({label})"):
            return "SEND_TIMEOUT"

        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            return "REJECTED"

        result_future = goal_handle.get_result_async()
        deadline = time.monotonic() + self._goal_timeout
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.2)
            if result_future.done():
                status = result_future.result().status
                if status == GoalStatus.STATUS_SUCCEEDED:
                    return "SUCCEEDED"
                if status == GoalStatus.STATUS_CANCELED:
                    return "CANCELED"
                return f"ABORTED({status})"

        cancel_future = goal_handle.cancel_goal_async()
        self._spin_until(cancel_future.done, 5.0, f"goal cancel ({label})")
        return "TIMEOUT"

    def _save_slam_map(self) -> None:
        maps_dir = PROJECT_ROOT / "ares_maps"
        maps_dir.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        output_prefix = maps_dir / f"hospital_slam_map_{stamp}"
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
            self.get_logger().warning(
                f"[MAP SAVE] map_saver_cli exited with code {result.returncode}"
            )

    def run_patrol(self) -> int:
        self.get_logger().info("[PATROL] Waiting for map->world TF and Nav2 /navigate_to_pose...")
        if not self._spin_until(
            lambda: self._get_tf("map", "world") is not None
            and self._get_tf("map", "chassis_link") is not None,
            180.0,
            "SLAM TF (map->world->chassis_link)",
        ):
            return 1

        if not self._spin_until(
            lambda: self._nav_client.wait_for_server(timeout_sec=0.2),
            120.0,
            "Nav2 /navigate_to_pose action server",
        ):
            return 1

        route = self._build_filtered_route()
        total = len(route)
        reached = 0
        skipped = 0
        self.get_logger().info(
            f"[PATROL] Starting autonomous Nav2 obstacle-avoiding mapping ({total} waypoints)"
        )

        for idx, (label, world_x, world_y) in enumerate(route, start=1):
            if not rclpy.ok():
                break

            tf_map_world = self._get_tf("map", "world")
            tf_map_base = self._get_tf("map", "chassis_link")
            if tf_map_world is None or tf_map_base is None:
                self.get_logger().warning(f"[PATROL] Missing TF at {label}; skipping.")
                skipped += 1
                continue

            map_x, map_y = transform_xy(tf_map_world, world_x, world_y)
            cur_x = tf_map_base.transform.translation.x
            cur_y = tf_map_base.transform.translation.y
            dist = math.hypot(map_x - cur_x, map_y - cur_y)
            if dist < 0.55:
                self.get_logger().info(
                    f"[PATROL {idx:03d}/{total:03d}] {label} already within {dist:.2f}m"
                )
                reached += 1
                continue

            yaw = math.atan2(map_y - cur_y, map_x - cur_x)
            self.get_logger().info(
                f"[PATROL {idx:03d}/{total:03d}] Navigating to {label} "
                f"(world=({world_x:.1f}, {world_y:.1f}) -> map=({map_x:.2f}, {map_y:.2f}), dist={dist:.2f}m)"
            )
            outcome = self._send_and_wait(label, map_x, map_y, yaw)
            if outcome == "SUCCEEDED":
                reached += 1
                self.get_logger().info(f"[REACHED {idx:03d}/{total:03d}] {label}")
            else:
                skipped += 1
                self.get_logger().warning(
                    f"[SKIP {idx:03d}/{total:03d}] {label}: {outcome} (continuing mapping patrol)"
                )

        self.get_logger().info(
            f"[PATROL DONE] Reached {reached}/{total} waypoints (skipped {skipped})."
        )
        if self._save_map and rclpy.ok():
            self._save_slam_map()
        return 0


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--goal-timeout",
        type=float,
        default=90.0,
        help="Per-waypoint timeout in seconds before skipping to the next zone",
    )
    parser.add_argument(
        "--max-waypoints",
        type=int,
        default=0,
        help="Limit number of waypoints (0 = full hospital patrol)",
    )
    parser.add_argument(
        "--no-save-map",
        action="store_true",
        help="Do not automatically save the SLAM map upon completion",
    )
    args, ros_args = parser.parse_known_args()

    rclpy.init(args=ros_args)
    node = Nav2HospitalPatrol(
        goal_timeout=args.goal_timeout,
        max_waypoints=args.max_waypoints,
        save_map=not args.no_save_map,
    )
    try:
        return node.run_patrol()
    except (KeyboardInterrupt, ExternalShutdownException):
        return 0
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
