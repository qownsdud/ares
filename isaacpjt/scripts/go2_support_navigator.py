#!/usr/bin/env python3
"""Autonomous Go2 support-robot navigator for the hospital rescue simulation.

This ROS 2 node runs beside the scout's mapper and planner:
- Waits for confirmed survivor coordinates from /detected_people.
- Plans through the scout's current LiDAR/Depth /map to a safe staging point near a survivor.
- Uses the support Go2's own /robot2/scan for a final forward-obstacle stop/turn guard.
- Drives only /robot2/cmd_vel and consumes /robot2/odom, leaving the scout's control loop isolated.
- Publishes the support pose, camera field of view, staging target, path, and world->robot2/base TF.
- Publishes static TF for the support camera and LiDAR frames used by its sensor topics.
"""

import json
import math
import sys
import threading

import numpy as np
import rclpy
from geometry_msgs.msg import Point, PoseStamped, TransformStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from go2_global_planner import astar_2d, dilate_mask


class Go2SupportNavigator(Node):
    def __init__(self) -> None:
        super().__init__("go2_support_navigator")
        self._lock = threading.Lock()
        self._map: OccupancyGrid | None = None
        self._map_receipt_sim = 0.0
        self._people: list[dict] = []
        self._pose: tuple[float, float, float] | None = None
        self._pose_receipt_sim = 0.0
        self._scan: tuple[np.ndarray, float, float, float, float] | None = None
        self._scan_receipt_sim = 0.0
        self._target: dict | None = None
        self._staging_goal: tuple[float, float] | None = None
        self._path: list[tuple[float, float]] = []
        self._completed_targets: set[int] = set()
        self._last_plan_sim = 0.0
        self._last_log_sim = 0.0

        latched_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._map_group = MutuallyExclusiveCallbackGroup()
        self._sensor_group = MutuallyExclusiveCallbackGroup()
        self._tf_broadcaster = TransformBroadcaster(self)
        self._static_tf_broadcaster = StaticTransformBroadcaster(self)
        self._publish_static_sensor_frames()

        self.create_subscription(
            OccupancyGrid, "/map", self._on_map, latched_qos, callback_group=self._map_group
        )
        self.create_subscription(
            String, "/detected_people", self._on_people, latched_qos, callback_group=self._map_group
        )
        self.create_subscription(
            Odometry, "/robot2/odom", self._on_odom, 10, callback_group=self._sensor_group
        )
        self.create_subscription(
            LaserScan,
            "/robot2/scan",
            self._on_scan,
            qos_profile_sensor_data,
            callback_group=self._sensor_group,
        )

        self._cmd_pub = self.create_publisher(Twist, "/robot2/cmd_vel", 10)
        self._path_pub = self.create_publisher(Path, "/robot2/path", 10)
        self._marker_pub = self.create_publisher(MarkerArray, "/robot2/pose_marker", 10)
        self._timer = self.create_timer(0.10, self._tick)
        self.get_logger().info(
            "[SUPPORT] Waiting for scout map and confirmed survivor coordinates; "
            "support robot remains stationary until a reachable target is available."
        )

    def _publish_static_sensor_frames(self) -> None:
        stamp = self.get_clock().now().to_msg()
        camera_tf = TransformStamped()
        camera_tf.header.stamp = stamp
        camera_tf.header.frame_id = "robot2/base"
        camera_tf.child_frame_id = "robot2/FrontCamera"
        camera_tf.transform.translation.x = 0.32
        camera_tf.transform.translation.z = 0.06
        half_pitch = math.radians(18.0) / 2.0
        camera_tf.transform.rotation.y = math.sin(half_pitch)
        camera_tf.transform.rotation.w = math.cos(half_pitch)

        lidar_tf = TransformStamped()
        lidar_tf.header.stamp = stamp
        lidar_tf.header.frame_id = "robot2/base"
        lidar_tf.child_frame_id = "robot2/Lidar360"
        lidar_tf.transform.translation.z = 0.14
        lidar_tf.transform.rotation.w = 1.0
        self._static_tf_broadcaster.sendTransform((camera_tf, lidar_tf))

    def _on_map(self, msg: OccupancyGrid) -> None:
        if msg.info.width == 0 or msg.info.height == 0:
            return
        with self._lock:
            self._map = msg
            self._map_receipt_sim = self.get_clock().now().nanoseconds * 1e-9

    def _on_people(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            if not isinstance(data, list):
                raise ValueError("detected_people payload must be a JSON list")
            people = []
            for person in data:
                if not isinstance(person, dict):
                    continue
                try:
                    target_id = int(person["id"])
                    map_x = float(person["map_x"])
                    map_y = float(person["map_y"])
                except (KeyError, TypeError, ValueError):
                    continue
                if math.isfinite(map_x) and math.isfinite(map_y):
                    people.append({"id": target_id, "map_x": map_x, "map_y": map_y})
        except (json.JSONDecodeError, ValueError) as exc:
            self.get_logger().warning(f"Invalid /detected_people payload: {exc}")
            return
        with self._lock:
            self._people = people

    def _on_odom(self, msg: Odometry) -> None:
        position = msg.pose.pose.position
        orientation = msg.pose.pose.orientation
        yaw = math.atan2(
            2.0 * (orientation.w * orientation.z + orientation.x * orientation.y),
            1.0 - 2.0 * (orientation.y * orientation.y + orientation.z * orientation.z),
        )
        pose = (float(position.x), float(position.y), yaw)
        with self._lock:
            self._pose = pose
            self._pose_receipt_sim = self.get_clock().now().nanoseconds * 1e-9

        tf = TransformStamped()
        tf.header = msg.header
        tf.header.frame_id = msg.header.frame_id or "map"
        tf.child_frame_id = msg.child_frame_id or "robot2/base"
        tf.transform.translation.x = position.x
        tf.transform.translation.y = position.y
        tf.transform.translation.z = position.z
        tf.transform.rotation = orientation
        self._tf_broadcaster.sendTransform(tf)

    def _on_scan(self, msg: LaserScan) -> None:
        with self._lock:
            self._scan = (
                np.asarray(msg.ranges, dtype=np.float32).copy(),
                float(msg.angle_min),
                float(msg.angle_increment),
                float(msg.range_min),
                float(msg.range_max),
            )
            self._scan_receipt_sim = self.get_clock().now().nanoseconds * 1e-9

    @staticmethod
    def _world_to_cell(x: float, y: float, msg: OccupancyGrid) -> tuple[int, int]:
        resolution = max(float(msg.info.resolution), 1e-3)
        return (
            int(math.floor((x - msg.info.origin.position.x) / resolution)),
            int(math.floor((y - msg.info.origin.position.y) / resolution)),
        )

    def _plan_to_survivor(
        self, msg: OccupancyGrid, pose: tuple[float, float, float], person: dict
    ) -> tuple[list[tuple[float, float]], tuple[float, float]] | None:
        width, height = int(msg.info.width), int(msg.info.height)
        resolution = max(float(msg.info.resolution), 1e-3)
        grid = np.asarray(msg.data, dtype=np.int16).reshape((height, width))
        sx, sy = self._world_to_cell(pose[0], pose[1], msg)
        if not (0 <= sx < width and 0 <= sy < height):
            return None

        hard_obstacles = grid >= 90
        blocked = dilate_mask(hard_obstacles, max(1, int(0.25 / resolution)))
        soft_cost = np.zeros(grid.shape, dtype=np.float32)
        soft_cost[grid == -1] = 8.0
        soft_cost[(grid >= 50) & (grid < 90)] = 5.0

        target_x, target_y = float(person["map_x"]), float(person["map_y"])
        candidates: list[tuple[float, float, float, int, int]] = []
        for radius in (0.85, 1.05, 1.25):
            for angle in np.linspace(-math.pi, math.pi, 16, endpoint=False):
                gx_world = target_x + radius * math.cos(float(angle))
                gy_world = target_y + radius * math.sin(float(angle))
                gx, gy = self._world_to_cell(gx_world, gy_world, msg)
                if not (0 <= gx < width and 0 <= gy < height):
                    continue
                if blocked[gy, gx]:
                    continue
                candidates.append(
                    (math.hypot(gx_world - pose[0], gy_world - pose[1]), gx_world, gy_world, gx, gy)
                )
        candidates.sort(key=lambda candidate: candidate[0])

        known_y, known_x = np.nonzero(grid != -1)
        pad = max(1, int(1.0 / resolution))
        x0 = max(0, min(sx, int(known_x.min()) if known_x.size else sx) - pad)
        x1 = min(width, max(sx, int(known_x.max()) if known_x.size else sx) + pad + 1)
        y0 = max(0, min(sy, int(known_y.min()) if known_y.size else sy) - pad)
        y1 = min(height, max(sy, int(known_y.max()) if known_y.size else sy) + pad + 1)

        for _, gx_world, gy_world, gx, gy in candidates[:12]:
            path_cells = astar_2d(
                blocked[y0:y1, x0:x1],
                soft_cost[y0:y1, x0:x1],
                (sx - x0, sy - y0),
                (gx - x0, gy - y0),
                max_expansions=40000,
            )
            if path_cells is None:
                continue
            path = [
                (
                    msg.info.origin.position.x + (cell_x + x0 + 0.5) * resolution,
                    msg.info.origin.position.y + (cell_y + y0 + 0.5) * resolution,
                )
                for cell_x, cell_y in path_cells
            ]
            return path, (gx_world, gy_world)
        return None

    def _publish_path(self, points: list[tuple[float, float]]) -> None:
        msg = Path()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        if points:
            stride = max(1, len(points) // 200)
            selected = points[::stride]
            if selected[-1] != points[-1]:
                selected.append(points[-1])
            for index, (x, y) in enumerate(selected):
                pose = PoseStamped()
                pose.header = msg.header
                pose.pose.position.x = x
                pose.pose.position.y = y
                pose.pose.position.z = 0.02
                if index + 1 < len(selected):
                    next_x, next_y = selected[index + 1]
                    yaw = math.atan2(next_y - y, next_x - x)
                    pose.pose.orientation.z = math.sin(yaw / 2.0)
                    pose.pose.orientation.w = math.cos(yaw / 2.0)
                else:
                    pose.pose.orientation.w = 1.0
                msg.poses.append(pose)
        self._path_pub.publish(msg)

    def _publish_pose_markers(
        self, pose: tuple[float, float, float], target: dict | None
    ) -> None:
        rx, ry, yaw = pose
        stamp = self.get_clock().now().to_msg()
        markers = MarkerArray()
        fov = Marker()
        fov.header.frame_id = "map"
        fov.header.stamp = stamp
        fov.ns = "robot2_camera_fov"
        fov.id = 0
        fov.type = Marker.TRIANGLE_LIST
        fov.action = Marker.ADD
        fov.pose.orientation.w = 1.0
        fov.scale.x = fov.scale.y = fov.scale.z = 1.0
        fov.color.r, fov.color.g, fov.color.b, fov.color.a = 0.05, 0.85, 0.55, 0.20
        fov.lifetime.sec = 1
        camera_x = rx + 0.32 * math.cos(yaw)
        camera_y = ry + 0.32 * math.sin(yaw)
        half_fov = math.radians(87.0 / 2.0)
        for index in range(16):
            angle0 = yaw - half_fov + 2.0 * half_fov * index / 16
            angle1 = yaw - half_fov + 2.0 * half_fov * (index + 1) / 16
            fov.points.extend(
                (
                    Point(x=camera_x, y=camera_y, z=0.04),
                    Point(x=camera_x + 3.0 * math.cos(angle0), y=camera_y + 3.0 * math.sin(angle0), z=0.04),
                    Point(x=camera_x + 3.0 * math.cos(angle1), y=camera_y + 3.0 * math.sin(angle1), z=0.04),
                )
            )
        markers.markers.append(fov)

        robot = Marker()
        robot.header.frame_id = "map"
        robot.header.stamp = stamp
        robot.ns = "robot2_pose"
        robot.id = 1
        robot.type = Marker.SPHERE
        robot.action = Marker.ADD
        robot.pose.position.x = rx
        robot.pose.position.y = ry
        robot.pose.position.z = 0.12
        robot.pose.orientation.w = 1.0
        robot.scale.x = robot.scale.y = 0.30
        robot.scale.z = 0.20
        robot.color.r, robot.color.g, robot.color.b, robot.color.a = 0.05, 0.95, 0.35, 1.0
        robot.lifetime.sec = 1
        markers.markers.append(robot)

        target_marker = Marker()
        target_marker.header.frame_id = "map"
        target_marker.header.stamp = stamp
        target_marker.ns = "robot2_target"
        target_marker.id = 2
        target_marker.pose.orientation.w = 1.0
        target_marker.lifetime.sec = 1
        if target is None:
            target_marker.action = Marker.DELETE
        else:
            target_marker.action = Marker.ADD
            target_marker.type = Marker.CYLINDER
            target_marker.pose.position.x = float(target["map_x"])
            target_marker.pose.position.y = float(target["map_y"])
            target_marker.pose.position.z = 0.08
            target_marker.scale.x = target_marker.scale.y = 0.45
            target_marker.scale.z = 0.08
            target_marker.color.r, target_marker.color.g, target_marker.color.b = 1.0, 0.1, 0.8
            target_marker.color.a = 0.85
        markers.markers.append(target_marker)
        self._marker_pub.publish(markers)

    def _front_clearances(self, scan: tuple[np.ndarray, float, float, float, float]) -> tuple[float, float, float]:
        ranges, angle_min, angle_increment, range_min, range_max = scan
        angles = angle_min + np.arange(ranges.size, dtype=np.float32) * angle_increment
        valid = np.isfinite(ranges) & (ranges >= range_min) & (ranges <= range_max)
        front = valid & (np.abs(angles) <= 0.40)
        left = valid & (angles >= 0.45) & (angles <= 1.35)
        right = valid & (angles <= -0.45) & (angles >= -1.35)
        default = min(range_max, 8.0)
        front_min = float(np.min(ranges[front])) if np.any(front) else default
        left_min = float(np.min(ranges[left])) if np.any(left) else default
        right_min = float(np.min(ranges[right])) if np.any(right) else default
        return front_min, left_min, right_min

    def _publish_cmd(self, vx: float, wz: float = 0.0) -> None:
        msg = Twist()
        msg.linear.x = float(vx)
        msg.angular.z = float(wz)
        self._cmd_pub.publish(msg)

    def _warn_wait(self, reason: str, now_sim: float) -> None:
        if now_sim - self._last_log_sim >= 3.0:
            self.get_logger().warning(f"[SUPPORT] Stopped: {reason}.")
            self._last_log_sim = now_sim

    def _tick(self) -> None:
        now_sim = self.get_clock().now().nanoseconds * 1e-9
        with self._lock:
            map_msg = self._map
            map_receipt_sim = self._map_receipt_sim
            people = list(self._people)
            pose = self._pose
            pose_receipt_sim = self._pose_receipt_sim
            scan = self._scan
            scan_receipt_sim = self._scan_receipt_sim
        if pose is None:
            self._publish_cmd(0.0)
            self._warn_wait("waiting for /robot2/odom", now_sim)
            return
        if now_sim <= 0.0:
            self._publish_cmd(0.0)
            return
        if now_sim - pose_receipt_sim > 0.5:
            self._publish_cmd(0.0)
            self._warn_wait("support odometry is stale", now_sim)
            return

        if self._target is None:
            available = [
                person for person in people if int(person["id"]) not in self._completed_targets
            ]
            if available:
                available.sort(
                    key=lambda person: math.hypot(
                        float(person["map_x"]) - pose[0], float(person["map_y"]) - pose[1]
                    )
                )
                self._target = available[0]
                self._path = []
                self._staging_goal = None
                self.get_logger().info(
                    f"[SUPPORT] Confirmed survivor #{self._target['id']} received; planning approach."
                )

        self._publish_pose_markers(pose, self._target)
        if self._target is None:
            self._publish_cmd(0.0)
            return
        if map_msg is None or now_sim - map_receipt_sim > 1.0:
            self._publish_cmd(0.0)
            self._warn_wait("scout /map is missing or stale", now_sim)
            return
        if scan is None or now_sim - scan_receipt_sim > 0.5:
            self._publish_cmd(0.0)
            self._warn_wait("/robot2/scan is missing or stale", now_sim)
            return

        if not self._path or now_sim - self._last_plan_sim >= 1.5:
            plan = self._plan_to_survivor(map_msg, pose, self._target)
            self._last_plan_sim = now_sim
            if plan is None:
                self._path = []
                self._staging_goal = None
                self._publish_path([])
                self._publish_cmd(0.0)
                if now_sim - self._last_log_sim >= 3.0:
                    self.get_logger().warning(
                        f"[SUPPORT] No safe mapped route to survivor #{self._target['id']} yet; waiting for scout map updates."
                    )
                    self._last_log_sim = now_sim
                return
            self._path, self._staging_goal = plan
            self._publish_path(self._path)
            self.get_logger().info(
                f"[SUPPORT] Route to survivor #{self._target['id']} ready: "
                f"{len(self._path)} cells, staging=({self._staging_goal[0]:.2f},{self._staging_goal[1]:.2f})."
            )

        rx, ry, yaw = pose
        if self._staging_goal and math.hypot(self._staging_goal[0] - rx, self._staging_goal[1] - ry) < 0.35:
            target_id = int(self._target["id"])
            self._completed_targets.add(target_id)
            self.get_logger().info(
                f"[SUPPORT] Arrived near survivor #{target_id}; stopping at the safe staging point."
            )
            self._target = None
            self._path = []
            self._staging_goal = None
            self._publish_path([])
            self._publish_cmd(0.0)
            return

        if len(self._path) < 2:
            self._publish_cmd(0.0)
            return
        lookahead = 0.70
        nearest_index = min(
            range(len(self._path)),
            key=lambda index: math.hypot(self._path[index][0] - rx, self._path[index][1] - ry),
        )
        aim = self._path[-1]
        for point in self._path[nearest_index:]:
            if math.hypot(point[0] - rx, point[1] - ry) >= lookahead:
                aim = point
                break
        desired_yaw = math.atan2(aim[1] - ry, aim[0] - rx)
        yaw_error = math.atan2(math.sin(desired_yaw - yaw), math.cos(desired_yaw - yaw))
        front, left, right = self._front_clearances(scan)
        if front < 0.55:
            self._publish_cmd(0.0, 0.45 if left >= right else -0.45)
            return

        speed = min(0.55, max(0.12, math.hypot(aim[0] - rx, aim[1] - ry) * 0.65))
        if abs(yaw_error) > math.radians(55.0):
            speed = 0.0
        else:
            speed *= max(0.25, math.cos(yaw_error))
        self._publish_cmd(speed, float(np.clip(1.4 * yaw_error, -0.8, 0.8)))


def main() -> int:
    rclpy.init(args=sys.argv[1:])
    node = Go2SupportNavigator()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node._publish_cmd(0.0)
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
