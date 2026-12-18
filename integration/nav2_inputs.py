#!/usr/bin/env python3
"""Feed robot1 depth/scene constraints to Nav2 without changing simulator assets.

Obstacle marking and clearing use separate clouds. The clearing cloud contains
valid measured endpoints (including floor) so departed obstacles are removable.
Both retain the camera frame and sensor stamp; never relabel camera XYZ as map.
"""
from copy import deepcopy
import time

import numpy as np
import rclpy
from nav2_msgs.msg import CostmapFilterInfo, SpeedLimit
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, LaserScan, PointCloud2, PointField
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformException, TransformListener

from integration_common import exploration_bounds, latched_qos
from nav2_geometry import decode_depth, info_origin, keepout_mask, obstacle_mask, project_depth, rotation_matrix


class Nav2Inputs(Node):
    def __init__(self):
        super().__init__("nav2_inputs")
        defaults = {
            "base_frame": "robot1/base", "global_frame": "map", "stride": 4,
            "min_range": 0.22, "max_range": 2.8, "min_obstacle_height": 0.14,
            "max_obstacle_height": 1.50, "max_forward": 2.6,
            "sensor_timeout": 1.0, "bounds_margin": 0.45, "rough_speed_limit": 0.35,
        }
        self.settings = {k: self.declare_parameter(k, v).value for k, v in defaults.items()}
        self.intrinsics = None
        self.info_frame = ""
        self.map_signature = None
        self.last_depth = self.last_scan = -float("inf")
        self.tf = Buffer(cache_time=Duration(seconds=10.0))
        self.listener = TransformListener(self.tf, self)
        self.mark = self.create_publisher(PointCloud2, "/robot1/depth/obstacles", 5)
        self.clear = self.create_publisher(PointCloud2, "/robot1/depth/clearing", 5)
        self.mask_pub = self.create_publisher(OccupancyGrid, "/robot1/keepout_mask", latched_qos())
        self.info_pub = self.create_publisher(CostmapFilterInfo, "/robot1/keepout_info", latched_qos())
        self.ready = self.create_publisher(Bool, "/robot1/nav2_inputs_ready", 5)
        self.speed = self.create_publisher(SpeedLimit, "/robot1/speed_limit", 5)
        self.create_subscription(CameraInfo, "/robot1/camera/camera_info", self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, "/robot1/camera/depth/image_raw", self.on_depth, qos_profile_sensor_data)
        self.create_subscription(LaserScan, "/robot1/scan_nav", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid, "/map_web", self.on_map, latched_qos())
        self.create_timer(0.1, self.report_ready)
        self.fields = [PointField(name=n, offset=i*4, datatype=PointField.FLOAT32, count=1)
                       for i, n in enumerate(("x", "y", "z"))]

    def on_info(self, msg):
        fx, fy, cx, cy = msg.k[0], msg.k[4], msg.k[2], msg.k[5]
        if all(np.isfinite((fx, fy, cx, cy))) and fx > 1 and fy > 1:
            self.intrinsics = (fx, fy, cx, cy)
            self.info_frame = msg.header.frame_id

    def on_scan(self, msg):
        if msg.ranges and msg.header.frame_id:
            self.last_scan = time.monotonic()

    @staticmethod
    def components(transform):
        p, q = transform.transform.translation, transform.transform.rotation
        return (p.x, p.y, p.z), (q.x, q.y, q.z, q.w)

    def cloud(self, points, header):
        points = np.asarray(points, dtype="<f4")
        msg = PointCloud2()
        msg.header = deepcopy(header)
        msg.height, msg.width = 1, len(points)
        msg.fields = self.fields
        msg.is_bigendian, msg.is_dense = False, True
        msg.point_step, msg.row_step = 12, 12*len(points)
        msg.data = points.tobytes()
        return msg

    def on_depth(self, msg):
        if self.intrinsics is None or not msg.header.frame_id:
            return
        if self.info_frame and self.info_frame != msg.header.frame_id:
            self.get_logger().error("CameraInfo/Image frame mismatch", throttle_duration_sec=5.0)
            return
        # Timestamp zero would request the latest TF, not the acquisition TF.
        if msg.header.stamp.sec == 0 and msg.header.stamp.nanosec == 0:
            return
        p = self.settings
        try:
            stamp = Time.from_msg(msg.header.stamp)
            camera = self.tf.lookup_transform(p["global_frame"], msg.header.frame_id, stamp)
            base = self.tf.lookup_transform(p["global_frame"], p["base_frame"], stamp)
            depth = decode_depth(msg.data, msg.height, msg.width, msg.step, msg.encoding, msg.is_bigendian)
            points = project_depth(depth, self.intrinsics, p["stride"], p["min_range"], p["max_range"])
            marked, rough, posture_ok = obstacle_mask(
                points, *self.components(camera), *self.components(base),
                p["min_obstacle_height"], p["max_obstacle_height"], p["max_forward"])
            if not posture_ok:
                # 14도 넘게 기울면 깊이 점은 쓰지 않지만 입력이 끊긴 것으로 보지는 않는다. 끊긴 것으로 보면 모든 이동 명령이 막혀,
                # 비스듬히 기댄 로봇이 몸을 빼지 못하고 영원히 선다 (v1nav2/run1). 빈 점을 내고 천천히만 걷게 한다.
                # 정말 넘어진 자세 (약 45도 넘음) 는 원래대로 막는다
                if rotation_matrix(self.components(base)[1])[2, 2] < 0.7:
                    return
                points, marked, rough = points[:0], marked[:0], True
        except (TransformException, ValueError) as exc:
            self.get_logger().warning(f"Depth not forwarded: {exc}", throttle_duration_sec=5.0)
            return
        self.clear.publish(self.cloud(points, msg.header))
        self.mark.publish(self.cloud(points[marked], msg.header))
        limit = SpeedLimit()
        limit.header = deepcopy(msg.header)
        limit.percentage = False
        limit.speed_limit = float(p["rough_speed_limit"] if rough else 0.0)
        self.speed.publish(limit)
        self.last_depth = time.monotonic()

    def on_map(self, msg):
        if msg.header.frame_id != self.settings["global_frame"]:
            return
        try:
            origin = info_origin(msg.info)
            signature = (msg.info.width, msg.info.height, msg.info.resolution, origin)
            if signature == self.map_signature:
                return
            data = keepout_mask(*signature[:3], origin, exploration_bounds(), self.settings["bounds_margin"])
            mask = OccupancyGrid()
            mask.header = deepcopy(msg.header)
            mask.info = deepcopy(msg.info)
            mask.data = data.ravel().tolist()
            info = CostmapFilterInfo()
            info.header = deepcopy(msg.header)
            info.type, info.filter_mask_topic = 0, "/robot1/keepout_mask"
            info.base, info.multiplier = 0.0, 1.0
            self.mask_pub.publish(mask)
            self.info_pub.publish(info)
            self.map_signature = signature
        except ValueError as exc:
            self.map_signature = None
            self.get_logger().error(str(exc), throttle_duration_sec=5.0)

    def report_ready(self):
        now = time.monotonic()
        valid = (self.map_signature is not None and
                 now-self.last_depth < self.settings["sensor_timeout"] and
                 now-self.last_scan < self.settings["sensor_timeout"])
        self.ready.publish(Bool(data=valid))


def main():
    rclpy.init()
    node = Nav2Inputs()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.ready.publish(Bool(data=False))
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
