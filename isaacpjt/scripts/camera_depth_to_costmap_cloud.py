#!/usr/bin/env python3
"""Convert Nova Carter's front camera depth image into a filtered 3D PointCloud2 for Nav2 Costmap2D."""

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField


class CameraDepthToCostmapCloud(Node):
    def __init__(self) -> None:
        super().__init__("camera_depth_to_costmap_cloud")

        self.declare_parameter("depth_topic", "/nova_carter/camera/depth/image_raw")
        self.declare_parameter("camera_info_topic", "/nova_carter/camera/camera_info")
        self.declare_parameter("output_topic", "/nova_carter/camera/obstacle_points")
        self.declare_parameter("stride", 4)
        self.declare_parameter("min_range", 0.25)
        self.declare_parameter("max_range", 6.0)

        depth_topic = str(self.get_parameter("depth_topic").value)
        camera_info_topic = str(self.get_parameter("camera_info_topic").value)
        output_topic = str(self.get_parameter("output_topic").value)
        self._stride = max(1, int(self.get_parameter("stride").value))
        self._min_range = float(self.get_parameter("min_range").value)
        self._max_range = float(self.get_parameter("max_range").value)

        self._fx: float | None = None
        self._fy: float | None = None
        self._cx: float | None = None
        self._cy: float | None = None
        self._grid_shape: tuple[int, int] | None = None
        self._u_grid: np.ndarray | None = None
        self._v_grid: np.ndarray | None = None

        self._fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        ]

        # Reliable/Volatile publisher is compatible with both Reliable and BestEffort subscribers.
        pub_qos = QoSProfile(
            depth=5,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self._pub = self.create_publisher(PointCloud2, output_topic, pub_qos)
        self._info_sub = self.create_subscription(
            CameraInfo,
            camera_info_topic,
            self._on_camera_info,
            qos_profile_sensor_data,
        )
        self._depth_sub = self.create_subscription(
            Image,
            depth_topic,
            self._on_depth,
            qos_profile_sensor_data,
        )
        self._published_once = False
        self.get_logger().info(
            f"Converting {depth_topic} -> {output_topic} "
            f"(stride={self._stride}, range=[{self._min_range}, {self._max_range}]m)"
        )

    def _on_camera_info(self, msg: CameraInfo) -> None:
        fx = float(msg.k[0])
        fy = float(msg.k[4])
        cx = float(msg.k[2])
        cy = float(msg.k[5])
        if fx <= 0.0 or fy <= 0.0:
            return
        self._fx = fx
        self._fy = fy
        self._cx = cx
        self._cy = cy

    def _ensure_pixel_grid(self, height: int, width: int) -> None:
        if self._grid_shape == (height, width):
            return
        vs = np.arange(0, height, self._stride, dtype=np.float32)
        us = np.arange(0, width, self._stride, dtype=np.float32)
        self._u_grid, self._v_grid = np.meshgrid(us, vs)
        self._grid_shape = (height, width)

    def _decode_depth(self, msg: Image) -> np.ndarray | None:
        if msg.height == 0 or msg.width == 0:
            return None
        if msg.encoding == "32FC1":
            dtype = np.dtype(">f4" if msg.is_bigendian else "<f4")
            row_elems = msg.step // 4
            buf = np.frombuffer(msg.data, dtype=dtype)
            if buf.size < msg.height * row_elems:
                return None
            return buf[: msg.height * row_elems].reshape(msg.height, row_elems)[:, : msg.width].astype(
                np.float32, copy=False
            )
        if msg.encoding == "16UC1":
            dtype = np.dtype(">u2" if msg.is_bigendian else "<u2")
            row_elems = msg.step // 2
            buf = np.frombuffer(msg.data, dtype=dtype)
            if buf.size < msg.height * row_elems:
                return None
            depth_mm = buf[: msg.height * row_elems].reshape(msg.height, row_elems)[:, : msg.width]
            return depth_mm.astype(np.float32) * 0.001
        self.get_logger().warning(f"Unsupported depth encoding: {msg.encoding}", throttle_duration_sec=5.0)
        return None

    def _on_depth(self, msg: Image) -> None:
        if self._fx is None or self._fy is None or self._cx is None or self._cy is None:
            return
        depth = self._decode_depth(msg)
        if depth is None:
            return

        self._ensure_pixel_grid(msg.height, msg.width)
        z = depth[:: self._stride, :: self._stride]
        valid = np.isfinite(z) & (z >= self._min_range) & (z <= self._max_range)

        if np.any(valid):
            z_valid = z[valid]
            u_valid = self._u_grid[valid]
            v_valid = self._v_grid[valid]
            x_valid = (u_valid - self._cx) * z_valid / self._fx
            y_valid = (v_valid - self._cy) * z_valid / self._fy
            points = np.column_stack((x_valid, y_valid, z_valid)).astype(np.float32, copy=False)
        else:
            points = np.empty((0, 3), dtype=np.float32)

        cloud = PointCloud2()
        cloud.header.frame_id = msg.header.frame_id
        cloud.header.stamp = self.get_clock().now().to_msg()
        cloud.height = 1
        cloud.width = int(points.shape[0])
        cloud.fields = self._fields
        cloud.is_bigendian = False
        cloud.point_step = 12
        cloud.row_step = cloud.point_step * cloud.width
        cloud.is_dense = True
        cloud.data = points.tobytes()
        self._pub.publish(cloud)

        if not self._published_once and cloud.width > 0:
            self._published_once = True
            self.get_logger().info(
                f"Publishing camera obstacle cloud on {self._pub.topic_name} "
                f"({cloud.width} points, frame={cloud.header.frame_id})"
            )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CameraDepthToCostmapCloud()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
