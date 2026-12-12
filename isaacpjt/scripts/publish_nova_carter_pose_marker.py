#!/usr/bin/env python3
"""Publish Nova Carter's live pose as a red RViz marker in the SLAM map."""

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker


class NovaCarterPoseMarker(Node):
    def __init__(self) -> None:
        super().__init__("nova_carter_pose_marker")
        self._world_frame = "world"
        self._base_frame = "chassis_link"
        self._buffer = Buffer(cache_time=Duration(seconds=30.0))
        self._listener = TransformListener(self._buffer, self)
        self._publisher = self.create_publisher(
            Marker, "/nova_carter/pose_marker", 10
        )
        self._timer = self.create_timer(0.1, self._publish_pose)

    def _publish_pose(self) -> None:
        try:
            transform = self._buffer.lookup_transform(
                self._world_frame, self._base_frame, Time()
            )
        except TransformException as exc:
            self.get_logger().debug(f"Waiting for Carter TF: {exc}")
            return

        marker = self._make_marker(transform, self.get_clock().now().to_msg())
        self._publisher.publish(marker)

    def _make_marker(self, transform: TransformStamped, stamp) -> Marker:
        marker = Marker()
        marker.header.frame_id = self._world_frame
        marker.header.stamp = stamp
        marker.ns = "nova_carter"
        marker.id = 0
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        marker.pose.position.x = transform.transform.translation.x
        marker.pose.position.y = transform.transform.translation.y
        marker.pose.position.z = 0.12
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.35
        marker.scale.y = 0.35
        marker.scale.z = 0.18
        marker.color.r = 1.0
        marker.color.g = 0.0
        marker.color.b = 0.0
        marker.color.a = 1.0
        marker.frame_locked = True
        return marker


def main(args=None) -> None:
    rclpy.init(args=args)
    node = NovaCarterPoseMarker()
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
