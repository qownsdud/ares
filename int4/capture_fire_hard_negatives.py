#!/usr/bin/env python3
"""Save unannotated RGB frames for fire-detector hard-negative training."""

import argparse
from datetime import datetime
from pathlib import Path
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


class RawRGBImageCapture(Node):
    def __init__(self, output, topic, count, interval):
        super().__init__("fire_hard_negative_capture")
        self.output = output
        self.count = count
        self.interval = interval
        self.saved = 0
        self.last_saved = 0.0
        self.subscription = self.create_subscription(
            Image, topic, self.on_image, qos_profile_sensor_data
        )
        self.get_logger().info(
            f"Saving {count} unannotated frames from {topic} to {output}; "
            f"minimum interval={interval:.2f}s"
        )

    def on_image(self, message):
        if self.saved >= self.count:
            return
        now = time.monotonic()
        if now - self.last_saved < self.interval:
            return
        if message.encoding not in ("rgb8", "bgr8"):
            raise ValueError(
                f"Unsupported image encoding {message.encoding!r}; expected rgb8 or bgr8"
            )
        row_bytes = message.width * 3
        if message.step < row_bytes or len(message.data) < message.step * message.height:
            raise ValueError(
                f"Invalid image layout: {message.width}x{message.height}, step={message.step}"
            )
        rows = np.frombuffer(message.data, dtype=np.uint8).reshape(
            message.height, message.step
        )
        image = rows[:, :row_bytes].reshape(message.height, message.width, 3).copy()
        if message.encoding == "rgb8":
            image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)

        filename = (
            f"frame_{self.saved:04d}_"
            f"{datetime.now().strftime('%Y%m%d_%H%M%S_%f')}.png"
        )
        path = self.output / filename
        if not cv2.imwrite(str(path), image):
            raise OSError(f"Could not save RGB frame: {path}")
        self.saved += 1
        self.last_saved = now
        self.get_logger().info(f"Saved {self.saved}/{self.count}: {path}")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--topic", default="/robot1/camera/image_raw")
    parser.add_argument("--count", type=int, default=30)
    parser.add_argument("--interval", type=float, default=1.5)
    parser.add_argument("--timeout", type=float, default=180.0)
    args, ros_args = parser.parse_known_args(argv)
    if args.count < 1:
        parser.error("--count must be at least 1")
    if args.interval < 0:
        parser.error("--interval must be non-negative")
    if args.timeout <= 0:
        parser.error("--timeout must be positive")

    output = args.output.expanduser().resolve()
    output.mkdir(parents=True, exist_ok=True)
    rclpy.init(args=ros_args)
    node = RawRGBImageCapture(output, args.topic, args.count, args.interval)
    deadline = time.monotonic() + args.timeout
    try:
        while rclpy.ok() and node.saved < args.count:
            if time.monotonic() >= deadline:
                raise TimeoutError(
                    f"Captured {node.saved}/{args.count} frames before timeout"
                )
            rclpy.spin_once(node, timeout_sec=0.2)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
