"""Publish the existing RGB-mask synthetic thermal view as a ROS image."""

import argparse
from pathlib import Path

import rclpy
from cv_bridge import CvBridge, CvBridgeError
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from ultralytics import YOLO

from go2_thermal import detect

BASE = Path(__file__).resolve().parents[1]
DEFAULT_MODEL = BASE / "runs/go2_thermal/wispy_curriculum_100ep/weights/best.pt"
INPUT_TOPIC = "/go2/camera/image_raw"
THERMAL_TOPIC = "/go2/thermal/image_raw"


class Go2ThermalNode(Node):
    def __init__(self, model_path: Path):
        super().__init__("go2_synthetic_thermal")
        if not model_path.is_file():
            raise FileNotFoundError(f"Fire segmentation model not found: {model_path}")
        self.model = YOLO(str(model_path))
        self.bridge = CvBridge()
        self.publisher = self.create_publisher(
            Image, THERMAL_TOPIC, qos_profile_sensor_data
        )
        self.subscription = self.create_subscription(
            Image, INPUT_TOPIC, self.on_image, qos_profile_sensor_data
        )
        self.get_logger().info(
            f"Model ready; using RGB from {INPUT_TOPIC} and publishing synthetic "
            f"thermal images on {THERMAL_TOPIC}"
        )

    def on_image(self, message: Image) -> None:
        try:
            bgr = self.bridge.imgmsg_to_cv2(message, desired_encoding="bgr8")
            _, _, heat = detect(self.model, bgr)
            thermal = self.bridge.cv2_to_imgmsg(heat, encoding="bgr8")
        except CvBridgeError as error:
            self.get_logger().error(f"Could not convert an image message: {error}")
            return
        thermal.header = message.header
        self.publisher.publish(thermal)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--model", type=Path, default=DEFAULT_MODEL)
    args = parser.parse_args()

    rclpy.init(args=[])
    node = Go2ThermalNode(args.model)
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
