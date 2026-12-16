#!/usr/bin/env python3
"""Publish a synthetic person-and-flame temperature view derived from RGB."""

import argparse
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from ultralytics import YOLO

from thermal_field import accepted_instance_indices, combined_thermal_rgb


FIRE_CONFIDENCE = 0.60
PERSON_CONFIDENCE = 0.35
FIRE_MAX_AREA_FRACTION = 0.20
PERSON_MAX_AREA_FRACTION = 0.50


def accepted_detections(result, confidence, max_area_fraction):
    if result.masks is None or result.boxes is None:
        return []
    masks = result.masks.data.cpu().numpy()
    confidences = result.boxes.conf.cpu().numpy()
    boxes = result.boxes.xyxy.cpu().numpy()
    indices = accepted_instance_indices(
        masks, confidences, confidence, max_area_fraction
    )
    return [
        (masks[index] > 0.5, boxes[index], float(confidences[index]))
        for index in indices
    ]


def annotate_rgb(frame, fire_detections, person_detections):
    overlay = frame.copy()
    fire_mask = np.zeros(frame.shape[:2], dtype=bool)
    for mask, _, _ in fire_detections:
        fire_mask |= mask
        overlay[mask] = (0, 70, 255)
    for mask, _, _ in person_detections:
        overlay[mask & ~fire_mask] = (255, 140, 0)
    annotated = cv2.addWeighted(frame, 0.72, overlay, 0.28, 0)

    for detections, label, color in (
        (fire_detections, "fire", (0, 70, 255)),
        (person_detections, "person", (255, 140, 0)),
    ):
        for _, box, confidence in detections:
            x0, y0, x1, y1 = (int(round(value)) for value in box)
            cv2.rectangle(annotated, (x0, y0), (x1, y1), color, 2)
            cv2.putText(
                annotated,
                f"{label} {confidence:.2f}",
                (x0, max(18, y0 - 6)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                color,
                2,
                cv2.LINE_AA,
            )
    return annotated


class ThermalCamera(Node):
    def __init__(
        self,
        fire_weights,
        person_weights,
        rgb_topic,
        detection_topic,
        thermal_topic,
        capture_dir=None,
    ):
        super().__init__("thermal_camera")
        self.fire_model = YOLO(str(fire_weights))
        self.person_model = YOLO(str(person_weights))
        self.capture_dir = Path(capture_dir) if capture_dir else None
        self.capture_index = 0
        self.capture_run_id = datetime.now().strftime("%Y%m%d_%H%M%S")
        if self.capture_dir:
            self.capture_dir.mkdir(parents=True, exist_ok=True)
        self.detection_publisher = self.create_publisher(
            Image, detection_topic, qos_profile_sensor_data
        )
        self.publisher = self.create_publisher(Image, thermal_topic, qos_profile_sensor_data)
        self.subscription = self.create_subscription(
            Image, rgb_topic, self.on_image, qos_profile_sensor_data
        )
        self.get_logger().info(
            f"RGB detections: {rgb_topic} -> {detection_topic}; "
            f"thermal masks -> {thermal_topic}; "
            f"fire={fire_weights}, person={person_weights}"
        )
        blank = np.zeros((240, 320, 3), dtype=np.uint8)
        self.fire_model(
            blank,
            imgsz=416,
            conf=FIRE_CONFIDENCE,
            retina_masks=True,
            classes=[0],
            verbose=False,
        )
        self.person_model(
            blank,
            imgsz=416,
            conf=PERSON_CONFIDENCE,
            retina_masks=True,
            classes=[0],
            verbose=False,
        )

    def on_image(self, message):
        if message.encoding not in ("rgb8", "bgr8"):
            self.get_logger().error(
                f"Unsupported RGB encoding {message.encoding!r}; expected rgb8 or bgr8"
            )
            return
        row_bytes = message.width * 3
        if message.step < row_bytes or len(message.data) < message.step * message.height:
            raise ValueError(
                f"Invalid image layout: {message.width}x{message.height}, step={message.step}"
            )
        rows = np.frombuffer(message.data, dtype=np.uint8).reshape(
            message.height, message.step
        )
        image = rows[:, :row_bytes].reshape(message.height, message.width, 3).copy()
        bgr = cv2.cvtColor(image, cv2.COLOR_RGB2BGR) if message.encoding == "rgb8" else image

        fire_result = self.fire_model(
            bgr,
            imgsz=416,
            conf=FIRE_CONFIDENCE,
            retina_masks=True,
            classes=[0],
            verbose=False,
        )[0]
        person_result = self.person_model(
            bgr,
            imgsz=416,
            conf=PERSON_CONFIDENCE,
            retina_masks=True,
            classes=[0],
            verbose=False,
        )[0]
        fire_detections = accepted_detections(
            fire_result, FIRE_CONFIDENCE, FIRE_MAX_AREA_FRACTION
        )
        person_detections = accepted_detections(
            person_result, PERSON_CONFIDENCE, PERSON_MAX_AREA_FRACTION
        )
        fire_segmentation = np.zeros(bgr.shape[:2], dtype=bool)
        person_mask = np.zeros(bgr.shape[:2], dtype=bool)
        for mask, _, _ in fire_detections:
            fire_segmentation |= mask
        for mask, _, _ in person_detections:
            person_mask |= mask
        heat = combined_thermal_rgb(fire_segmentation, person_mask)
        annotated = annotate_rgb(bgr, fire_detections, person_detections)

        self._publish_image(
            self.detection_publisher,
            message.header,
            annotated,
            "bgr8",
        )
        self._publish_image(self.publisher, message.header, heat, "rgb8")
        if fire_detections and self.capture_dir:
            self._save_fire_pair(annotated, heat, fire_detections)

    def _save_fire_pair(self, annotated_rgb, thermal_rgb, detections):
        self.capture_index += 1
        prefix = f"fire_{self.capture_run_id}_{self.capture_index:05d}"
        rgb_path = self.capture_dir / f"{prefix}_rgb.png"
        thermal_path = self.capture_dir / f"{prefix}_thermal.png"
        if not cv2.imwrite(str(rgb_path), annotated_rgb):
            raise OSError(f"Could not save fire RGB capture: {rgb_path}")
        if not cv2.imwrite(
            str(thermal_path), cv2.cvtColor(thermal_rgb, cv2.COLOR_RGB2BGR)
        ):
            raise OSError(f"Could not save fire thermal capture: {thermal_path}")
        confidence = max(score for _, _, score in detections)
        self.get_logger().info(
            f"Saved fire detection pair {self.capture_index}: "
            f"confidence={confidence:.3f}, {rgb_path.name}, {thermal_path.name}"
        )

    @staticmethod
    def _publish_image(publisher, header, image, encoding):
        output = Image()
        output.header = header
        output.height, output.width = image.shape[:2]
        output.encoding = encoding
        output.is_bigendian = 0
        output.step = output.width * 3
        output.data = image.tobytes()
        publisher.publish(output)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--weights", required=True, type=Path, help="fire segmentation checkpoint"
    )
    parser.add_argument(
        "--person-weights", required=True, type=Path, help="person segmentation checkpoint"
    )
    parser.add_argument("--rgb-topic", default="/robot1/camera/image_raw")
    parser.add_argument(
        "--detection-topic", default="/robot1/camera/detection/image_raw"
    )
    parser.add_argument(
        "--thermal-topic", default="/robot1/camera/thermal/image_raw"
    )
    parser.add_argument(
        "--capture-dir",
        type=Path,
        help="Save an annotated RGB and thermal PNG pair for each accepted fire frame",
    )
    args, ros_args = parser.parse_known_args(argv)
    for label, weights in (("fire", args.weights), ("person", args.person_weights)):
        if not weights.is_file():
            raise SystemExit(f"{label.title()} segmentation weights not found: {weights}")

    rclpy.init(args=ros_args)
    node = ThermalCamera(
        args.weights,
        args.person_weights,
        args.rgb_topic,
        args.detection_topic,
        args.thermal_topic,
        args.capture_dir,
    )
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
