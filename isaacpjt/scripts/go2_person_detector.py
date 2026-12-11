"""Run YOLO person inference on Go2 RGB frames and publish the RViz displays."""

import argparse

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Point
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose
from visualization_msgs.msg import Marker, MarkerArray

TOPIC = "/go2/person_test"


class PersonDetector(Node):
    def __init__(self, model, confidence, show_person):
        super().__init__("go2_person_detector")
        self.model = model
        self.confidence = confidence
        self.person_class = next(index for index, name in model.names.items() if name == "person")
        self.images = self.create_publisher(Image, f"{TOPIC}/image_annotated", 1)
        self.detections = self.create_publisher(Detection2DArray, f"{TOPIC}/detections", 1)
        self.layout = self.create_publisher(
            MarkerArray, f"{TOPIC}/workspace",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.layout.publish(workspace_markers(show_person))
        self.create_subscription(
            Image, f"{TOPIC}/image_raw", self.on_image,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
        )

    def on_image(self, msg):
        if msg.encoding not in ("rgb8", "bgr8"):
            self.get_logger().error(f"Unsupported image encoding: {msg.encoding}", throttle_duration_sec=5)
            return
        raw = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
        pixels = raw[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
        frame = cv2.cvtColor(pixels, cv2.COLOR_RGB2BGR) if msg.encoding == "rgb8" else pixels.copy()
        result = self.model.predict(
            frame, device="cpu", imgsz=640, classes=[self.person_class],
            conf=self.confidence, verbose=False,
        )[0]

        detections = Detection2DArray(header=msg.header)
        for coords, score in zip(result.boxes.xyxy.tolist(), result.boxes.conf.tolist()):
            x0, y0, x1, y1 = coords
            detection = Detection2D(header=msg.header)
            detection.bbox.center.position.x = (x0 + x1) / 2
            detection.bbox.center.position.y = (y0 + y1) / 2
            detection.bbox.size_x = x1 - x0
            detection.bbox.size_y = y1 - y0
            hypothesis = ObjectHypothesisWithPose()
            hypothesis.hypothesis.class_id = "person"
            hypothesis.hypothesis.score = score
            detection.results.append(hypothesis)
            detections.detections.append(detection)

            left, top, right, bottom = map(round, coords)
            color = (70, 230, 90)
            cv2.rectangle(frame, (left, top), (right, bottom), color, 2)
            cv2.putText(frame, f"person {score:.2f}", (left, max(18, top - 6)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2, cv2.LINE_AA)

        if not detections.detections:
            cv2.putText(frame, "No person detected", (12, 26),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.65, (255, 255, 255), 2, cv2.LINE_AA)
        annotated = Image(header=msg.header, width=msg.width, height=msg.height,
                          encoding="bgr8", step=msg.width * 3, data=frame.tobytes())
        self.detections.publish(detections)
        self.images.publish(annotated)


def workspace_markers(show_person):
    markers = []

    def marker(kind, xyz, scale, color):
        item = Marker(id=len(markers), ns="fixture", type=kind, action=Marker.ADD)
        item.header.frame_id = "world"
        item.pose.position = Point(x=xyz[0], y=xyz[1], z=xyz[2])
        item.pose.orientation.w = 1.0
        item.scale.x, item.scale.y, item.scale.z = scale
        item.color.r, item.color.g, item.color.b, item.color.a = (*color, 1.0)
        markers.append(item)
        return item

    # Schematic layout of the fixed scene. Arrows show the actors' facing directions.
    actors = [(0.0, 1.0, (0.75, 0.38, 0.45), (0.25, 0.65, 1.0), "Unitree Go2")]
    if show_person:
        actors.append((3.0, -1.0, (0.35, 0.50, 1.7), (1.0, 0.62, 0.22), "Isaac Sim person"))
    for x, forward, scale, color, label in actors:
        height = scale[2]
        marker(Marker.CUBE, (x, 0.0, height / 2), scale, color)
        arrow = marker(Marker.ARROW, (0.0, 0.0, 0.0), (0.035, 0.09, 0.12), color)
        arrow.points = [Point(x=x, z=height + 0.04), Point(x=x + forward * 0.7, z=height + 0.04)]
        text = marker(Marker.TEXT_VIEW_FACING, (x, 0.0, height + 0.28),
                      (0.0, 0.0, 0.19), (1.0, 1.0, 1.0))
        text.text = label
    return MarkerArray(markers=markers)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--weights", default="yolo11n.pt")
    parser.add_argument("--confidence", type=float, default=0.35)
    parser.add_argument("--no-person", action="store_true")
    args = parser.parse_args()
    if not 0.0 < args.confidence <= 1.0:
        parser.error("--confidence must be greater than 0 and at most 1")

    from ultralytics import YOLO

    model = YOLO(args.weights)
    rclpy.init()
    try:
        node = PersonDetector(model, args.confidence, not args.no_person)
        try:
            rclpy.spin(node)
        finally:
            node.destroy_node()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
