"""Synthetic Go2 thermal camera from class masks and synchronized depth."""

import argparse
import os
import time
from collections import deque
from pathlib import Path

import cv2
import numpy as np
import rclpy
import torch
from cv_bridge import CvBridge, CvBridgeError
from pose_thermal import locate_all, poses_for_actors
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, PointCloud2
from thermal_display import FireProjection, compose, pair, project_fire, project_people
from ultralytics import YOLO

BASE = Path(__file__).resolve().parents[1]
DEFAULT_MODEL = BASE / "runs/go2_thermal/wispy_curriculum_100ep/weights/best.pt"
PERSON = BASE / "runs/person_thermal"


def stamp(message):
    t = message.header.stamp
    return t.sec + t.nanosec * 1e-9


def nearest_frame(frames, timestamp):
    if frames:
        t, depth = min(frames, key=lambda item: abs(item[0] - timestamp))
        if abs(t - timestamp) <= 0.16:
            return depth
    return None


class Go2ThermalNode(Node):
    def __init__(self, model_path, camera, record, flow):
        super().__init__("go2_synthetic_thermal")
        self.bridge = CvBridge()
        self.depth = deque(maxlen=6)
        self.count = 0
        self.record = record
        if record:
            record.mkdir(exist_ok=True, parents=True)
        cv2.setNumThreads(1)
        self.fire = None if flow else YOLO(str(model_path))
        self.actors = deque(maxlen=6)
        self.clouds = deque(maxlen=6)
        self.intrinsics = None
        self.pose = YOLO(str(PERSON / "yolo11n-pose.pt"))
        self.seg = None if flow else YOLO(str(PERSON / "yolo11n-seg.pt"))
        for model, size in [(self.fire, 416), (self.pose, 640), (self.seg, 640)]:
            if model is None:
                continue
            model(
                np.zeros((240, 320, 3), np.uint8),
                imgsz=size,
                device="cpu",
                verbose=False,
            )
        torch.set_num_threads(2)
        base = "/go2/thermal" if camera == "/go2/camera" else camera + "/thermal"
        self.heat = self.create_publisher(Image, base + "/image_raw", 1)
        self.temp = self.create_publisher(Image, base + "/temperature", 1)
        self.pair = self.create_publisher(Image, base + "/pair", 1)
        self.web = self.create_publisher(CompressedImage, base + "/pair/compressed", 1)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        if flow:
            self.create_subscription(
                PointCloud2, camera + "/thermal/actors", self.on_actors, qos
            )
            self.create_subscription(
                PointCloud2, camera + "/thermal/emitters", self.on_cloud, qos
            )
            self.create_subscription(
                CameraInfo, camera + "/camera_info", self.on_info, qos
            )
        self.create_subscription(Image, camera + "/depth/image_raw", self.on_depth, qos)
        self.create_subscription(Image, camera + "/image_raw", self.on_image, qos)
        self.get_logger().info(f"Camera {camera} -> {base}")

    def on_actors(self, msg):
        if msg.point_step == 16 and len(msg.data) == msg.height * msg.width * 16:
            self.actors.append(
                (
                    stamp(msg),
                    np.frombuffer(msg.data, "<f4").reshape(msg.height, msg.width, 4),
                )
            )

    def on_cloud(self, msg):
        if msg.point_step == 16 and len(msg.data) == msg.height * msg.width * 16:
            self.clouds.append(
                (
                    stamp(msg),
                    np.frombuffer(msg.data, "<f4").reshape(msg.height, msg.width, 4),
                )
            )

    def on_info(self, msg):
        self.intrinsics = (msg.k[0], msg.k[4], msg.k[2], msg.k[5])

    def on_depth(self, msg):
        if msg.encoding not in ("32FC1", "16UC1"):
            return
        try:
            depth = self.bridge.imgmsg_to_cv2(msg)
        except CvBridgeError as exc:
            self.get_logger().warning(str(exc))
            return
        if msg.encoding == "16UC1":
            depth = depth.astype(np.float32) * 0.001
        self.depth.append((stamp(msg), depth))

    def send(self, publisher, data, header, encoding="bgr8"):
        image = self.bridge.cv2_to_imgmsg(data, encoding)
        image.header = header
        publisher.publish(image)

    def on_image(self, msg):
        start = time.monotonic()
        try:
            bgr = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except CvBridgeError as exc:
            self.get_logger().warning(str(exc))
            return
        depth = nearest_frame(self.depth, stamp(msg))
        if self.fire is None:
            cloud = nearest_frame(self.clouds, stamp(msg))
            fires = project_fire(cloud, self.intrinsics, depth)
        else:
            result = self.fire(
                bgr, imgsz=416, conf=0.60, classes=[0], retina_masks=True, verbose=False
            )[0]
            fires = (
                []
                if result.masks is None
                else [
                    FireProjection(m.astype(bool), None)
                    for m in result.masks.data.cpu().numpy()
                    if m.sum() >= 20
                ]
            )
        if self.fire is None:
            actors = project_people(
                nearest_frame(self.actors, stamp(msg)), self.intrinsics, depth
            )
            people = poses_for_actors(bgr, actors, self.pose)
        else:
            people = locate_all(bgr, self.pose, self.seg)
        heat, temp, human, fire = compose(bgr.shape[:2], depth, fires, people)
        view = pair(bgr, heat, human.any(), fire.any(), depth is not None)
        self.send(self.heat, heat, msg.header)
        self.send(self.pair, view, msg.header)
        if self.temp.get_subscription_count():
            self.send(self.temp, temp, msg.header, "32FC1")
        if self.record or self.web.get_subscription_count():
            ok, encoded = cv2.imencode(".jpg", view, [cv2.IMWRITE_JPEG_QUALITY, 92])
            if ok:
                data = encoded.tobytes()
                self.web.publish(
                    CompressedImage(header=msg.header, format="jpeg", data=data)
                )
                if self.record:
                    (self.record / f"{self.count:06d}.jpg").write_bytes(data)
                    with (self.record / "frames.csv").open("a") as f:
                        f.write(
                            f"{self.count},{stamp(msg):.5f},{time.time():.5f},{int(depth is not None)},{human.sum()},{fire.sum()},{time.monotonic() - start:.4f}\n"
                        )
        if self.count % 30 == 0:
            self.get_logger().info(
                f"frame={self.count} camera={stamp(msg):.2f} depth={depth is not None} person={human.sum()} fire={fire.sum()}"
            )
        self.count += 1


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--model", type=Path, default=DEFAULT_MODEL)
    parser.add_argument("--flow", action="store_true")
    parser.add_argument("--camera", default="/go2/camera")
    parser.add_argument("--record-dir", type=Path, default=os.getenv("THERMAL_RECORD"))
    args, ros_args = parser.parse_known_args()
    rclpy.init(args=ros_args)
    node = Go2ThermalNode(
        args.model, args.camera.rstrip("/"), args.record_dir, args.flow
    )
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
