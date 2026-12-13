#!/usr/bin/env python3
"""YOLO Person Detector + 3D Depth Localization -> Permanent Map Pins on 2D /map.

Runs in its own isolated OS process (using the go2-person venv with ultralytics):
- Subscribes to /go2/camera/image_raw (RGB), /go2/camera/depth/image_raw (Depth),
  /go2/camera/camera_info (intrinsics), and /tf (map -> FrontCamera).
- Uses YOLO (yolo11n.pt) to detect people on live RGB frames (~3.5 Hz, CPU).
- Projects each detected person's torso Depth into exact 2D `map` coordinates (px, py)
  using TF(map -> FrontCamera) at the exact message timestamp.
- Clusters & confirms unique survivors (hits >= 2 within 1.6m radius) and publishes:
    1) /person_markers                (MarkerArray on /map: glowing pin + label "PERSON #1 (x, y)")
    2) /go2/person_detector/image_annotated (Image: live RGB with YOLO bbox + map coordinates)
    3) /detected_people               (String JSON: consumed by mapper for map PNG overlay)
    4) ares_maps/detected_people.json (saved to disk automatically)
"""

import argparse
import json
import math
import sys
import threading
from pathlib import Path

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Point
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

SCRIPT_DIR = Path(__file__).resolve().parent
PROJECT_ROOT = SCRIPT_DIR.parent.parent


class HospitalPersonMapper(Node):
    def __init__(
        self,
        model,
        confidence: float = 0.35,
        rgb_topic: str = "/go2/camera/image_raw",
        depth_topic: str = "/go2/camera/depth/image_raw",
        camera_info_topic: str = "/go2/camera/camera_info",
        map_frame: str = "map",
        min_confirm_hits: int = 2,
        merge_radius_m: float = 1.6,
        max_hz: float = 3.5,
        imgsz: int = 640,
    ) -> None:
        super().__init__("go2_hospital_person_mapper")
        self._model = model
        self._confidence = float(confidence)
        self._map_frame = map_frame
        self._min_confirm_hits = max(1, int(min_confirm_hits))
        self._merge_radius_m = float(merge_radius_m)
        self._min_period_s = 1.0 / max(0.5, float(max_hz))
        self._imgsz = max(32, int(imgsz))
        self._person_class = next(
            idx for idx, name in model.names.items() if str(name).lower() == "person"
        )

        self._lock = threading.Lock()
        self._cam_info: tuple[float, float, float, float, str] | None = None
        self._latest_depth: np.ndarray | None = None
        self._last_infer_sim: float = -10.0

        # Tracked people: list of dicts {id, x, y, max_conf, hits, confirmed}
        self._people: list[dict] = []
        self._next_id: int = 1

        self._tf_buffer = Buffer(cache_time=Duration(seconds=30.0))
        self._tf_listener = TransformListener(self._tf_buffer, self)

        self._rgb_cb_group = MutuallyExclusiveCallbackGroup()
        self._aux_cb_group = MutuallyExclusiveCallbackGroup()

        tl_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._img_pub = self.create_publisher(Image, "/go2/person_detector/image_annotated", 1)
        self._marker_pub = self.create_publisher(MarkerArray, "/person_markers", tl_qos)
        self._people_pub = self.create_publisher(String, "/detected_people", tl_qos)

        self.create_subscription(
            CameraInfo,
            camera_info_topic,
            self._on_camera_info,
            qos_profile_sensor_data,
            callback_group=self._aux_cb_group,
        )
        self.create_subscription(
            Image,
            depth_topic,
            self._on_depth,
            qos_profile_sensor_data,
            callback_group=self._aux_cb_group,
        )
        self.create_subscription(
            Image,
            rgb_topic,
            self._on_rgb,
            qos_profile_sensor_data,
            callback_group=self._rgb_cb_group,
        )

        self.get_logger().info(
            f"[YOLO-PERSON] MultiThreaded YOLO+Depth Survivor Mapper ready! "
            f"rgb={rgb_topic} depth={depth_topic} conf>={self._confidence:.2f}"
        )

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _lookup_tf_at(self, target: str, source: str, stamp_msg):
        try:
            t_req = Time.from_msg(stamp_msg)
            if t_req.nanoseconds > 0:
                return self._tf_buffer.lookup_transform(target, source, t_req)
        except TransformException:
            pass
        try:
            return self._tf_buffer.lookup_transform(target, source, Time())
        except TransformException:
            return None

    def _on_camera_info(self, msg: CameraInfo) -> None:
        fx, fy, cx, cy = float(msg.k[0]), float(msg.k[4]), float(msg.k[2]), float(msg.k[5])
        if fx > 1.0 and fy > 1.0:
            frame = msg.header.frame_id or "FrontCamera"
            with self._lock:
                self._cam_info = (fx, fy, cx, cy, frame)

    def _on_depth(self, msg: Image) -> None:
        if msg.height < 10 or msg.width < 10 or msg.encoding != "32FC1":
            return
        dtype = np.dtype(">f4" if msg.is_bigendian else "<f4")
        row_elems = msg.step // 4
        buf = np.frombuffer(msg.data, dtype=dtype)
        if buf.size < msg.height * row_elems:
            return
        d = buf[: msg.height * row_elems].reshape(msg.height, row_elems)[:, : msg.width].copy()
        with self._lock:
            self._latest_depth = d

    @staticmethod
    def _quat_to_rot(qx: float, qy: float, qz: float, qw: float) -> np.ndarray:
        return np.array(
            [
                [1.0 - 2.0 * (qy * qy + qz * qz), 2.0 * (qx * qy - qz * qw), 2.0 * (qx * qz + qy * qw)],
                [2.0 * (qx * qy + qz * qw), 1.0 - 2.0 * (qx * qx + qz * qz), 2.0 * (qy * qz - qx * qw)],
                [2.0 * (qx * qz - qy * qw), 2.0 * (qy * qz + qx * qw), 1.0 - 2.0 * (qx * qx + qy * qy)],
            ],
            dtype=np.float32,
        )

    def _register_person(self, px: float, py: float, conf: float) -> tuple[int, bool, float, float]:
        """Cluster near existing person or create new entry. Returns (id, confirmed, avg_x, avg_y)."""
        for entry in self._people:
            if math.hypot(px - entry["x"], py - entry["y"]) <= self._merge_radius_m:
                hits = entry["hits"] + 1
                # Smooth running average (caps weight so position stays responsive yet rock-solid)
                w = 1.0 / min(hits, 8)
                entry["x"] = (1.0 - w) * entry["x"] + w * px
                entry["y"] = (1.0 - w) * entry["y"] + w * py
                entry["hits"] = hits
                entry["max_conf"] = max(entry["max_conf"], conf)
                newly_confirmed = (not entry["confirmed"]) and (hits >= self._min_confirm_hits)
                if newly_confirmed:
                    entry["confirmed"] = True
                    self.get_logger().info(
                        f"[SURVIVOR CONFIRMED #{entry['id']}] map=({entry['x']:.2f}, {entry['y']:.2f}) "
                        f"conf={entry['max_conf']:.2f} (hits={hits}) -> pinned on /map!"
                    )
                return entry["id"], entry["confirmed"], entry["x"], entry["y"]

        pid = self._next_id
        self._next_id += 1
        confirmed = self._min_confirm_hits <= 1
        entry = {
            "id": pid,
            "x": float(px),
            "y": float(py),
            "max_conf": float(conf),
            "hits": 1,
            "confirmed": confirmed,
        }
        self._people.append(entry)
        if confirmed:
            self.get_logger().info(
                f"[SURVIVOR CONFIRMED #{pid}] map=({px:.2f}, {py:.2f}) conf={conf:.2f} -> pinned on /map!"
            )
        return pid, confirmed, px, py

    def _publish_people_outputs(self) -> None:
        confirmed = [p for p in self._people if p["confirmed"]]
        if not confirmed:
            return

        stamp = self.get_clock().now().to_msg()
        arr = MarkerArray()
        for p in confirmed:
            pid = p["id"]
            px, py = p["x"], p["y"]
            conf = p["max_conf"]

            # 1) Tall bright red-orange survivor pillar
            cyl = Marker()
            cyl.header.frame_id = self._map_frame
            cyl.header.stamp = stamp
            cyl.ns = "detected_person_body"
            cyl.id = pid * 10 + 1
            cyl.type = Marker.CYLINDER
            cyl.action = Marker.ADD
            cyl.pose.position.x = px
            cyl.pose.position.y = py
            cyl.pose.position.z = 0.75
            cyl.pose.orientation.w = 1.0
            cyl.scale.x = 0.42
            cyl.scale.y = 0.42
            cyl.scale.z = 1.50
            cyl.color.r = 1.0
            cyl.color.g = 0.15
            cyl.color.b = 0.05
            cyl.color.a = 0.92
            arr.markers.append(cyl)

            # 2) Bright yellow ground highlight ring so pin pops clearly on 2D /map
            ring = Marker()
            ring.header.frame_id = self._map_frame
            ring.header.stamp = stamp
            ring.ns = "detected_person_ring"
            ring.id = pid * 10 + 2
            ring.type = Marker.CYLINDER
            ring.action = Marker.ADD
            ring.pose.position.x = px
            ring.pose.position.y = py
            ring.pose.position.z = 0.04
            ring.pose.orientation.w = 1.0
            ring.scale.x = 0.95
            ring.scale.y = 0.95
            ring.scale.z = 0.05
            ring.color.r = 1.0
            ring.color.g = 0.85
            ring.color.b = 0.0
            ring.color.a = 0.75
            arr.markers.append(ring)

            # 3) Floating map coordinate label
            txt = Marker()
            txt.header.frame_id = self._map_frame
            txt.header.stamp = stamp
            txt.ns = "detected_person_label"
            txt.id = pid * 10 + 3
            txt.type = Marker.TEXT_VIEW_FACING
            txt.action = Marker.ADD
            txt.pose.position.x = px
            txt.pose.position.y = py
            txt.pose.position.z = 1.85
            txt.pose.orientation.w = 1.0
            txt.scale.z = 0.36
            txt.text = f"PERSON #{pid} ({px:.2f}, {py:.2f}) {int(conf * 100)}%"
            txt.color.r = 1.0
            txt.color.g = 0.95
            txt.color.b = 0.2
            txt.color.a = 1.0
            arr.markers.append(txt)

        self._marker_pub.publish(arr)

        payload = [
            {
                "id": p["id"],
                "map_x": round(p["x"], 3),
                "map_y": round(p["y"], 3),
                "confidence": round(p["max_conf"], 3),
                "hits": p["hits"],
            }
            for p in confirmed
        ]
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        self._people_pub.publish(msg)

        # Save JSON registry right next to the 2D maps
        maps_dir = PROJECT_ROOT / "ares_maps"
        maps_dir.mkdir(parents=True, exist_ok=True)
        (maps_dir / "detected_people.json").write_text(
            json.dumps(payload, indent=2, ensure_ascii=False) + "\n",
            encoding="utf-8",
        )

    def _on_rgb(self, msg: Image) -> None:
        if msg.encoding not in ("rgb8", "bgr8"):
            return

        now_sim = self._now_sec()
        if now_sim > 0.0 and (now_sim - self._last_infer_sim) < self._min_period_s:
            return
        self._last_infer_sim = now_sim

        with self._lock:
            cam_info = self._cam_info
            depth = self._latest_depth

        raw = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
        pixels = raw[:, : msg.width * 3].reshape(msg.height, msg.width, 3)
        frame = cv2.cvtColor(pixels, cv2.COLOR_RGB2BGR) if msg.encoding == "rgb8" else pixels.copy()

        result = self._model.predict(
            frame,
            device="cpu",
            imgsz=self._imgsz,
            classes=[self._person_class],
            conf=self._confidence,
            verbose=False,
        )[0]

        tf_cam = None
        if cam_info is not None:
            tf_cam = self._lookup_tf_at(self._map_frame, cam_info[4], msg.header.stamp)

        updated_map = False
        boxes = result.boxes.xyxy.tolist()
        confs = result.boxes.conf.tolist()
        for coords, score in zip(boxes, confs):
            x0, y0, x1, y1 = coords
            left, top, right, bottom = map(round, coords)
            label = f"person {score:.2f}"

            if depth is not None and cam_info is not None and tf_cam is not None:
                dh, dw = depth.shape
                sx = dw / float(msg.width)
                sy = dh / float(msg.height)
                bw = x1 - x0
                bh = y1 - y0
                # Inner torso crop avoids background wall pixels around bbox edges
                dx0 = max(0, int((x0 + 0.25 * bw) * sx))
                dx1 = min(dw, max(dx0 + 1, int((x1 - 0.25 * bw) * sx)))
                dy0 = max(0, int((y0 + 0.20 * bh) * sy))
                dy1 = min(dh, max(dy0 + 1, int((y1 - 0.30 * bh) * sy)))
                patch = depth[dy0:dy1, dx0:dx1]
                valid = patch[np.isfinite(patch) & (patch >= 0.35) & (patch <= 9.0)]
                if valid.size >= 5:
                    dist_m = float(np.percentile(valid, 25))
                    fx, fy, cx, cy, _ = cam_info
                    uc = 0.5 * (x0 + x1) * sx
                    vc = (y0 + 0.45 * bh) * sy
                    X = (uc - cx) * dist_m / fx
                    Y = (vc - cy) * dist_m / fy
                    Z = dist_m
                    tc = tf_cam.transform.translation
                    qc = tf_cam.transform.rotation
                    R = self._quat_to_rot(qc.x, qc.y, qc.z, qc.w)
                    pt_map = R @ np.array([X, Y, Z], dtype=np.float32) + np.array(
                        [tc.x, tc.y, tc.z], dtype=np.float32
                    )
                    px, py = float(pt_map[0]), float(pt_map[1])
                    pid, confirmed, ax, ay = self._register_person(px, py, float(score))
                    if confirmed:
                        updated_map = True
                        label = f"PERSON #{pid} {score:.2f} | {dist_m:.1f}m ({ax:.1f},{ay:.1f})"
                    else:
                        label = f"person? {score:.2f} | {dist_m:.1f}m"

            color = (0, 230, 255) if "PERSON #" in label else (70, 230, 90)
            cv2.rectangle(frame, (left, top), (right, bottom), color, 2)
            cv2.putText(
                frame,
                label,
                (max(4, left), max(18, top - 6)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.48,
                color,
                2,
                cv2.LINE_AA,
            )

        n_confirmed = sum(1 for p in self._people if p["confirmed"])
        hud = f"YOLO Survivors Found: {n_confirmed}"
        cv2.putText(frame, hud, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 2, cv2.LINE_AA)

        annotated = Image(
            header=msg.header,
            width=msg.width,
            height=msg.height,
            encoding="bgr8",
            step=msg.width * 3,
            data=frame.tobytes(),
        )
        self._img_pub.publish(annotated)

        if updated_map:
            self._publish_people_outputs()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--weights", default=str(PROJECT_ROOT / "yolo11n.pt"))
    parser.add_argument("--confidence", type=float, default=0.35)
    parser.add_argument("--rgb-topic", default="/go2/camera/image_raw")
    parser.add_argument("--depth-topic", default="/go2/camera/depth/image_raw")
    parser.add_argument("--camera-info-topic", default="/go2/camera/camera_info")
    parser.add_argument("--min-hits", type=int, default=2)
    parser.add_argument("--max-hz", type=float, default=3.5)
    parser.add_argument("--imgsz", type=int, default=640)
    args, ros_args = parser.parse_known_args()
    if args.imgsz < 32:
        parser.error("--imgsz must be at least 32")

    from ultralytics import YOLO

    model = YOLO(args.weights)
    rclpy.init(args=ros_args)
    node = HospitalPersonMapper(
        model=model,
        confidence=args.confidence,
        rgb_topic=args.rgb_topic,
        depth_topic=args.depth_topic,
        camera_info_topic=args.camera_info_topic,
        min_confirm_hits=args.min_hits,
        max_hz=args.max_hz,
        imgsz=args.imgsz,
    )
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node._publish_people_outputs()
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
