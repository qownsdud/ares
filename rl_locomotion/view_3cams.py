#!/usr/bin/env python3
"""Lightweight 3-Camera Viewer for Go2 robot1 (no RViz needed).

Stacks:
  Top    : /robot1/camera/thermal/pair  (1st-Person RGB | Synthetic Thermal, 640x294)
  Bottom : /robot1/camera_3p/image_raw  (3rd-Person Chase Cam, 640x360)

Also republishes the combined image on /robot1/camera/tri_view so rqt_image_view can view it too.
Press 'q' or ESC (or close window) to exit.
"""

from __future__ import annotations

import argparse
import threading
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


def img_msg_to_bgr(msg: Image) -> np.ndarray | None:
    enc = (msg.encoding or "").lower()
    h, w = int(msg.height), int(msg.width)
    if h <= 0 or w <= 0:
        return None
    buf = np.frombuffer(msg.data, dtype=np.uint8)
    if enc in ("bgr8", "rgb8"):
        arr = buf.reshape((h, msg.step))[:, : w * 3].reshape((h, w, 3))
        return arr.copy() if enc == "bgr8" else cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)
    if enc in ("bgra8", "rgba8"):
        arr = buf.reshape((h, msg.step))[:, : w * 4].reshape((h, w, 4))
        return cv2.cvtColor(arr, cv2.COLOR_BGRA2BGR if enc == "bgra8" else cv2.COLOR_RGBA2BGR)
    return None


class TriCamViewer(Node):
    def __init__(self, pub_topic: str = "/robot1/camera/tri_view") -> None:
        super().__init__("go2_tri_cam_viewer")
        self._lock = threading.Lock()
        self._pair: np.ndarray | None = None
        self._cam3p: np.ndarray | None = None
        self._t_pair = 0.0
        self._t_3p = 0.0
        self._pub = self.create_publisher(Image, pub_topic, 2)
        self.create_subscription(Image, "/robot1/camera/thermal/pair", self._on_pair, qos_profile_sensor_data)
        self.create_subscription(Image, "/robot1/camera_3p/image_raw", self._on_3p, qos_profile_sensor_data)
        self.get_logger().info(f"[TriCam] Subscribed to /robot1/camera/thermal/pair & /robot1/camera_3p/image_raw -> {pub_topic}")

    def _on_pair(self, msg: Image) -> None:
        img = img_msg_to_bgr(msg)
        if img is not None:
            with self._lock:
                self._pair = img
                self._t_pair = time.monotonic()

    def _on_3p(self, msg: Image) -> None:
        img = img_msg_to_bgr(msg)
        if img is not None:
            with self._lock:
                self._cam3p = img
                self._t_3p = time.monotonic()

    def compose(self) -> np.ndarray | None:
        with self._lock:
            pair = None if self._pair is None else self._pair.copy()
            c3p = None if self._cam3p is None else self._cam3p.copy()
        if pair is None and c3p is None:
            return None

        target_w = pair.shape[1] if pair is not None else c3p.shape[1]
        if pair is None:
            pair = np.full((294, target_w, 3), 24, dtype=np.uint8)
            cv2.putText(pair, "Waiting for 1st-Person RGB + Thermal...", (40, 155),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (200, 200, 200), 2, cv2.LINE_AA)
        if c3p is None:
            c3p = np.full((360, target_w, 3), 24, dtype=np.uint8)
            cv2.putText(c3p, "Waiting for 3rd-Person Chase Cam...", (60, 185),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (200, 200, 200), 2, cv2.LINE_AA)
        elif c3p.shape[1] != target_w:
            nh = max(1, int(round(c3p.shape[0] * (target_w / c3p.shape[1]))))
            c3p = cv2.resize(c3p, (target_w, nh), interpolation=cv2.INTER_AREA)

        # Matching sleek dark header bar above the 3rd-person panel
        bar = np.full((28, target_w, 3), (36, 26, 20), dtype=np.uint8)
        cv2.putText(bar, "GO2 / 3RD-PERSON CHASE CAM", (12, 20),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (235, 235, 240), 1, cv2.LINE_AA)
        out = np.vstack([pair, bar, c3p])

        msg = Image()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.height, msg.width = out.shape[:2]
        msg.encoding = "bgr8"
        msg.step = out.shape[1] * 3
        msg.data = out.tobytes()
        self._pub.publish(msg)
        return out


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--scale", type=float, default=1.25, help="Display window scale (default 1.25 -> 800x852)")
    ap.add_argument("--no-window", action="store_true", help="Only publish /robot1/camera/tri_view without OpenCV window")
    args, ros_args = ap.parse_known_args()

    rclpy.init(args=ros_args)
    node = TriCamViewer()
    win_name = "GO2 Tri-View: 1st-Person RGB + Thermal + 3rd-Person"
    if not args.no_window:
        cv2.namedWindow(win_name, cv2.WINDOW_NORMAL)

    resized_once = False
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.03)
            frame = node.compose()
            if not args.no_window:
                if frame is not None:
                    if not resized_once:
                        h, w = frame.shape[:2]
                        cv2.resizeWindow(win_name, int(w * args.scale), int(h * args.scale))
                        resized_once = True
                    cv2.imshow(win_name, frame)
                k = cv2.waitKey(15) & 0xFF
                if k in (27, ord("q")):
                    break
                if resized_once and cv2.getWindowProperty(win_name, cv2.WND_PROP_VISIBLE) < 1:
                    break
    finally:
        if not args.no_window:
            cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
