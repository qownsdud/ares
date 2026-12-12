#!/usr/bin/env python3
"""[초안] 로봇 여러 대의 앞 카메라에서 사람을 찾는다 (YOLO, CPU).

origin/test1 (90ed5e2) 의 isaacpjt/scripts/go2_person_detector.py 를 복사해 로봇 N 대용으로 바꾼 것. 원본은 그대로 둔다.
  입력  /<ns>/camera/image_raw           sensor_msgs/Image (rgb8 · bgr8)
  출력  /<ns>/person/detections          vision_msgs/Detection2DArray (header = 영상의 것, 픽셀 좌표)
        /<ns>/person/image_annotated     sensor_msgs/Image bgr8 (구독자가 있을 때만)

원본과 다른 점
  - 화면을 밝게 (감마) 해서 본다: 병원 화재 장면이 어둡다.
  - --rotate: 좌우 90도로 돌린 화면도 본다. 누운 사람은 잘 잡지만, 첫 통합 주행에서 잔해를 사람으로 잘못 잡았다 → 기본 끔.
  - torch 스레드 수를 제한한다 (기본 2): Isaac 의 CPU 를 빼앗지 않게.

실행 (ultralytics 는 ~/yolo_venv 에만 있다):
    source /opt/ros/jazzy/setup.bash && ~/yolo_venv/bin/python isaacpjt/scripts/person_detector_multi.py --robots robot1,robot2
"""
import argparse
import os
import time

import cv2
import numpy as np

GAMMA = (((np.arange(256) / 255.0) ** 0.5) * 255).astype(np.uint8)


def unrotate(box, turn, w, h):
    """돌린 화면의 상자 → 원래 화면 (w, h). turn: 0 그대로, 1 시계 90도로 돌린 것, 2 반시계 90도로 돌린 것"""
    x0, y0, x1, y1 = box
    if turn == 1:                                   # 시계: (x, y) → (h - y, x)
        return [y0, h - x1, y1, h - x0]
    if turn == 2:                                   # 반시계: (x, y) → (y, w - x)
        return [w - y1, x0, w - y0, x1]
    return [x0, y0, x1, y1]


def iou(a, b):
    iw, ih = min(a[2], b[2]) - max(a[0], b[0]), min(a[3], b[3]) - max(a[1], b[1])
    if iw <= 0 or ih <= 0:
        return 0.0
    area = lambda c: (c[2] - c[0]) * (c[3] - c[1])  # noqa: E731
    return iw * ih / min(area(a), area(b))          # 작은 쪽 기준: 한 사람의 일부만 잡은 상자도 합친다


def merge(found, limit=0.5):
    """[(상자, 점수)] 에서 겹치는 것은 점수 높은 것만"""
    out = []
    for box, score in sorted(found, key=lambda f: -f[1]):
        if all(iou(box, b) < limit for b, _ in out):
            out.append((box, score))
    return out


def detect(model, frame, confidence, rotate=False):
    """bgr 화면 → [([x0, y0, x1, y1], 점수)]"""
    h, w = frame.shape[:2]
    bright = cv2.LUT(frame, GAMMA)
    views = [bright] + ([cv2.rotate(bright, cv2.ROTATE_90_CLOCKWISE), cv2.rotate(bright, cv2.ROTATE_90_COUNTERCLOCKWISE)] if rotate else [])
    found = []
    for turn, view in enumerate(views):
        r = model.predict(view, device="cpu", imgsz=640, classes=[0], conf=confidence, verbose=False)[0]
        for box, score in zip(r.boxes.xyxy.tolist(), r.boxes.conf.tolist()):
            b = unrotate(box, turn, w, h)
            if turn == 0 or b[2] - b[0] > b[3] - b[1]:
                found.append((b, float(score)))
    return merge(found)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--robots", default="robot1,robot2")
    ap.add_argument("--weights", default="~/yolo_venv/weights/yolo11n.pt")
    ap.add_argument("--confidence", type=float, default=0.35)
    ap.add_argument("--threads", type=int, default=2, help="torch CPU 스레드 수")
    ap.add_argument("--rotate", action="store_true", help="90도 돌린 화면도 본다 (누운 사람용, 잘못 잡는 것이 늘어난다)")
    ap.add_argument("--image-topic", default="/{ns}/camera/image_raw")
    ap.add_argument("--detections-topic", default="/{ns}/person/detections")
    ap.add_argument("--annotated-topic", default="/{ns}/person/image_annotated")
    args = ap.parse_args()

    import rclpy
    import torch
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Image
    from ultralytics import YOLO
    from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose
    torch.set_num_threads(args.threads)
    cv2.setNumThreads(1)
    model = YOLO(os.path.expanduser(args.weights))
    detect(model, np.zeros((480, 640, 3), np.uint8), args.confidence)      # 첫 추론은 2초쯤 걸린다: 미리 한 번
    torch.set_num_threads(args.threads)                                    # ultralytics 가 첫 추론에서 바꿀 수 있다
    rclpy.init()
    node = rclpy.create_node("person_detector")
    stat = {"n": 0, "ms": 0.0, "t": time.monotonic()}

    def make(ns):
        pub = node.create_publisher(Detection2DArray, args.detections_topic.format(ns=ns), 5)
        pub_img = node.create_publisher(Image, args.annotated_topic.format(ns=ns), 1)

        def on_image(msg):
            if msg.encoding not in ("rgb8", "bgr8"):
                node.get_logger().error(f"Unsupported image encoding: {msg.encoding}", throttle_duration_sec=5)
                return
            t = time.monotonic()
            px = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
            frame = cv2.cvtColor(px, cv2.COLOR_RGB2BGR) if msg.encoding == "rgb8" else px.copy()
            found = detect(model, frame, args.confidence, args.rotate)
            out = Detection2DArray(header=msg.header)
            for (x0, y0, x1, y1), score in found:
                d = Detection2D(header=msg.header)
                d.bbox.center.position.x, d.bbox.center.position.y = (x0 + x1) / 2, (y0 + y1) / 2
                d.bbox.size_x, d.bbox.size_y = x1 - x0, y1 - y0
                h = ObjectHypothesisWithPose()
                h.hypothesis.class_id, h.hypothesis.score = "person", score
                d.results.append(h)
                out.detections.append(d)
            pub.publish(out)
            stat["n"] += 1
            stat["ms"] += (time.monotonic() - t) * 1000
            if pub_img.get_subscription_count():
                for (x0, y0, x1, y1), score in found:
                    p, q = (round(x0), round(y0)), (round(x1), round(y1))
                    cv2.rectangle(frame, p, q, (70, 230, 90), 2)
                    cv2.putText(frame, f"person {score:.2f}", (p[0], max(18, p[1] - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                                (70, 230, 90), 2, cv2.LINE_AA)
                pub_img.publish(Image(header=msg.header, width=msg.width, height=msg.height, encoding="bgr8",
                                      step=msg.width * 3, data=frame.tobytes()))

        node.create_subscription(Image, args.image_topic.format(ns=ns), on_image,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))

    robots = [r.strip() for r in args.robots.split(",") if r.strip()]
    for ns in robots:
        make(ns)

    def report():
        now = time.monotonic()
        if stat["n"]:
            node.get_logger().info(f"{stat['n'] / (now - stat['t']):.1f} 장/초, 장당 {stat['ms'] / stat['n']:.0f} ms, torch 스레드 {torch.get_num_threads()}")
        stat.update(n=0, ms=0.0, t=now)
    node.create_timer(10.0, report)
    node.get_logger().info(f"준비: {robots}, conf {args.confidence}, 돌려 보기 {'켬' if args.rotate else '끔'}, 스레드 {args.threads}")
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
