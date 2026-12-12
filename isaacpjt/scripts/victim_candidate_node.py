#!/usr/bin/env python3
"""[초안] 사람 상자 (픽셀) + 라이다 거리 → 요구조자 후보 /victim/candidate (ares_interfaces/VictimCandidate, map 좌표).

비전 PC 가 좌표를 직접 보내면 이 노드는 쓰지 않는다.
  입력  /<ns>/person/detections (vision_msgs/Detection2DArray) · /<ns>/camera/camera_info · /<ns>/scan_obstacles · TF (map → 카메라 · 라이다)
        /<ns>/person/image_annotated  후보 사진용 (보낼 때 한 장)
        /mission/state                임무 중일 때만 보낸다 (--always 면 늘 보냄). 새 임무가 시작되면 기억을 지운다
  출력  /victim/candidate  같은 사람 (--merge 거리 안) 은 한 번만, 한 번 보낸 사람은 다시 보내지 않는다

거리: 상자 가운데 방향의 라이다 거리. 상자 아래쪽 (발) 이 화면 안이면 바닥에서 계산한 거리와 크게 다를 때 발 쪽을 믿는다
(사람 앞뒤의 다른 물체를 잰 경우). 라이다는 몸 앞면을 재므로 BODY 만큼 더해 몸 가운데로 본다.
"""
import argparse
import math
import os
import time
from collections import deque

import numpy as np

BODY = 0.15              # 몸 앞면 → 몸 가운데 [m]
MIN_HITS = 3             # 이만큼 잡혀야 후보로 보낸다 (한 번 잘못 잡은 것은 버린다)
NOT_RUNNING = ("", "IDLE", "DONE", "ERROR")         # 임무 중이 아닌 상태 (관제가 후보를 받지 않는다)


def pick_range(beams, centre, half, ground=None):
    """beams: [(방위, 거리)] 카메라에서 본 것 (map), centre ± half: 상자 방위. ground: 발 위치로 계산한 거리 또는 None → (거리, 방법)"""
    near = sorted(r for a, r in beams if abs(math.remainder(a - centre, 2 * math.pi)) <= half and math.isfinite(r))
    if near:
        first = near[0]                                            # 가장 가까운 물체 덩어리 (0.4 m 안) 의 가운데 값
        lidar = float(np.median([r for r in near if r - first < 0.4]))
        if ground is None or abs(lidar - ground) < 0.35 * ground + 0.3:
            return lidar, "lidar"
        same = [r for r in near if abs(r - ground) < 0.25 * ground + 0.2]
        if same:
            return float(np.median(same)), "lidar+foot"
    return (ground, "foot") if ground is not None else (None, "none")


class Tracks:
    """가까운 관측을 한 사람으로 묶는다"""

    def __init__(self, merge):
        self.merge, self.items, self.next_id = merge, [], 1

    def add(self, x, y, score, dist):
        """→ (그 사람 기록, 새로 보낼 차례인가)"""
        t = min(self.items, key=lambda t: math.dist((t["x"], t["y"]), (x, y)), default=None)
        if t is None or math.dist((t["x"], t["y"]), (x, y)) > self.merge:
            t = dict(id=0, obs=deque(maxlen=15), sent=False, first=dist, hits=0)
            self.items.append(t)
        t["obs"].append((x, y, score))
        t["hits"] += 1
        a = np.array(t["obs"])
        t["x"], t["y"], t["score"] = float(np.median(a[:, 0])), float(np.median(a[:, 1])), float(a[:, 2].max())
        return t, not t["sent"] and t["hits"] >= MIN_HITS

    def mark(self, t):
        t["id"], t["sent"], self.next_id = self.next_id, True, self.next_id + 1


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--robots", default="robot1", help="후보를 만들 로봇 (쉼표). 기본은 정찰 로봇만")
    ap.add_argument("--merge", type=float, default=1.5, help="이 거리 안이면 같은 사람 [m]")
    ap.add_argument("--max-range", type=float, default=5.0, help="이보다 먼 것은 쓰지 않는다 [m]")
    ap.add_argument("--always", action="store_true", help="임무 중이 아니어도 보낸다 (시험용)")
    ap.add_argument("--truth", default="", help="정답 파일 (victims_truth.yaml): 위치 오차를 출력 · 저장. 계산에는 쓰지 않는다")
    ap.add_argument("--log", default="", help="관측 CSV 저장 파일")
    ap.add_argument("--candidate-topic", default="/victim/candidate")
    ap.add_argument("--detections-topic", default="/{ns}/person/detections")
    ap.add_argument("--annotated-topic", default="/{ns}/person/image_annotated")
    ap.add_argument("--scan-topic", default="/{ns}/scan_obstacles")
    args = ap.parse_args()

    import cv2
    import rclpy
    import tf2_ros
    import yaml
    from ares_interfaces.msg import VictimCandidate
    from rclpy.parameter import Parameter
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import CameraInfo, Image, LaserScan
    from std_msgs.msg import String
    from vision_msgs.msg import Detection2DArray

    people = []
    if args.truth:
        with open(os.path.expanduser(args.truth), encoding="utf-8") as f:
            people = yaml.safe_load(f)["victims"]
    log = open(os.path.expanduser(args.log), "w", encoding="utf-8", buffering=1) if args.log else None
    if log:
        log.write("t,robot,score,u,v,w,h,range,how,x,y,truth_id,err,hits,sent_id\n")
    rclpy.init()
    node = rclpy.create_node("victim_candidate", parameter_overrides=[Parameter("use_sim_time", value=True)])
    buf = tf2_ros.Buffer()
    tf2_ros.TransformListener(buf, node)
    pub = node.create_publisher(VictimCandidate, args.candidate_topic, 10)
    st = {"tracks": Tracks(args.merge), "mission": ""}

    def on_state(m):
        was, st["mission"] = st["mission"], m.data
        if was in NOT_RUNNING and m.data not in NOT_RUNNING:
            st["tracks"] = Tracks(args.merge)
            node.get_logger().info("새 임무: 기억을 지움")
    node.create_subscription(String, "/mission/state", on_state, 10)

    def pose(frame, stamp):
        """(위치, 회전행렬) map 기준"""
        t = buf.lookup_transform("map", frame, stamp).transform
        x, y, z, w = t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w
        return (np.array([t.translation.x, t.translation.y, t.translation.z]), np.array([
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]))

    def make(ns):
        s = {"info": None, "scans": deque(maxlen=20), "img": None}
        node.create_subscription(CameraInfo, f"/{ns}/camera/camera_info", lambda m: s.update(info=m), qos_profile_sensor_data)
        node.create_subscription(LaserScan, args.scan_topic.format(ns=ns), lambda m: s["scans"].append(m), qos_profile_sensor_data)
        node.create_subscription(Image, args.annotated_topic.format(ns=ns), lambda m: s.update(img=m), qos_profile_sensor_data)

        def on_det(msg):
            if s["info"] is None or not s["scans"] or not msg.detections:
                return
            sec = lambda h: h.stamp.sec + h.stamp.nanosec * 1e-9  # noqa: E731
            scan = min(s["scans"], key=lambda q: abs(sec(q.header) - sec(msg.header)))
            try:
                eye, R = pose(msg.header.frame_id, Time.from_msg(msg.header.stamp))
                lp, lR = pose(scan.header.frame_id, Time.from_msg(scan.header.stamp))
            except tf2_ros.TransformException as e:
                node.get_logger().warn(f"TF 없음: {e}", throttle_duration_sec=5)
                return
            yaw = math.atan2(lR[1, 0], lR[0, 0])                   # 라이다 레이는 항상 수평이다
            r = np.asarray(scan.ranges, float)
            a = scan.angle_min + np.arange(len(r)) * scan.angle_increment + yaw
            ok = np.isfinite(r) & (r > scan.range_min) & (r < scan.range_max)
            px, py = lp[0] + r[ok] * np.cos(a[ok]) - eye[0], lp[1] + r[ok] * np.sin(a[ok]) - eye[1]
            beams = list(zip(np.arctan2(py, px), np.hypot(px, py)))
            k = s["info"].k
            ray = lambda u, v: R @ np.array([(u - k[2]) / k[0], (v - k[5]) / k[4], 1.0])  # noqa: E731
            for d in msg.detections:
                b, score = d.bbox, d.results[0].hypothesis.score
                u, v = b.center.position.x, b.center.position.y
                c = ray(u, v)
                side = [math.atan2(*ray(u + q * b.size_x / 2, v)[1::-1]) for q in (-1, 1)]
                centre = math.atan2(c[1], c[0])
                half = max(0.03, abs(math.remainder(side[0] - side[1], 2 * math.pi)) / 2 * 0.6)
                foot, ground = v + b.size_y / 2, None
                if foot < s["info"].height - 4:
                    f = ray(u, foot)
                    if f[2] < -0.02:
                        ground = float(math.hypot(f[0], f[1]) * eye[2] / -f[2])
                dist, how = pick_range(beams, centre, half, ground)
                if dist is None or dist > args.max_range:
                    continue
                dist += BODY
                x, y = eye[0] + dist * math.cos(centre), eye[1] + dist * math.sin(centre)
                t, due = st["tracks"].add(x, y, score, dist)
                near = min(people, key=lambda p: math.dist((p["x"], p["y"]), (x, y)), default=None)
                err = math.dist((near["x"], near["y"]), (x, y)) if near else float("nan")
                if due and (args.always or st["mission"] not in NOT_RUNNING):
                    st["tracks"].mark(t)
                    send(ns, t, msg.header.stamp, s["img"], cv2, dist)
                if log:
                    log.write(f"{sec(msg.header):.2f},{ns},{score:.3f},{u:.0f},{v:.0f},{b.size_x:.0f},{b.size_y:.0f},{dist:.2f},{how},"
                              f"{x:.2f},{y:.2f},{near['id'] if near else ''},{err:.2f},{t['hits']},{t['id']}\n")
        node.create_subscription(Detection2DArray, args.detections_topic.format(ns=ns), on_det, 10)

    def send(ns, t, stamp, img, cv2, dist):
        m = VictimCandidate(id=t["id"], confidence=t["score"], source=f"rgb:{ns}")
        m.pose.header.frame_id, m.pose.header.stamp = "map", stamp
        m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.orientation.w = t["x"], t["y"], 1.0
        if img is not None:
            a = np.frombuffer(img.data, np.uint8).reshape(img.height, img.width, 3)
            m.snapshot.header, m.snapshot.format = img.header, "jpeg"
            m.snapshot.data = cv2.imencode(".jpg", a, [cv2.IMWRITE_JPEG_QUALITY, 80])[1].tobytes()
        pub.publish(m)
        near = min(people, key=lambda p: math.dist((p["x"], p["y"]), (t["x"], t["y"])), default=None)
        node.get_logger().info(f"후보 {t['id']} 보냄: ({t['x']:.2f}, {t['y']:.2f}) 신뢰도 {t['score']:.2f}, 처음 본 거리 {t['first']:.1f} m, 지금 {dist:.1f} m"
                               + (f", 정답 {near['id']}번과 {math.dist((near['x'], near['y']), (t['x'], t['y'])):.2f} m 차이" if near else ""))

    for ns in [r.strip() for r in args.robots.split(",") if r.strip()]:
        make(ns)
    node.get_logger().info(f"준비: {args.robots} → {args.candidate_topic} ({time.strftime('%H:%M:%S')})")
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
