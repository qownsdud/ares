#!/usr/bin/env python3
"""[초안] 사람 상자 (픽셀) + 라이다 거리 → 요구조자 후보 /victim/candidate (ares_interfaces/VictimCandidate, map 좌표).

비전 PC 가 좌표를 직접 보내면 이 노드는 쓰지 않는다.
  입력  /<ns>/person/detections (vision_msgs/Detection2DArray) · /<ns>/camera/camera_info · /<ns>/scan_obstacles · TF (map → 카메라 · 라이다)
        /<ns>/person/image_annotated  후보 사진용 (보낼 때 한 장)
        /mission/state                임무 중일 때만 보낸다 (--always 면 늘 보냄). 새 임무가 시작되면 기억을 지운다
  출력  /victim/candidate  같은 사람 (--merge 거리 안) 은 한 번만, 한 번 보낸 사람은 다시 보내지 않는다

판단 (기본): 여러 번 잡힘 → 정찰 로봇을 멈춤 (/mission/robot1/stop) → 앞이 비어 있으면 2 m 앞까지 다가감 (/<ns>/navigate)
  → 서서 LOOK 초 동안 봄 → 화면의 60% 이상에서 같은 자리에 잡히고 신뢰도 가운데값이 0.65 이상이면 요구조자. 아니면 버리고 순찰을 잇는다.
  요구조자면 온 길로 AWAY m 이상 물러나 자리를 비운 뒤에 후보를 보낸다 (좁은 방에서 보급 로봇과 서로 막지 않게).
  --no-verify 면 예전처럼 여러 번 잡히기만 하면 바로 보낸다.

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
SUSPECT_S, SUSPECT_SCORE = 2.0, 0.45     # 이 시간 안에 MIN_HITS 번 잡히고 최고 신뢰도가 이 이상이면 확인하러 간다
NEAR, SETTLE, LOOK = 2.0, 1.0, 3.0       # 다가갈 거리 [m], 선 다음 흔들림이 멎기를 기다림 [s], 보는 시간 [s]
OK_RATIO, OK_SCORE = 0.6, 0.65           # 확인 기준: 잡힌 화면 비율, 신뢰도 가운데값
GO_TIMEOUT = 12.0                        # 다가가기 최대 시간 [s]
AWAY, AWAY_TIMEOUT = 3.5, 25.0           # 요구조자에게서 이만큼 떨어진 온 길 위 자리로 [m], 최대 시간 [s]
ROOMY = 0.9                              # 그 자리는 둘레 물체와 이만큼 떨어져 있어야 한다 [m]
RETRY_S, MAX_LOOKS = 20.0, 3             # 아니라고 본 자리는 이 시간 뒤에만 다시, 최대 이 횟수까지 본다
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


def judge(frames, scores):
    """frames: 본 화면 수, scores: 그 자리에 잡힌 신뢰도들 → (요구조자인가, 비율, 가운데값)"""
    ratio = len(scores) / frames if frames else 0.0
    mid = float(np.median(scores)) if scores else 0.0
    return frames >= 5 and ratio >= OK_RATIO and mid >= OK_SCORE, ratio, mid


def step_aside(trail, victim, away=AWAY, roomy=ROOMY):
    """trail: 지나온 자리 [(x, y, 둘레 여유)] 오래된 것부터 → 가장 최근의, 사람에게서 away 이상 떨어지고 넓은 자리. 없으면 None"""
    return next(((x, y) for x, y, gap in reversed(trail) if math.dist((x, y), victim) >= away and gap >= roomy), None)


def way_clear(beams, centre, dist, half=0.35):
    """카메라에서 centre 방향으로 dist 까지, 좌우 half 안에 아무것도 없는가"""
    return not any(0.0 < r * math.cos(a - centre) < dist and abs(r * math.sin(a - centre)) < half for a, r in beams)


class Tracks:
    """가까운 관측을 한 사람으로 묶는다"""

    def __init__(self, merge):
        self.merge, self.items, self.next_id = merge, [], 1

    def add(self, x, y, score, dist):
        """→ (그 사람 기록, 새로 보낼 차례인가)"""
        t = min(self.items, key=lambda t: math.dist((t["x"], t["y"]), (x, y)), default=None)
        if t is None or math.dist((t["x"], t["y"]), (x, y)) > self.merge:
            t = dict(id=0, obs=deque(maxlen=15), sent=False, first=dist, hits=0, looks=0, again=0.0, when=deque(maxlen=30))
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
    ap.add_argument("--no-verify", action="store_true", help="멈춰서 확인하지 않고 바로 보낸다")
    ap.add_argument("--truth", default="", help="정답 파일 (victims_truth.yaml): 위치 오차를 출력 · 저장. 계산에는 쓰지 않는다")
    ap.add_argument("--log", default="", help="관측 CSV 저장 파일")
    ap.add_argument("--candidate-topic", default="/victim/candidate")
    ap.add_argument("--detections-topic", default="/{ns}/person/detections")
    ap.add_argument("--annotated-topic", default="/{ns}/person/image_annotated")
    ap.add_argument("--scan-topic", default="/{ns}/scan_obstacles")
    args = ap.parse_args()

    import json

    import cv2
    import rclpy
    import tf2_ros
    import yaml
    from ares_interfaces.msg import VictimCandidate
    from nav2_msgs.action import NavigateToPose
    from rclpy.action import ActionClient
    from rclpy.parameter import Parameter
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import CameraInfo, Image, LaserScan
    from std_msgs.msg import String
    from std_srvs.srv import Trigger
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
    st = {"tracks": Tracks(args.merge), "mission": "", "task": {}}
    clock = lambda: node.get_clock().now().nanoseconds * 1e-9  # noqa: E731

    def on_state(m):
        was, st["mission"] = st["mission"], m.data
        if was in NOT_RUNNING and m.data not in NOT_RUNNING:
            st["tracks"] = Tracks(args.merge)
            node.get_logger().info("새 임무: 기억을 지움")
    node.create_subscription(String, "/mission/state", on_state, 10)
    node.create_subscription(String, "/mission/robot_status", lambda m: st.update(task=json.loads(m.data)), 10)

    def pose(frame, stamp):
        """(위치, 회전행렬) map 기준"""
        t = buf.lookup_transform("map", frame, stamp).transform
        x, y, z, w = t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w
        return (np.array([t.translation.x, t.translation.y, t.translation.z]), np.array([
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]))

    def make(ns):
        s = {"info": None, "scans": deque(maxlen=20), "img": None, "check": None, "trail": deque(maxlen=200)}
        stop, go = (node.create_client(Trigger, f"/mission/{ns}/{w}") for w in ("stop", "start"))
        nav = ActionClient(node, NavigateToPose, f"/{ns}/navigate")

        def phase(name):
            s["check"].update(phase=name, t0=clock())

        def finish(ok, text):
            """확인 끝: 맞으면 후보를 보내고, 순찰을 잇게 한다 (후보가 있으면 관제 판단이 끝날 때까지 관제가 세워 둔다)"""
            c, s["check"] = s["check"], None
            t = c["t"]
            if ok:
                send(ns, t, node.get_clock().now().to_msg(), c["img"], cv2, c["seen_at"])
                node.get_logger().info(text)
            else:
                t["looks"] += 1
                t["again"] = clock() + RETRY_S
                node.get_logger().info(f"확인 아님: ({t['x']:.2f}, {t['y']:.2f}) {text}")
            timer = node.create_timer(0.5, lambda: (timer.cancel(), go.call_async(Trigger.Request())))

        def leave(c, text):
            """요구조자 확인됨: 사진을 남기고, 자리를 비운 다음 후보를 보낸다"""
            t = c["t"]
            st["tracks"].mark(t)
            c.update(img=s["img"], seen_at=math.dist((t["x"], t["y"]), s["eye"]))
            node.get_logger().info(f"확인 요구조자: ({t['x']:.2f}, {t['y']:.2f}) {text}")
            spot = step_aside(s["trail"], (t["x"], t["y"]))
            if spot is None or c["seen_at"] >= AWAY or not nav.server_is_ready():
                return finish(True, "비켜설 자리를 찾지 않음")
            drive(c, "leave", *spot, math.atan2(spot[1] - s["eye"][1], spot[0] - s["eye"][0]),
                  lambda: finish(True, f"({spot[0]:.1f}, {spot[1]:.1f}) 쪽으로 비켜섬"))

        def approach(c):
            t, eye = c["t"], s["eye"]
            d, a = math.dist((t["x"], t["y"]), eye), math.atan2(t["y"] - eye[1], t["x"] - eye[0])
            if d < NEAR + 0.5 or not way_clear(s["beams"], a, d - NEAR) or not nav.server_is_ready():
                return phase("settle")                             # 이미 가깝거나 앞이 막힘: 선 자리에서 본다
            drive(c, "go", t["x"] - NEAR * math.cos(a), t["y"] - NEAR * math.sin(a), a, lambda: phase("settle"))

        def drive(c, name, x, y, a, then):
            """(x, y) 로 가고, 도착하든 못 가든 끝나면 then()"""
            g = NavigateToPose.Goal()
            g.pose.header.frame_id = "map"
            g.pose.pose.position.x, g.pose.pose.position.y = float(x), float(y)
            g.pose.pose.orientation.z, g.pose.pose.orientation.w = math.sin(a / 2), math.cos(a / 2)
            c.update(goal=None, then=then)
            phase(name)

            def accepted(f):
                h = c["goal"] = f.result()
                if s["check"] is not c or c["phase"] != name:      # 그 사이 시간이 넘었거나 끝났으면 바로 취소
                    return h.cancel_goal_async() if h.accepted else None
                if not h.accepted:
                    return then()
                h.get_result_async().add_done_callback(lambda _: s["check"] is c and c["phase"] == name and then())
            nav.send_goal_async(g).add_done_callback(accepted)

        def begin(t):
            c = s["check"] = dict(t=t, goal=None, frames=0, scores=[], phase="stop", t0=clock())

            def stopped(f):
                if s["check"] is not c:
                    return
                if not f.result().success:                         # 관제가 이미 세워 둔 로봇 등: 건드리지 않는다
                    s["check"], t["again"] = None, clock() + 3.0
                    return
                node.get_logger().info(f"의심 ({t['x']:.2f}, {t['y']:.2f}) 신뢰도 {t['score']:.2f} → {ns} 을 멈추고 확인")
                approach(c)
            stop.call_async(Trigger.Request()).add_done_callback(stopped)

        def tick():
            c = s["check"]
            if c is None:
                return
            if st["mission"] in NOT_RUNNING:                       # 임무가 끝남: 가던 것만 취소
                if c["goal"] is not None and c["phase"] in ("go", "leave"):
                    c["goal"].cancel_goal_async()
                s["check"] = None
                return
            dt = clock() - c["t0"]
            if c["phase"] == "stop" and dt > 5.0:
                finish(False, "멈춤 요청에 답이 없음")
            elif c["phase"] in ("go", "leave") and dt > (GO_TIMEOUT if c["phase"] == "go" else AWAY_TIMEOUT):
                if c["goal"] is not None and c["goal"].accepted:
                    c["goal"].cancel_goal_async()
                c["then"]()
            elif c["phase"] == "settle" and dt > SETTLE:
                c.update(frames=0, scores=[])
                phase("look")
            elif c["phase"] == "look" and dt > LOOK:
                ok, ratio, mid = judge(c["frames"], c["scores"])
                (leave if ok else lambda _, text: finish(False, text))(c, f"{c['frames']} 장 중 {ratio:.0%} 에서 잡힘, 신뢰도 가운데값 {mid:.2f}")

        def suspect(t):
            """지금 확인하러 갈 만한가"""
            now, task = clock(), st["task"].get(ns, {})
            recent = [q for w, q in t["when"] if now - w < SUSPECT_S]
            return (s["check"] is None and not t["sent"] and len(recent) >= MIN_HITS and max(recent) >= SUSPECT_SCORE
                    and now >= t["again"] and t["looks"] < MAX_LOOKS and task.get("task") == "EXPLORING"
                    and not (task.get("paused") or task.get("held") or task.get("yielding")))
        if not args.no_verify:
            node.create_timer(0.1, tick)

            def crumb():
                """지나온 자리 기록 (0.5 m 마다): 나중에 비켜설 자리"""
                if not s["scans"]:
                    return
                try:
                    p = pose(f"{ns}/base_link", Time())[0]
                except tf2_ros.TransformException:
                    return
                if not s["trail"] or math.dist(s["trail"][-1][:2], p[:2]) > 0.5:
                    r = np.asarray(s["scans"][-1].ranges, float)
                    r = r[np.isfinite(r) & (r > 0.05)]
                    s["trail"].append((float(p[0]), float(p[1]), float(r.min()) if len(r) else 9.0))
            node.create_timer(0.5, crumb)
        node.create_subscription(CameraInfo, f"/{ns}/camera/camera_info", lambda m: s.update(info=m), qos_profile_sensor_data)
        node.create_subscription(LaserScan, args.scan_topic.format(ns=ns), lambda m: s["scans"].append(m), qos_profile_sensor_data)
        node.create_subscription(Image, args.annotated_topic.format(ns=ns), lambda m: s.update(img=m), qos_profile_sensor_data)

        def on_det(msg):
            if s["check"] is not None and s["check"]["phase"] == "look":
                s["check"]["frames"] += 1
            if s["info"] is None or not s["scans"] or not msg.detections:
                return
            seen = []                                              # 이 화면에서 확인 중인 자리에 잡힌 신뢰도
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
            s["eye"], s["beams"] = (float(eye[0]), float(eye[1])), beams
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
                t["when"].append((clock(), score))
                if s["check"] is not None and t is s["check"]["t"]:
                    seen.append(score)
                if not args.no_verify:
                    if suspect(t):
                        begin(t)
                elif due and (args.always or st["mission"] not in NOT_RUNNING):
                    st["tracks"].mark(t)
                    send(ns, t, msg.header.stamp, s["img"], cv2, dist)
                if log:
                    log.write(f"{sec(msg.header):.2f},{ns},{score:.3f},{u:.0f},{v:.0f},{b.size_x:.0f},{b.size_y:.0f},{dist:.2f},{how},"
                              f"{x:.2f},{y:.2f},{near['id'] if near else ''},{err:.2f},{t['hits']},{t['id']}\n")
            if seen and s["check"] is not None and s["check"]["phase"] == "look":
                s["check"]["scores"].append(max(seen))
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
