#!/usr/bin/env python3
"""관제 ↔ test1 탐색을 잇는 어댑터 하나.

1) /robot1/navigate (NavigateToPose) 액션 서버
   - '탐색' 목표 (x < -40, config/mission_int4.yaml 의 표시용 좌표) → 자율 탐색기를 켜고 그 cmd_vel 을 통과시킨다.
     첫 번째 (-50) 는 1 m 움직이면 성공 (웹이 '탐색 중' 으로 바뀐다), 두 번째 (-51) 는 탐색기가 다 돌았다고 하면 성공.
   - 그 밖의 목표 (기지 복귀, 길 비켜서기) → robot1 의 Nav2 (/robot1/nav2_navigate) 로 넘긴다.
   - 취소 (관제가 멈춤) → 두 속도 명령을 모두 막고 정지. 다시 목표가 오면 이어서 탐색.
2) /robot1/cmd_vel 은 여기서만 나간다: 탐색 → cmd_vel_explore, 이동 → cmd_vel_nav, 멈춤 → 0
3) /detected_people 에서 새로 확정된 사람만 /victim/candidate 로 한 번씩 (임무 중일 때). 보급로봇을 사람으로 본 것은 뺀다.
   기준: 로봇과 떨어져 3번 이상 봄 + (4번 이상, 또는 신뢰도 0.6 이상이고 2.5초 지남). 사진은 신뢰도가 가장 높을 때의 YOLO 화면.
   /robot2/navigate 도 여기서 받아 Nav2 (/robot2/nav2_navigate) 로 넘긴다: 목표가 가구 틈이면 몸이 들어가는 가장 가까운 자리로 바꾼다.
4) /map → /map_web (1 Hz, Nav2 · 관제용), /map_ui (5초, 웹용). /explorer_path → /robot1/plan (웹 경로 표시)
"""
import argparse, json, math, os, threading, time
from collections import deque
import cv2, numpy as np, rclpy
from action_msgs.msg import GoalStatus
from clean_map import clean
from ares_interfaces.msg import VictimCandidate
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data as Q
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, String

BOX = list(map(float, os.environ.get("INT4_BOUNDS", "-11.5,9.0,-2.2,9.5").split(",")))
LATCH = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
ap = argparse.ArgumentParser(); ap.add_argument("--min-conf", type=float, default=0.6); ap.add_argument("--min-hits", type=int, default=4); ap.add_argument("--merge", type=float, default=2.0)
ap.add_argument("--robot-radius", type=float, default=1.0, help="보급로봇 둘레 이 안에서 본 사람은 세지 않는다"); ap.add_argument("--map-hz", type=float, default=1.0); ap.add_argument("--stuck", type=float, default=10.0); ap.add_argument("--home", type=float, nargs=2, default=[3.4, 1.25], help="robot1 기지"); A, ros = ap.parse_known_args()


class Bridge(Node):
    def __init__(self):
        super().__init__("mission_bridge"); cb = ReentrantCallbackGroup(); self.lock = threading.Lock()
        self.mode = "stop"; self.me = None; self.xy = None; self.explored = False; self.state = ""; self.sent = []; self.seen = {}; self.photo = None; self.map = None; self.zero = 0; self.trail2 = deque(maxlen=400); self.grid = None; self.plan2 = []; self.esc = 0.0; self.moves = 0; self.still = None; self.yaw = 0.0
        self.cmd = self.create_publisher(Twist, "/robot1/cmd_vel", 1); self.en = self.create_publisher(Bool, "/robot1/explore_enable", LATCH); self.cand = self.create_publisher(VictimCandidate, "/victim/candidate", 10)
        self.mapp = self.create_publisher(OccupancyGrid, "/map_web", LATCH); self.uip = self.create_publisher(OccupancyGrid, "/map_ui", LATCH); self.ui = None; self.planp = self.create_publisher(Path, "/robot1/plan", 2); self.nav = ActionClient(self, NavigateToPose, "/robot1/nav2_navigate", callback_group=cb)
        sub = lambda t, n, f, q=10: self.create_subscription(t, n, f, q, callback_group=cb)  # noqa: E731
        sub(Twist, "/robot1/cmd_vel_explore", lambda m: self.mode == "explore" and not self.esc and self.cmd.publish(m)); sub(Twist, "/robot1/cmd_vel_nav", lambda m: self.mode == "nav" and not self.esc and self.cmd.publish(m))
        sub(Odometry, "/robot1/odom", self.on_odom1, Q); sub(Bool, "/planner/explore_done", lambda m: setattr(self, "explored", m.data), LATCH)
        sub(Odometry, "/robot2/odom", lambda m: self.trail2.append((time.time(), m.pose.pose.position.x, m.pose.pose.position.y)), Q)
        sub(Path, "/robot2/plan", lambda m: setattr(self, "plan2", [(p.pose.position.x, p.pose.position.y) for p in m.poses]))
        sub(String, "/mission/state", self.on_state); sub(String, "/detected_people", self.on_people, LATCH); sub(Image, "/go2/person_detector/image_annotated", lambda m: setattr(self, "photo", m), 1)
        sub(OccupancyGrid, "/map", lambda m: setattr(self, "map", m), LATCH); sub(Path, "/explorer_path", lambda m: self.mode == "explore" and self.planp.publish(m), LATCH)
        self.create_timer(1 / A.map_hz, self.relay_map, callback_group=cb); self.create_timer(0.1, self.tick, callback_group=cb); self.create_timer(0.5, self.send_people, callback_group=cb)
        ActionServer(self, NavigateToPose, "/robot1/navigate", execute_callback=self.execute, cancel_callback=lambda _h: CancelResponse.ACCEPT, callback_group=cb); self.set_mode("stop")
        self.nav2 = ActionClient(self, NavigateToPose, "/robot2/nav2_navigate", callback_group=cb); self.cur2 = None
        ActionServer(self, NavigateToPose, "/robot2/navigate", execute_callback=self.execute2, cancel_callback=lambda _h: CancelResponse.ACCEPT, callback_group=cb)

    def set_mode(self, m):
        self.mode = m; self.zero = 0; self.esc = 0.0; self.still = None; self.en.publish(Bool(data=m == "explore"))
        if m == "stop": self.cmd.publish(Twist())

    def tick(self):
        if self.mode == "stop" and self.zero < 10: self.zero += 1; self.cmd.publish(Twist())       # 멈춘 뒤 1 초 동안 0 을 확실히

        if self.mode != "stop" and self.xy: self.unstick()

    def on_odom1(self, m):
        q = m.pose.pose.orientation; self.xy = (m.pose.pose.position.x, m.pose.pose.position.y); self.yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))

    def unstick(self):
        """이동 중인데 A.stuck 초 동안 0.25 m 안에 머물고 돌지도 못하면 잔해에 걸린 것 → 2.5 초 동안 뒤 · 왼뒤 · 오른뒤 · 앞으로 번갈아 힘껏 뺀다"""
        t = self.get_clock().now().nanoseconds / 1e9
        if self.esc:
            if t < self.esc: v = Twist(); v.linear.x, v.linear.y = ((-0.8, 0.0), (-0.6, 0.6), (-0.6, -0.6), (0.8, 0.0))[self.moves % 4]; self.cmd.publish(v); return
            self.esc = 0.0; self.moves += 1; self.still = None; self.cmd.publish(Twist())
        if self.still is None or math.dist(self.xy, self.still[1]) > 0.25: self.still = (t, self.xy, self.yaw); return
        turned = abs(math.atan2(math.sin(self.yaw - self.still[2]), math.cos(self.yaw - self.still[2])))
        if turned > 0.6: self.still = (t, self.still[1], self.yaw); return
        if t - self.still[0] > A.stuck: self.esc = t + 2.5; self.get_logger().warn(f"정찰로봇이 ({self.xy[0]:.1f}, {self.xy[1]:.1f}) 에서 {A.stuck:.0f}초 못 움직임 → 몸 빼기 {self.moves % 4 + 1}")

    def relay_map(self):
        if self.map is not None:
            m, self.map = clean(self.map), None; self.grid = m; self.mapp.publish(m); a = np.array(m.data, np.int8) >= 0; t = time.time()
            # 웹용 (/map_ui): 5초에 한 번, 본 넓이가 1 m2 넘게 바뀌었을 때만 (웹이 받을 때마다 이벤트 한 줄을 남긴다). 웹은 map_load_time 이 같으면 같은 지도로 보고 다시 그리지 않는다
            if self.ui is None or (t - self.ui[0] > 5 and (a.size != self.ui[1].size or np.count_nonzero(a != self.ui[1]) * m.info.resolution ** 2 > 1)): self.ui = (t, a); m.info.map_load_time = self.get_clock().now().to_msg(); self.uip.publish(m)

    def execute(self, h):
        me = object(); self.me = me; p = h.request.pose.pose.position; res = NavigateToPose.Result(); alive = lambda: self.me is me and not h.is_cancel_requested  # noqa: E731
        explore = p.x < -40; self.get_logger().info(f"목표 ({p.x:.1f}, {p.y:.1f}) → " + ("자율 탐색" if explore else "Nav2")); ok = False
        if explore:
            start = self.xy; self.set_mode("explore")
            while alive() and rclpy.ok():
                time.sleep(0.1)
                if p.x > -50.5: ok = bool(start and self.xy and math.dist(start, self.xy) > 1.0)
                else: ok = self.explored
                if ok: break
        else:
            if self.xy and math.dist(self.xy, (p.x, p.y)) < 1.2 and math.dist((p.x, p.y), A.home) > 0.4:      # 관제의 '비켜서기': 좁은 통로에서는 비켜선 자리도 보급로봇 길 위일 때가 있다
                s = self.aside()
                if s: self.get_logger().info(f"비켜설 자리를 보급로봇 길 밖으로: ({p.x:.1f}, {p.y:.1f}) → ({s[0]:.1f}, {s[1]:.1f})"); p.x, p.y = s
            self.set_mode("nav")
            ok = self.forward(self.nav, h, alive)
        if self.me is me and not (explore and ok and p.x > -50.5): self.set_mode("stop")          # 첫 탐색 목표는 바로 다음 목표로 이어진다
        if ok: h.succeed()
        elif h.is_cancel_requested: h.canceled()
        else: h.abort()
        return res

    def forward(self, client, h, alive):
        """Nav2 로 넘기고 끝날 때까지 기다린다. 성공하면 True"""
        if not client.wait_for_server(timeout_sec=5.0): return False
        f = client.send_goal_async(h.request)
        while not f.done(): time.sleep(0.02)
        g = f.result()
        if not g.accepted: return False
        r = g.get_result_async()
        while alive() and not r.done() and rclpy.ok(): time.sleep(0.05)
        if r.done(): return r.result().status == GoalStatus.STATUS_SUCCEEDED
        g.cancel_goal_async(); return False

    def execute2(self, h):
        me = object(); self.cur2 = me; p = h.request.pose.pose.position; s = self.fit(p.x, p.y); res = NavigateToPose.Result()
        if s:
            v = min((math.dist(q, (p.x, p.y)), math.dist(q, s)) for _i, q in self.sent)[1] if self.sent else 0; self.get_logger().info(f"보급로봇 목표 ({p.x:.1f}, {p.y:.1f}) 는 몸이 안 들어가는 틈 → ({s[0]:.1f}, {s[1]:.1f}), 요구조자까지 {v:.1f} m"); p.x, p.y = s
        ok = self.forward(self.nav2, h, lambda: self.cur2 is me and not h.is_cancel_requested)
        h.succeed() if ok else h.canceled() if h.is_cancel_requested else h.abort(); return res

    def fit(self, x, y, need=0.45):
        """(x, y) 둘레 need [m] 가 비어 있지 않으면, 보급로봇이 갈 수 있는 곳 가운데 가장 가까운 넉넉한 자리 (2.5 m 안). 그대로 괜찮으면 None"""
        g = self.grid
        if g is None or not self.trail2: return None
        i = g.info; k = 2; res = i.resolution * k; a = np.array(g.data, np.int8).reshape(i.height, i.width); ok = cv2.distanceTransform(((a >= 0) & (a < 90)).astype(np.uint8), cv2.DIST_L2, 5)[::k, ::k] * i.resolution
        cell = lambda px, py: (int((py - i.origin.position.y) / res), int((px - i.origin.position.x) / res)); go = (ok > 0.33).astype(np.uint8); _n, L = cv2.connectedComponents(go, connectivity=4); s = cell(*self.trail2[-1][1:]); box = L[max(0, s[0]-4):s[0]+5, max(0, s[1]-4):s[1]+5]; ids = box[box > 0]
        if not len(ids): return None
        mine = L == np.bincount(ids).argmax(); t = cell(x, y)
        if 0 <= t[0] < ok.shape[0] and 0 <= t[1] < ok.shape[1] and mine[t] and ok[t] >= need: return None
        yy, xx = np.mgrid[:ok.shape[0], :ok.shape[1]]; X, Y = i.origin.position.x + xx * res, i.origin.position.y + yy * res; d = np.hypot(X - x, Y - y); d[~mine | (ok < need)] = 99; m = np.unravel_index(d.argmin(), d.shape)
        return (float(X[m]), float(Y[m])) if d[m] < 2.5 else None

    def aside(self):
        """보급로봇이 갈 길에서 1 m 넘게 떨어진 가장 가까운 자리 (보급로봇을 지나치지 않고 갈 수 있는 곳만)"""
        g, T = self.grid, self.trail2
        if g is None or not T or not self.plan2: return None
        i = g.info; k = 2; res = i.resolution * k; a = np.array(g.data, np.int8).reshape(i.height, i.width); ok = cv2.distanceTransform((a == 0).astype(np.uint8), cv2.DIST_L2, 5)[::k, ::k] * i.resolution
        yy, xx = np.mgrid[:ok.shape[0], :ok.shape[1]]; X, Y = i.origin.position.x + xx * res, i.origin.position.y + yy * res; r2 = T[-1][1:]
        way = np.ones(ok.shape, np.uint8); c = [(int((x - i.origin.position.x) / res), int((y - i.origin.position.y) / res)) for x, y in [r2] + self.plan2]; cv2.polylines(way, [np.array(c, np.int32)], False, 0); off = cv2.distanceTransform(way, cv2.DIST_L2, 5) * res
        go = (ok > 0.33) & (np.hypot(X - r2[0], Y - r2[1]) > 0.7); s = (int((self.xy[1] - i.origin.position.y) / res), int((self.xy[0] - i.origin.position.x) / res)); seen = np.zeros_like(go); q = deque([s]); seen[s] = True
        while q:
            u, v = q.popleft()
            if ok[u, v] > 0.4 and off[u, v] > 1.0: return float(X[u, v]), float(Y[u, v])
            for d, e in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                n, o = u + d, v + e
                if 0 <= n < go.shape[0] and 0 <= o < go.shape[1] and not seen[n, o] and (go[n, o] or math.hypot(n - s[0], o - s[1]) * res < 0.4): seen[n, o] = True; q.append((n, o))
        return None

    def on_state(self, m):
        if m.data in ("IDLE", "INITIALIZING"): self.sent.clear(); self.explored = False
        self.state = m.data

    def on_people(self, m):
        """사람마다: 처음 본 시각, 마지막 값, 보급로봇과 떨어져 있을 때 본 횟수, 가장 잘 보인 사진 (YOLO 가 로봇을 사람으로 보는 일이 있다)"""
        t = time.time()
        for p in json.loads(m.data):
            e = self.seen.setdefault(p["id"], dict(t=t, p=None, good=0, photo=None, conf=0.0)); old = e["p"]; new = p["hits"] - (old["hits"] if old else 0); e["p"] = p
            if new > 0:
                near = any(math.dist((p["map_x"], p["map_y"]), q[1:]) < A.robot_radius for q in self.trail2 if t - q[0] < 4.0)
                if not near: e["good"] += new
                if p["confidence"] > e["conf"] or e["photo"] is None: e["conf"], e["photo"] = p["confidence"], self.photo

    def send_people(self):
        if self.state in ("", "IDLE", "INITIALIZING", "DONE", "ERROR", "RETURNING"): return
        for pid, e in list(self.seen.items()):
            p = e["p"]; x, y, c = p["map_x"], p["map_y"], p["confidence"]
            if not (BOX[0] - 0.4 < x < BOX[1] + 0.8 and BOX[2] - 0.3 < y < BOX[3] + 0.8): continue          # 건물 밖 (깊이가 사람을 지나 벽 너머로 잡힌 것)
            if e["good"] < 3 or (e["good"] < A.min_hits and (c < A.min_conf or time.time() - e["t"] < 2.5)) or any(pid == i or math.dist((x, y), q) < A.merge for i, q in self.sent): continue
            m = VictimCandidate(); m.id = int(pid); m.pose.header.frame_id = "map"; m.pose.header.stamp = self.get_clock().now().to_msg(); m.pose.pose.position.x = x; m.pose.pose.position.y = y; m.pose.pose.orientation.w = 1.0
            m.confidence = float(c); m.source = "rgb+depth"; ph = e["photo"]
            if ph is not None:
                ok, j = cv2.imencode(".jpg", np.frombuffer(ph.data, np.uint8).reshape(ph.height, ph.width, 3), [cv2.IMWRITE_JPEG_QUALITY, 80]); m.snapshot.format = "jpeg"; m.snapshot.data = j.tobytes()
            self.sent.append((pid, (x, y))); self.cand.publish(m); self.get_logger().info(f"후보 {pid} ({x:.2f}, {y:.2f}) 신뢰도 {c:.2f} 본 횟수 {p['hits']}")


rclpy.init(args=ros); n = Bridge(); ex = MultiThreadedExecutor(12); ex.add_node(n)
try: ex.spin()
except KeyboardInterrupt: pass
