#!/usr/bin/env python3
"""관제 ↔ test1 탐색을 잇는 어댑터 하나.

1) /robot1/navigate (NavigateToPose) 액션 서버
   - '탐색' 목표 (x < -40 그리고 y < -40, config/mission_integration.yaml 의 표시용 좌표) → 자율 탐색기를 켜고 그 cmd_vel 을 통과시킨다.
     첫 번째 (-50) 는 1 m 움직이면 성공 (웹이 '탐색 중' 으로 바뀐다), 두 번째 (-51) 는 탐색기가 다 돌았다고 하면 성공.
   - 그 밖의 목표 (기지 복귀, 길 비켜서기) → robot1 의 Nav2 (/robot1/nav2_navigate) 로 넘긴다.
   - 취소 (관제가 멈춤) → 두 속도 명령을 모두 막고 정지. 다시 목표가 오면 이어서 탐색.
2) /robot1/cmd_vel 은 여기서만 나간다: 이동은 Nav2 cmd_vel_nav, 멈춤/heartbeat 누락 → 0.
   탐색은 --explore-drive dwa (run.py 기본) 면 예전 DWA 컨트롤러의 cmd_vel_explore 를 통과시키고, A.stuck 초 동안 못 움직이면
   Nav2 적용 전 main 처럼 2.5 초 동안 뒤 · 왼뒤 · 오른뒤 · 앞으로 번갈아 몸을 뺀다. --explore-drive nav2 면 Nav2 cmd_vel_nav
3) /detected_people 에서 새로 확정된 사람만 /victim/candidate 로 한 번씩 (임무 중일 때). 보급로봇을 사람으로 본 것은 뺀다.
   기준: 로봇과 떨어져 3번 이상 봄 + (4번 이상, 또는 신뢰도 0.6 이상이고 2.5초 지남). 사진은 신뢰도가 가장 높을 때의 YOLO 화면.
   /robot2/navigate 도 여기서 받아 Nav2 (/robot2/nav2_navigate) 로 넘긴다: 목표가 가구 틈이면 몸이 들어가는 가장 가까운 자리로 바꾼다.
5) 기지 복귀는 포기하지 않는다 (go_home): Nav2 복귀가 실패하면 Nav2 behavior (BackUp, Spin, Wait) 와 되짚기 NavigateToPose 로
   단계적으로 세게 빼낸 뒤 다시 복귀를 묻는다. cmd_vel 은 직접 내지 않는다. 시도마다 INTEGRATION_OUT/home_retry.csv
4) /map (--slam on 이면 /map_fused 로 바꿔 받음) → /map_web (1 Hz, Nav2 · 관제용), /map_ui (5초, 웹용). /explorer_path → /robot1/plan (웹 경로 표시)
"""
import array, argparse, json, math, os, threading, time
import uuid
from collections import deque
import cv2, numpy as np, rclpy
from action_msgs.msg import GoalStatus
from clean_map import clean
from ares_interfaces.msg import VictimCandidate
from geometry_msgs.msg import Twist
from nav2_msgs.action import BackUp, NavigateToPose, Spin, Wait
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data as Q
from integration_common import exploration_bounds, latched_qos
from nav2_runtime import ActionPool, Gate, status_matches
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, String
from tf2_msgs.msg import TFMessage

BOX = exploration_bounds()
LATCH = latched_qos()
ap = argparse.ArgumentParser()
ap.add_argument("--min-conf", type=float, default=0.6)
ap.add_argument("--min-hits", type=int, default=4)
ap.add_argument("--merge", type=float, default=2.0)
ap.add_argument("--robot-radius", type=float, default=1.0, help="보급로봇 둘레 이 안에서 본 사람은 세지 않는다")
ap.add_argument("--map-hz", type=float, default=1.0)
ap.add_argument("--stuck", type=float, default=None, help="dwa: 탐색 중 이 초 동안 못 움직이면 몸 빼기 (기본 10). nav2: 쓰지 않음 (Nav2 progress_checker)")
ap.add_argument("--peer", default="", help="노트북 두 대: 이 PC 의 heartbeat (/ares/heartbeat/<peer>) 가 끊기면 robot1 을 세운다 (MULTI_PC.md)")
ap.add_argument("--peer-timeout", type=float, default=1.5)
ap.add_argument("--explore-drive", choices=("dwa", "nav2"), default="nav2", help="탐색 중 걷기: dwa = 예전 컨트롤러 (/robot1/cmd_vel_explore), nav2 = nav2_path_follower")
ap.add_argument("--home", type=float, nargs=2, default=[3.4, 1.25], help="robot1 기지")
ap.add_argument("--home2", type=float, nargs=2, default=[8.0, -1.6], help="robot2 기지")
ap.add_argument("--slam-on", action="store_true", help="robot1 위치를 SLAM 의 map → robot1/odom 으로 고쳐 쓴다")
A, ros = ap.parse_known_args()


class Bridge(Node):
    def __init__(self):
        super().__init__("mission_bridge")
        cb = ReentrantCallbackGroup()
        self.lock = threading.Lock()
        self.command_lock = threading.RLock()
        self.execute_lock = threading.Lock()
        self.execute2_lock = threading.Lock()
        self.nav1_pool, self.nav2_pool = ActionPool(), ActionPool()
        self.nav1_ticket = None
        self.current_robot1_handle = None
        self.gate = Gate(uuid.uuid4().hex, 0, False)
        self.worker_reports = {}
        self.inputs_report = (False, -float("inf"))
        self.last_velocity = -float("inf")
        self.worker_timeout = float(self.declare_parameter("worker_timeout", 1.0).value)
        self.velocity_timeout = float(self.declare_parameter("velocity_timeout", 0.5).value)
        self.handoff_timeout = float(self.declare_parameter("handoff_timeout", 6.0).value)
        self.dwa = A.explore_drive == "dwa"
        self.stuck = 10.0 if A.stuck is None else A.stuck
        self.esc, self.still, self.moves = 0.0, None, 0          # dwa 몸 빼기 (Nav2 적용 전 main 의 unstick)
        if A.stuck is not None and not self.dwa:
            self.get_logger().warning("--stuck is not used: configure the Nav2 progress checker")
        self.mode = "stop"
        self.me = None
        self.xy = None
        self.explored = False
        self.state = ""
        self.sent = []
        self.cand_seq = 0
        self.seen = {}
        self.photo = None
        self.map = None
        self.zero = 0
        self.trail2 = deque(maxlen=400)
        self.grid = None
        self.plan2 = []
        self.yaw = 0.0
        self.way = {1: deque(maxlen=600), 2: deque(maxlen=600)}          # 지나온 자리 (0.3 m 마다): 되짚기용
        self.retry_log = None
        self.T = (0.0, 0.0, 0.0)          # map → robot1/odom (--slam-on 일 때 slam_toolbox 가 낸다. 아니면 0)
        self.est = open(os.path.join(os.path.expanduser(os.environ.get("INTEGRATION_OUT", "~/ares_logs/integration")), "pose_est.csv"), "a") if A.slam_on else None
        self.est_t = -1.0
        self.cmd = self.create_publisher(Twist, "/robot1/cmd_vel", 1)
        self.en = self.create_publisher(Bool, "/robot1/explore_enable", LATCH)
        self.gate_pub = self.create_publisher(String, "/robot1/explore_gate", LATCH)
        self.cand = self.create_publisher(VictimCandidate, "/victim/candidate", 10)
        self.mapp = self.create_publisher(OccupancyGrid, "/map_web", LATCH)
        self.uip = self.create_publisher(OccupancyGrid, "/map_ui", LATCH)
        self.ui = None
        self.planp = self.create_publisher(Path, "/robot1/plan", 2)
        self.nav = ActionClient(self, NavigateToPose, "/robot1/nav2_navigate", callback_group=cb)
        sub = lambda t, n, f, q=10: self.create_subscription(t, n, f, q, callback_group=cb)  # noqa: E731
        sub(Twist, "/robot1/cmd_vel_nav", self.relay_velocity)
        self.peer_seen = None          # --peer 없으면 (한 PC) 보지 않는다
        if A.peer:
            sub(String, f"/ares/heartbeat/{A.peer}", lambda _m: setattr(self, "peer_seen", time.monotonic()))
        if self.dwa:
            sub(Twist, "/robot1/cmd_vel_explore", self.relay_explore)
        sub(String, "/robot1/explore_planner_status", lambda m: self.worker_reports.__setitem__("planner", (m.data, time.monotonic())))
        sub(String, "/robot1/explore_follower_status", lambda m: self.worker_reports.__setitem__("follower", (m.data, time.monotonic())))
        sub(Bool, "/robot1/nav2_inputs_ready", lambda m: setattr(self, "inputs_report", (m.data, time.monotonic())))
        sub(Odometry, "/robot1/odom", self.on_odom1, Q)
        sub(Bool, "/planner/explore_done", lambda m: setattr(self, "explored", m.data), LATCH)
        sub(Odometry, "/robot2/odom", self.on_odom2, Q)
        sub(Path, "/robot2/plan", lambda m: setattr(self, "plan2", [(p.pose.position.x, p.pose.position.y) for p in m.poses]))
        sub(String, "/mission/state", self.on_state)
        sub(String, "/detected_people", self.on_people, LATCH)
        sub(Image, "/go2/person_detector/image_annotated", lambda m: setattr(self, "photo", m), 1)
        sub(OccupancyGrid, "/map", lambda m: setattr(self, "map", m), LATCH)
        if A.slam_on:
            sub(TFMessage, "/tf", self.on_tf, 50)
        sub(Path, "/robot1/plan_nav2_raw", lambda m: self.mode == "nav" and self.planp.publish(m))
        sub(Path, "/explorer_path", lambda m: self.mode == "explore" and self.planp.publish(m), LATCH)
        self.create_timer(1 / A.map_hz, self.relay_map, callback_group=cb)
        self.create_timer(0.1, self.tick, callback_group=cb)
        self.create_timer(0.5, self.send_people, callback_group=cb)
        ActionServer(self, NavigateToPose, "/robot1/navigate", execute_callback=self.execute, cancel_callback=self.cancel_robot1, callback_group=cb)
        self.set_mode("stop")
        self.nav2 = ActionClient(self, NavigateToPose, "/robot2/nav2_navigate", callback_group=cb)
        self.cur2 = None
        # 복귀 재시도용 Nav2 behavior. robot2 의 behavior_server 에는 spin 이 없다 (config/nav2_integration.yaml, 팀원 설정 그대로)
        self.behaviors = {
            1: {"backup": ActionClient(self, BackUp, "/robot1/backup", callback_group=cb),
                "spin": ActionClient(self, Spin, "/robot1/spin", callback_group=cb),
                "wait": ActionClient(self, Wait, "/robot1/wait", callback_group=cb)},
            2: {"backup": ActionClient(self, BackUp, "/robot2/backup", callback_group=cb),
                "wait": ActionClient(self, Wait, "/robot2/wait", callback_group=cb)}}
        ActionServer(self, NavigateToPose, "/robot2/navigate", execute_callback=self.execute2, cancel_callback=lambda _h: CancelResponse.ACCEPT, callback_group=cb)

    def set_mode(self, mode):
        """Close command forwarding before changing the exploration epoch."""
        with self.command_lock:
            desired = mode == "explore"
            if self.gate.enabled != desired:
                self.gate = Gate(self.gate.session, self.gate.epoch+1, desired)
            self.mode = mode
            self.esc, self.still = 0.0, None
            self.en.publish(Bool(data=desired))  # compatibility/observability
            self.gate_pub.publish(String(data=self.gate.encode()))
            if mode == "stop":
                self.cmd.publish(Twist())

    def cancel_robot1(self, handle):
        if handle is self.current_robot1_handle:
            self.set_mode("stop")
            self.nav1_pool.cancel_all()
        return CancelResponse.ACCEPT

    def workers_ready(self, idle=False):
        if self.dwa:          # 예전 탐색기 · 컨트롤러는 상태를 보고하지 않는다: /robot1/explore_enable 만 따른다
            return True
        now = time.monotonic()
        return all(name in self.worker_reports
                   and now-self.worker_reports[name][1] < self.worker_timeout
                   and status_matches(self.worker_reports[name][0], self.gate, require_idle=idle)
                   for name in ("planner", "follower"))

    def inputs_ready(self):
        return self.inputs_report[0] and time.monotonic()-self.inputs_report[1] < self.worker_timeout

    def wait_for_handoff(self, alive):
        self.set_mode("stop")
        deadline = time.monotonic()+self.handoff_timeout
        while alive() and rclpy.ok() and time.monotonic() < deadline:
            self.nav1_pool.check_timeouts()
            if self.nav1_pool.fault:
                break
            if self.nav1_pool.idle and self.workers_ready(idle=True):
                return True
            time.sleep(0.02)
        self.get_logger().error("Nav2 hand-off not acknowledged; robot1 remains stopped")
        return False

    def relay_velocity(self, msg):
        with self.command_lock:
            explore_ok = self.mode == "explore" and not self.dwa and self.workers_ready()
            nav_ok = (self.mode == "nav" and self.nav1_ticket is not None
                      and self.nav1_ticket.accepted and not self.nav1_ticket.done
                      and not self.nav1_pool.fault)
            if self.inputs_ready() and (explore_ok or nav_ok) and self.peer_ok():
                self.last_velocity = time.monotonic()
                self.cmd.publish(msg)

    def peer_ok(self):
        return not A.peer or (self.peer_seen is not None and time.monotonic()-self.peer_seen < A.peer_timeout)

    def relay_explore(self, msg):
        """dwa: 탐색 중에만, 몸 빼는 중이 아닐 때 예전 컨트롤러의 속도를 그대로 낸다 (Nav2 적용 전 main 과 같음)"""
        with self.command_lock:
            if self.mode == "explore" and not self.esc and self.peer_ok():
                self.last_velocity = time.monotonic()
                self.cmd.publish(msg)

    def unstick(self):
        """dwa 탐색 중: A.stuck 초 동안 0.25 m 안에 머물고 0.6 rad 도 못 돌면 잔해에 걸린 것 →
        2.5 초 동안 뒤 · 왼뒤 · 오른뒤 · 앞으로 번갈아 힘껏 뺀다 (Nav2 적용 전 main 135d138 의 unstick 그대로)"""
        t = self.get_clock().now().nanoseconds / 1e9
        if self.esc:
            if t < self.esc:
                v = Twist()
                v.linear.x, v.linear.y = ((-0.8, 0.0), (-0.6, 0.6), (-0.6, -0.6), (0.8, 0.0))[self.moves % 4]
                self.last_velocity = time.monotonic()
                self.cmd.publish(v)
                return
            self.esc = 0.0
            self.moves += 1
            self.still = None
            self.cmd.publish(Twist())
        if self.still is None or math.dist(self.xy, self.still[1]) > 0.25:
            self.still = (t, self.xy, self.yaw)
            return
        turned = abs(math.atan2(math.sin(self.yaw - self.still[2]), math.cos(self.yaw - self.still[2])))
        if turned > 0.6:
            self.still = (t, self.still[1], self.yaw)
            return
        if t - self.still[0] > self.stuck:
            self.esc = t + 2.5
            self.get_logger().warning(f"정찰로봇이 ({self.xy[0]:.1f}, {self.xy[1]:.1f}) 에서 {self.stuck:.0f}초 못 움직임 → 몸 빼기 {self.moves % 4 + 1}")

    def tick(self):
        # Heartbeat/command loss closes the output. Never leave the simulator
        # holding the last nonzero Twist when a process/server disappears.
        self.nav1_pool.check_timeouts()
        self.nav2_pool.check_timeouts()
        with self.command_lock:
            dwa_explore = self.dwa and self.mode == "explore"
            if dwa_explore and self.xy and self.peer_ok():
                self.unstick()
            worker_ok = self.mode != "explore" or self.workers_ready()
            inputs_ok = dwa_explore or self.inputs_ready()          # 예전 컨트롤러는 깊이 · 라이다를 직접 본다 (Nav2 입력 점검과 무관)
            if (self.mode == "stop" or not worker_ok or not inputs_ok or not self.peer_ok()
                    or self.nav1_pool.fault
                    or time.monotonic()-self.last_velocity > self.velocity_timeout):
                self.cmd.publish(Twist())

    def on_odom1(self, m):
        q, p = m.pose.pose.orientation, m.pose.pose.position
        a, b, c = self.T
        self.xy = (a + p.x * math.cos(c) - p.y * math.sin(c), b + p.x * math.sin(c) + p.y * math.cos(c))
        self.yaw = c + math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
        self.remember(1, self.xy)
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self.est and t - self.est_t > 0.2:          # SLAM 위치 · 원래 odom · 고침 (trace.csv 의 정답과 비교용)
            self.est_t = t
            self.est.write(f"{t:.2f},{self.xy[0]:.3f},{self.xy[1]:.3f},{self.yaw:.4f},{p.x:.3f},{p.y:.3f},{a:.3f},{b:.3f},{c:.4f}\n")
            self.est.flush()

    def on_odom2(self, m):
        p = m.pose.pose.position
        self.trail2.append((time.time(), p.x, p.y))
        self.remember(2, (p.x, p.y))

    def remember(self, k, xy):
        w = self.way[k]
        if not w or math.dist(w[-1], xy) >= 0.3:
            w.append(tuple(xy))

    def on_tf(self, m):
        for x in m.transforms:
            if x.child_frame_id == "robot1/odom" and x.header.frame_id == "map":
                t, q = x.transform.translation, x.transform.rotation
                self.T = (t.x, t.y, 2 * math.atan2(q.z, q.w))



    def relay_map(self):
        if self.map is not None:
            m, self.map = clean(self.map), None
            self.grid = m
            self.mapp.publish(m)
            a = np.array(m.data, np.int8) >= 0
            t = time.time()
            # 웹용 (/map_ui): 5초에 한 번, 본 넓이가 1 m2 넘게 바뀌었을 때만 (웹이 받을 때마다 이벤트 한 줄을 남긴다). 웹은 map_load_time 이 같으면 같은 지도로 보고 다시 그리지 않는다
            if self.ui is None or (t - self.ui[0] > 5 and (a.size != self.ui[1].size or np.count_nonzero(a != self.ui[1]) * m.info.resolution ** 2 > 1)):
                self.ui = (t, a)
                self.uip.publish(self.small(m))

    def small(self, m):
        """병원 전체 지도 (157만 칸) 는 웹으로 보내기에 크다 → 2 x 2 칸을 하나로 (벽이 하나라도 있으면 벽). /map_web (Nav2) 은 그대로"""
        m.info.map_load_time = self.get_clock().now().to_msg()
        if m.info.width * m.info.height < 600000:
            return m
        a = np.array(m.data, np.int8).reshape(m.info.height, m.info.width)
        h, w = (v // 2 * 2 for v in a.shape)
        a = a[:h, :w].reshape(h // 2, 2, w // 2, 2).max((1, 3))
        u = OccupancyGrid()
        u.header = m.header
        u.info.map_load_time = m.info.map_load_time
        u.info.origin = m.info.origin
        u.info.resolution = m.info.resolution * 2
        u.info.width, u.info.height = w // 2, h // 2
        u.data = array.array("b", a.tobytes())
        return u

    def execute(self, h):
        token = object()
        self.me = token
        result = NavigateToPose.Result()
        alive = lambda: self.me is token and not h.is_cancel_requested
        ok = False
        with self.execute_lock:
            if not alive():
                h.canceled() if h.is_cancel_requested else h.abort()
                return result
            self.current_robot1_handle = h
            p = h.request.pose.pose.position
            explore = p.x < -40 and p.y < -40          # 병원 전체 (x 최소 -48.2) 에는 x < -40 인 진짜 목표가 있다
            # Consecutive -50/-51 sentinel goals keep the current exploration
            # epoch. Other transitions cancel and drain BOTH worker action pools.
            continuing = explore and self.mode == "explore" and self.nav1_pool.idle
            ready = continuing or self.wait_for_handoff(alive)
            if ready and alive():
                if explore:
                    start = self.xy
                    self.set_mode("explore")
                    while alive() and rclpy.ok():
                        time.sleep(0.1)
                        ok = (bool(start and self.xy and math.dist(start, self.xy) > 1.0)
                              if p.x > -50.5 else self.explored)
                        if ok:
                            break
                else:
                    if (self.xy and math.dist(self.xy, (p.x, p.y)) < 1.2
                            and math.dist((p.x, p.y), A.home) > 0.4):
                        aside = self.aside()
                        if aside:
                            p.x, p.y = aside
                    if math.dist((p.x, p.y), A.home) < 0.4:
                        ok = self.go_home(1, h, alive)
                    else:
                        ok = self.forward(self.nav, h, alive, on_accept=lambda: self.set_mode("nav"))
            if self.me is token and not (explore and ok and p.x > -50.5 and alive()):
                self.set_mode("stop")
            # Cancellation wins even when a success result races it.
            if h.is_cancel_requested:
                h.canceled()
            elif ok and self.me is token:
                h.succeed()
            else:
                self.why_stopped(result, self.nav1_pool, 1)
                h.abort()
        return result

    def forward(self, client, h, alive, on_accept=None):
        """Forward a mission goal without losing late acceptance/cancel races."""
        ticket = self.run_goal(client, h.request, alive, on_accept)
        return bool(ticket and ticket.done and ticket.status == GoalStatus.STATUS_SUCCEEDED and alive())

    def run_goal(self, client, goal, alive, on_accept=None):
        """Send one Nav2 action goal and wait for its terminal state. robot1 goals become the gate's nav1_ticket.
        Returns the ticket, or None when nothing was sent."""
        robot1 = client is self.nav or client in self.behaviors[1].values()
        pool = self.nav1_pool if robot1 else self.nav2_pool
        if pool.fault or not pool.idle:
            return None
        deadline = time.monotonic()+5.0
        while alive() and rclpy.ok() and not client.server_is_ready():
            if time.monotonic() >= deadline:
                return None
            time.sleep(0.02)
        if not alive() or not rclpy.ok():
            return None
        ticket = pool.send(client, goal)
        if robot1:
            self.nav1_ticket = ticket
        opened = False
        while not ticket.done and rclpy.ok():
            pool.check_timeouts()
            if not alive() or pool.fault:
                pool.cancel(ticket)
                break
            if ticket.accepted and not opened:
                opened = True
                if on_accept is not None:
                    on_accept()
            time.sleep(0.02)
        if not ticket.done:
            pool.cancel(ticket)
            deadline = time.monotonic()+self.handoff_timeout
            while rclpy.ok() and not ticket.done and time.monotonic() < deadline:
                pool.check_timeouts()
                time.sleep(0.02)
            if not ticket.done:
                pool.fault = pool.fault or "mission action did not cancel; ownership unknown"
        pool.take_events()
        return ticket

    def why_stopped(self, result, pool, k):
        """Nav2 액션 상태를 몰라 멈춘 경우 그 이유를 결과에 싣는다. robot_task_server 가 error_msg 를 그대로
        mission_fsm 으로 넘기고, mission_fsm 은 /mission/events ('복귀 이동 실패: ...') 로 웹 이벤트 기록에 띄운다"""
        if pool.fault:
            result.error_code = 9000
            result.error_msg = f"robot{k} 정지: Nav2 액션 상태를 몰라 더 움직이지 않음 ({pool.fault})"
            self.get_logger().error(result.error_msg)

    def go_home(self, k, h, alive):
        """기지 복귀는 취소될 때까지 포기하지 않는다. Nav2 복귀가 실패할 때마다 free() 로 빼낸 뒤 Nav2 에 다시 묻는다 (재계획).
        Nav2 액션의 주인을 모르게 된 경우 (pool.fault) 만 멈춘다: 그때 움직이면 두 명령이 겹칠 수 있다"""
        client, pool = (self.nav, self.nav1_pool) if k == 1 else (self.nav2, self.nav2_pool)
        accept = (lambda: self.set_mode("nav")) if k == 1 else None
        n = 0
        while alive() and rclpy.ok():
            if self.forward(client, h, alive, on_accept=accept):
                if n:
                    self.retry_note(k, n, "home", "", "성공", 0.0)
                return True
            if pool.fault:
                self.get_logger().error(f"robot{k} 복귀 멈춤: Nav2 액션 상태를 모름 ({pool.fault})")
                return False
            if not alive():
                return False
            n += 1
            self.retry_note(k, n, "home", "", "실패", 0.0)
            self.free(k, n, alive)
        return False

    def free(self, k, n, alive):
        """n 번째 복귀 실패 뒤 빼내기. 횟수가 늘수록 더 멀리 · 더 크게:
        ① BackUp (0.3 m → 0.15 m 씩 → 1.0 m). 뒤가 막혀 거부 · 실패하면
        ② Spin (±90도 → ±135도 → 180도, 방향은 번갈아. robot2 는 없음) 뒤 ③ 다른 방향으로 BackUp 다시.
        ④ 그래도 못 움직였거나 3번째마다: 왔던 길 되짚기 (NavigateToPose, 1 m → 0.5 m 씩 더 멀리)
        ⑤ Wait (0.5 초 → 2 초) 뒤 go_home 이 Nav2 에 복귀를 다시 묻는다"""
        r = (n - 1) // 3
        dist = min(0.3 + 0.15 * (n - 1), 1.0)
        turn = (1 if n % 2 else -1) * (math.pi / 2, 3 * math.pi / 4, math.pi)[min(r, 2)]
        moved = self.behave(k, n, "backup", dist, alive)
        if not moved and "spin" in self.behaviors[k] and alive():
            self.behave(k, n, "spin", turn, alive)
            moved = self.behave(k, n, "backup", dist, alive)
        if (not moved or n % 3 == 0) and alive():
            self.behave(k, n, "retrace", 1.0 + 0.5 * r, alive)
        if alive():
            self.behave(k, n, "wait", 0.5 + 0.5 * min(r, 3), alive)

    def behave(self, k, n, kind, value, alive):
        """Nav2 behavior / 되짚기 목표 하나를 보내고 결과를 남긴다. 성공하면 True"""
        if kind == "retrace":
            target = self.retrace_point(k, value)
            if target is None:
                self.retry_note(k, n, kind, value, "되짚을 길 없음", 0.0)
                return False
            client = self.nav if k == 1 else self.nav2
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = "map"
            goal.pose.header.stamp = self.get_clock().now().to_msg()
            goal.pose.pose.position.x, goal.pose.pose.position.y = target
            goal.pose.pose.orientation.w = 1.0
        else:
            client = self.behaviors[k][kind]
            if kind == "backup":
                goal = BackUp.Goal()
                goal.target.x = float(value)
                goal.speed = 0.15
                goal.time_allowance = Duration(seconds=3.0 + value / 0.15).to_msg()
            elif kind == "spin":
                goal = Spin.Goal()
                goal.target_yaw = float(value)
                goal.time_allowance = Duration(seconds=10.0).to_msg()
            else:
                goal = Wait.Goal()
                goal.time = Duration(seconds=float(value)).to_msg()
        before = self.pose_of(k)
        ticket = self.run_goal(client, goal, alive, (lambda: self.set_mode("nav")) if k == 1 else None)
        after = self.pose_of(k)
        moved = math.dist(before, after) if before and after else 0.0
        if ticket is None:
            result = "보내지 못함 (서버 없음 또는 이전 목표가 남음)"
        elif not ticket.accepted:
            result = "거부"
        elif ticket.status == GoalStatus.STATUS_SUCCEEDED and getattr(ticket.result, "error_code", 0) == 0:
            result = "성공"
        else:
            result = f"실패 (상태 {ticket.status} / 코드 {getattr(ticket.result, 'error_code', '?')})"
        self.retry_note(k, n, kind, value, result, moved)
        return result == "성공"

    def pose_of(self, k):
        if k == 1:
            return self.xy
        return self.trail2[-1][1:] if self.trail2 else None

    def retrace_point(self, k, back):
        """지나온 자리 가운데 지금 자리에서 back [m] 넘게 떨어진 가장 최근 곳"""
        here = self.pose_of(k)
        if here is None:
            return None
        for xy in reversed(self.way[k]):
            if math.dist(xy, here) >= back:
                return float(xy[0]), float(xy[1])
        return None

    def retry_note(self, k, n, kind, value, result, moved):
        here = self.pose_of(k) or (float("nan"), float("nan"))
        value = f"{value:.2f}" if isinstance(value, float) else str(value)
        self.get_logger().warning(f"robot{k} 복귀 {n}번째: {kind} {value} → {result} (움직인 거리 {moved:.2f} m, 자리 {here[0]:.2f}, {here[1]:.2f})")
        if self.retry_log is None:
            out = os.path.expanduser(os.environ.get("INTEGRATION_OUT", "~/ares_logs/integration"))
            os.makedirs(out, exist_ok=True)
            self.retry_log = open(os.path.join(out, "home_retry.csv"), "a")
            self.retry_log.write("wall_t,sim_t,robot,n,stage,value,result,x,y,moved_m\n")
        sim = self.get_clock().now().nanoseconds / 1e9
        self.retry_log.write(f"{time.time():.2f},{sim:.2f},{k},{n},{kind},{value},{result},{here[0]:.2f},{here[1]:.2f},{moved:.2f}\n")
        self.retry_log.flush()

    def execute2(self, h):
        token = object()
        self.cur2 = token
        result = NavigateToPose.Result()
        alive = lambda: self.cur2 is token and not h.is_cancel_requested
        with self.execute2_lock:
            p = h.request.pose.pose.position
            home = math.dist((p.x, p.y), A.home2) < 0.4
            fitted = self.fit(p.x, p.y)
            if fitted:
                p.x, p.y = fitted
            ok = alive() and (self.go_home(2, h, alive) if home else self.forward(self.nav2, h, alive))
            if h.is_cancel_requested:
                h.canceled()
            elif ok:
                h.succeed()
            else:
                self.why_stopped(result, self.nav2_pool, 2)
                h.abort()
        return result

    def fit(self, x, y, need=0.45):
        """(x, y) 둘레 need [m] 가 비어 있지 않으면, 보급로봇이 갈 수 있는 곳 가운데 가장 가까운 넉넉한 자리 (2.5 m 안). 그대로 괜찮으면 None"""
        g = self.grid
        if g is None or not self.trail2:
            return None
        i = g.info
        k = 2
        res = i.resolution * k
        a = np.array(g.data, np.int8).reshape(i.height, i.width)
        ok = cv2.distanceTransform(((a >= 0) & (a < 90)).astype(np.uint8), cv2.DIST_L2, 5)[::k, ::k] * i.resolution
        cell = lambda px, py: (int((py - i.origin.position.y) / res), int((px - i.origin.position.x) / res))
        go = (ok > 0.33).astype(np.uint8)
        _n, L = cv2.connectedComponents(go, connectivity=4)
        s = cell(*self.trail2[-1][1:])
        box = L[max(0, s[0]-4):s[0]+5, max(0, s[1]-4):s[1]+5]
        ids = box[box > 0]
        if not len(ids):
            return None
        mine = L == np.bincount(ids).argmax()
        t = cell(x, y)
        if 0 <= t[0] < ok.shape[0] and 0 <= t[1] < ok.shape[1] and mine[t] and ok[t] >= need:
            return None
        yy, xx = np.mgrid[:ok.shape[0], :ok.shape[1]]
        X, Y = i.origin.position.x + xx * res, i.origin.position.y + yy * res
        d = np.hypot(X - x, Y - y)
        d[~mine | (ok < need)] = 99
        m = np.unravel_index(d.argmin(), d.shape)
        return (float(X[m]), float(Y[m])) if d[m] < 2.5 else None

    def aside(self):
        """보급로봇이 갈 길에서 1 m 넘게 떨어진 가장 가까운 자리 (보급로봇을 지나치지 않고 갈 수 있는 곳만)"""
        g, T = self.grid, self.trail2
        if g is None or not T or not self.plan2:
            return None
        i = g.info
        k = 2
        res = i.resolution * k
        a = np.array(g.data, np.int8).reshape(i.height, i.width)
        ok = cv2.distanceTransform((a == 0).astype(np.uint8), cv2.DIST_L2, 5)[::k, ::k] * i.resolution
        yy, xx = np.mgrid[:ok.shape[0], :ok.shape[1]]
        X, Y = i.origin.position.x + xx * res, i.origin.position.y + yy * res
        r2 = T[-1][1:]
        way = np.ones(ok.shape, np.uint8)
        c = [(int((x - i.origin.position.x) / res), int((y - i.origin.position.y) / res)) for x, y in [r2] + self.plan2]
        cv2.polylines(way, [np.array(c, np.int32)], False, 0)
        off = cv2.distanceTransform(way, cv2.DIST_L2, 5) * res
        go = (ok > 0.33) & (np.hypot(X - r2[0], Y - r2[1]) > 0.7)
        s = (int((self.xy[1] - i.origin.position.y) / res), int((self.xy[0] - i.origin.position.x) / res))
        seen = np.zeros_like(go)
        q = deque([s])
        seen[s] = True
        while q:
            u, v = q.popleft()
            if ok[u, v] > 0.4 and off[u, v] > 1.0:
                return float(X[u, v]), float(Y[u, v])
            for d, e in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                n, o = u + d, v + e
                if 0 <= n < go.shape[0] and 0 <= o < go.shape[1] and not seen[n, o] and (go[n, o] or math.hypot(n - s[0], o - s[1]) * res < 0.4):
                    seen[n, o] = True
                    q.append((n, o))
        return None

    def on_state(self, m):
        if m.data in ("IDLE", "INITIALIZING"):
            self.sent.clear()
            self.cand_seq = 0
            self.explored = False
        self.state = m.data

    def on_people(self, m):
        """사람마다: 처음 본 시각, 마지막 값, 보급로봇과 떨어져 있을 때 본 횟수, 가장 잘 보인 사진 (YOLO 가 로봇을 사람으로 보는 일이 있다)"""
        t = time.time()
        for p in json.loads(m.data):
            e = self.seen.setdefault(p["id"], dict(t=t, p=None, good=0, photo=None, conf=0.0))
            old = e["p"]
            new = p["hits"] - (old["hits"] if old else 0)
            e["p"] = p
            if new > 0:
                near = any(math.dist((p["map_x"], p["map_y"]), q[1:]) < A.robot_radius for q in self.trail2 if t - q[0] < 4.0)
                if not near:
                    e["good"] += new
                if p["confidence"] > e["conf"] or e["photo"] is None:
                    e["conf"], e["photo"] = p["confidence"], self.photo

    def send_people(self):
        if self.state in ("", "IDLE", "INITIALIZING", "DONE", "ERROR", "RETURNING"):
            return
        for pid, e in list(self.seen.items()):
            p = e["p"]
            x, y, c = p["map_x"], p["map_y"], p["confidence"]
            if not (BOX[0] - 0.4 < x < BOX[1] + 0.8 and BOX[2] - 0.3 < y < BOX[3] + 0.8):
                continue          # 건물 밖 (깊이가 사람을 지나 벽 너머로 잡힌 것)
            if e["good"] < 3 or (e["good"] < A.min_hits and (c < A.min_conf or time.time() - e["t"] < 2.5)) or any(pid == i or math.dist((x, y), q) < A.merge for i, q in self.sent):
                continue
            self.cand_seq += 1
            m = VictimCandidate()
            m.id = int(self.cand_seq)
            m.pose.header.frame_id = "map"
            m.pose.header.stamp = self.get_clock().now().to_msg()
            m.pose.pose.position.x = x
            m.pose.pose.position.y = y
            m.pose.pose.orientation.w = 1.0
            m.confidence = float(c)
            m.source = "rgb+depth"
            ph = e["photo"]
            if ph is not None:
                ok, j = cv2.imencode(".jpg", np.frombuffer(ph.data, np.uint8).reshape(ph.height, ph.width, 3), [cv2.IMWRITE_JPEG_QUALITY, 80])
                m.snapshot.format = "jpeg"
                m.snapshot.data = j.tobytes()
            self.sent.append((pid, (x, y)))
            self.cand.publish(m)
            self.get_logger().info(f"후보 {m.id} (track={pid}) ({x:.2f}, {y:.2f}) 신뢰도 {c:.2f} 본 횟수 {p['hits']}")


rclpy.init(args=ros)
n = Bridge()
ex = MultiThreadedExecutor(12)
ex.add_node(n)
try:
    ex.spin()
except KeyboardInterrupt:
    pass
finally:
    n.set_mode("stop")
    n.nav1_pool.cancel_all()
    n.nav2_pool.cancel_all()
    ex.shutdown()
    n.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
