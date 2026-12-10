"""rescue_ui: ARES 관제 UI 노드 (PyQt5).

rclpy 와 Qt 는 한 스레드에서 돈다.
* QTimer(20 ms) 에서 executor.spin_once(timeout_sec=0) 를 호출한다.
  spin_once 는 한 번에 콜백 하나만 처리하므로 한 틱에 최대
  SPIN_CALLS_PER_TICK 번 부른다 (odom 2대 x 20 Hz 를 밀리지 않고 처리).
* ROS 콜백은 데이터만 저장한다. 화면 갱신은 QTimer(100 ms, 10 Hz) 가 한다.
"""

from datetime import datetime
import math
import signal
import sys
import time

from geometry_msgs.msg import PoseArray
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtWidgets import QApplication
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy, qos_profile_sensor_data, QoSProfile, ReliabilityPolicy,
)
from rclpy.utilities import remove_ros_args
from std_msgs.msg import String
from std_srvs.srv import Trigger

from ares_ui import mission_states as ms
from ares_ui.map_geometry import yaw_from_quaternion
from ares_ui.ui_model import RobotData
from ares_ui.ui_window import MainWindow

SPIN_PERIOD_MS = 20
SPIN_CALLS_PER_TICK = 10
UI_PERIOD_MS = 100

# 파라미터 이름 → 기본값
TOPIC_DEFAULTS = {
    'map_topic': '/map',
    'robot1_odom_topic': '/robot1/odom',
    'robot2_odom_topic': '/robot2/odom',
    'robot1_plan_topic': '/robot1/plan',
    'robot2_plan_topic': '/robot2/plan',
    'robot1_trail_topic': '/robot1/trail',
    'victims_topic': '/victims',
    'mission_state_topic': '/mission/state',
    'start_service': '/mission/start',
    'stop_service': '/mission/stop',
}


def _path_points(msg):
    return [(ps.pose.position.x, ps.pose.position.y) for ps in msg.poses]


class RescueUiNode(Node):
    """구독/서비스 클라이언트. 콜백은 최신 값을 저장만 한다."""

    def __init__(self):
        super().__init__('rescue_ui')
        names = {k: self.declare_parameter(k, v).value
                 for k, v in TOPIC_DEFAULTS.items()}
        self.odom_timeout = float(self.declare_parameter('odom_timeout_sec', 1.0).value)
        self.service_timeout = float(
            self.declare_parameter('service_timeout_sec', 3.0).value)
        self.victim_match_dist = float(
            self.declare_parameter('victim_match_dist', 1.0).value)

        self.robots = {1: RobotData(), 2: RobotData()}
        self.map_msg = None
        self.map_seq = 0
        self.victim_positions = []
        self.victims_seq = 0
        self.mission_state = None
        self._events = []
        self._pending = []

        map_qos = QoSProfile(depth=1,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, names['map_topic'],
                                 self._on_map, map_qos)
        for rid in (1, 2):
            self.create_subscription(
                Odometry, names[f'robot{rid}_odom_topic'],
                lambda msg, rid=rid: self._on_odom(rid, msg),
                qos_profile_sensor_data)
            self.create_subscription(
                Path, names[f'robot{rid}_plan_topic'],
                lambda msg, rid=rid: self._on_plan(rid, msg), 10)
        self.create_subscription(Path, names['robot1_trail_topic'],
                                 self._on_trail, 10)
        self.create_subscription(PoseArray, names['victims_topic'],
                                 self._on_victims, 10)
        self.create_subscription(String, names['mission_state_topic'],
                                 self._on_state, 10)

        self._clients = {
            'start': (self.create_client(Trigger, names['start_service']), '출동'),
            'stop': (self.create_client(Trigger, names['stop_service']), '정지'),
        }
        self.get_logger().info(
            '구독: ' + ', '.join(f'{k}={v}' for k, v in names.items()))

    # ----- 시각 -----------------------------------------------------------
    def now_text(self):
        """노드 시계 기준 현재 시각. use_sim_time 이면 시뮬레이션 초."""
        ns = self.get_clock().now().nanoseconds
        if self.get_parameter('use_sim_time').value:
            return f'sim {ns / 1e9:8.1f}s'
        return datetime.fromtimestamp(ns / 1e9).strftime('%H:%M:%S')

    def _event(self, text):
        self._events.append((self.now_text(), text))

    def pop_events(self):
        events, self._events = self._events, []
        return events

    # ----- 콜백 (저장만) --------------------------------------------------
    def _on_map(self, msg):
        self.map_msg = msg
        self.map_seq += 1

    def _on_odom(self, rid, msg):
        r = self.robots[rid]
        p = msg.pose.pose
        r.x = p.position.x
        r.y = p.position.y
        q = p.orientation
        r.yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)
        t = msg.twist.twist.linear
        r.speed = math.hypot(t.x, t.y)
        r.has_pose = True
        r.last_rx = time.monotonic()

    def _on_plan(self, rid, msg):
        self.robots[rid].plan = _path_points(msg)

    def _on_trail(self, msg):
        self.robots[1].trail = _path_points(msg)

    def _on_victims(self, msg):
        self.victim_positions = [(p.position.x, p.position.y) for p in msg.poses]
        self.victims_seq += 1

    def _on_state(self, msg):
        state = msg.data.strip()
        if state != self.mission_state:
            old = self.mission_state
            text = f'임무 상태: {ms.label_of(state)} ({state})'
            if old is not None:
                text = f'임무 상태: {ms.label_of(old)} → {ms.label_of(state)} ({state})'
            if not ms.is_valid(state):
                text += ' — 정의되지 않은 상태 값'
            self._event(text)
            self.mission_state = state

    # ----- 서비스 ---------------------------------------------------------
    def request(self, kind):
        client, label = self._clients[kind]
        if not client.service_is_ready():
            self._event(f'{label} 요청: 서버 없음 ({client.srv_name})')
            return
        future = client.call_async(Trigger.Request())
        entry = {'label': label, 'future': future, 't0': time.monotonic()}
        self._pending.append(entry)
        future.add_done_callback(lambda f, e=entry: self._on_response(e))
        self._event(f'{label} 요청 보냄 ({client.srv_name})')

    def _on_response(self, entry):
        if entry not in self._pending:
            return      # 이미 시간 초과 처리됨
        self._pending.remove(entry)
        label = entry['label']
        try:
            res = entry['future'].result()
        except Exception as exc:  # noqa: B902
            self._event(f'{label} 응답 오류: {exc}')
            return
        if res is None:
            self._event(f'{label} 응답 없음')
        elif res.success:
            self._event(f'{label} 응답: 성공 — {res.message}')
        else:
            self._event(f'{label} 응답: 거부 — {res.message}')

    def poll(self):
        """응답이 service_timeout 초 넘게 안 오는 요청을 정리한다."""
        now = time.monotonic()
        for entry in list(self._pending):
            if now - entry['t0'] > self.service_timeout:
                self._pending.remove(entry)
                entry['future'].cancel()
                self._event(f"{entry['label']} 응답 없음 "
                            f'({self.service_timeout:g}초 시간 초과)')


def main(args=None):
    argv = sys.argv if args is None else args
    rclpy.init(args=argv)
    node = RescueUiNode()
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    QApplication.setAttribute(Qt.AA_EnableHighDpiScaling, True)
    QApplication.setAttribute(Qt.AA_UseHighDpiPixmaps, True)
    app = QApplication(remove_ros_args(args=argv))
    window = MainWindow(node, victim_match_dist=node.victim_match_dist)
    window.show()

    def spin_ros():
        for _ in range(SPIN_CALLS_PER_TICK):
            executor.spin_once(timeout_sec=0.0)

    spin_timer = QTimer()
    spin_timer.timeout.connect(spin_ros)
    spin_timer.start(SPIN_PERIOD_MS)

    ui_timer = QTimer()
    ui_timer.timeout.connect(window.refresh)
    ui_timer.start(UI_PERIOD_MS)

    # Ctrl+C / launch 종료 신호로 창을 닫는다 (20 ms 타이머 덕분에 신호가 처리됨)
    signal.signal(signal.SIGINT, lambda *_: app.quit())
    signal.signal(signal.SIGTERM, lambda *_: app.quit())

    code = 0
    try:
        code = app.exec_()
    finally:
        spin_timer.stop()
        ui_timer.stop()
        executor.remove_node(node)
        node.destroy_node()
        rclpy.try_shutdown()
    return code


if __name__ == '__main__':
    sys.exit(main())
