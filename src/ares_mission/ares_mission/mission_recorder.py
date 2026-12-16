"""11. 임무 기록 노드: 관제 · 임무 흐름을 SQLite (~/ares_logs/ares.db) 에 남긴다.

    ros2 run ares_mission mission_recorder --ros-args -p db_path:=~/ares_logs/ares.db

구독
    /mission/record      std_msgs/String   mission_fsm 의 임무 시작·종료 · 관제 조작 · 후보 · 보고 (JSON)
    /mission/events      std_msgs/String   웹 로그와 같은 이벤트 한 줄 (JSON: robot, kind, text)
    /robotN/odom         nav_msgs/Odometry 임무 중 track_period 마다 위치 한 점
    /victim/candidate    VictimCandidate   후보 영상을 <DB 폴더>/<임무ID>/cand_<번호>.<jpg|png> 로 저장
    /robot1/goal_pose    PoseStamped       웹의 목표 지정 (mission_fsm 을 거치지 않는 관제 조작)

테이블과 칸은 mission_db.py 를 본다. 끝난 임무 보기 예:
    sqlite3 ~/ares_logs/ares.db "SELECT mission_id, started_wall, end_reason, elapsed_s FROM missions"
"""

import json
import math
import os

import rclpy
from ares_interfaces.msg import VictimCandidate
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from ares_mission.mission_db import DEFAULT_DB, MissionDB, make_private_dir, write_private

IMAGE_EXT = {'jpeg': 'jpg', 'jpg': 'jpg', 'png': 'png'}


def image_ext(fmt):
    """CompressedImage.format ('jpeg', 'rgb8; jpeg compressed bgr8', 'png' ...) → 파일 확장자."""
    fmt = (fmt or '').lower()
    for key, ext in IMAGE_EXT.items():
        if key in fmt:
            return ext
    return 'jpg'


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class MissionRecorder(Node):
    def __init__(self):
        super().__init__('mission_recorder')
        d = self.declare_parameter
        d('db_path', DEFAULT_DB)
        d('log_dir', '')                                 # 후보 영상 저장 위치 (비우면 DB 파일과 같은 폴더)
        d('robots', ['robot1', 'robot2'])
        d('track_period', 1.0)                           # 위치 기록 간격 [s]
        d('candidate_topic', '/victim/candidate')
        d('goal_topic', '/robot1/goal_pose')             # 비우면 목표 지정은 기록하지 않음
        p = lambda n: self.get_parameter(n).value       # noqa: E731

        self.db = MissionDB(p('db_path'))
        self.log_dir = os.path.expanduser(p('log_dir') or os.path.dirname(os.path.expanduser(p('db_path'))))
        self.odom = {}
        reliable = QoSProfile(depth=200, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, '/mission/record', self.on_record, reliable)
        self.create_subscription(String, '/mission/events', self.on_event, reliable)
        for robot in p('robots'):
            self.create_subscription(Odometry, f'/{robot}/odom', lambda m, r=robot: self.odom.__setitem__(r, m), 10)
        self.create_subscription(VictimCandidate, p('candidate_topic'), self.on_candidate, 10)
        if p('goal_topic'):
            self.create_subscription(PoseStamped, p('goal_topic'), self.on_goal, 10)
        self.create_timer(float(p('track_period')), self.on_track)
        self.get_logger().info(f'임무 기록 시작: {self.db.path}')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_record(self, msg):
        try:
            rec = json.loads(msg.data)
        except ValueError:
            self.get_logger().warn(f'/mission/record JSON 아님: {msg.data[:80]}')
            return
        self.db.handle(rec)
        if rec.get('type') == 'MISSION_START':
            self.get_logger().info(f'임무 {rec.get("mission_id")} 기록 중')
        elif rec.get('type') == 'MISSION_END':
            r = rec.get('record') or {}
            mid = r.get('mission_id')
            dist = ', '.join(f'{rb} {self.db.distance_travelled(mid, rb):.0f} m' for rb in sorted(self.odom))
            self.get_logger().info(f'임무 {mid} 기록 끝 ({r.get("end_reason")}){", 이동 " + dist if dist else ""}')

    def on_event(self, msg):
        try:
            e = json.loads(msg.data)
        except ValueError:
            return
        self.db.add_event(e.get('robot', ''), e.get('kind', ''), e.get('text', ''), sim=self.now())

    def on_track(self):
        if self.db.mission_id is None:
            return
        for robot, m in self.odom.items():
            p, v = m.pose.pose, m.twist.twist.linear
            self.db.add_track(robot, p.position.x, p.position.y, yaw_of(p.orientation), math.hypot(v.x, v.y),
                              sim=self.now())

    def on_candidate(self, msg):
        if self.db.mission_id is None or not msg.snapshot.data:
            return
        folder = os.path.join(self.log_dir, self.db.mission_id)
        path = os.path.join(folder, f'cand_{msg.id}.{image_ext(msg.snapshot.format)}')
        if not self.db.set_snapshot(msg.id, path):       # 아직 모르는 후보거나 이미 저장함
            return
        try:
            make_private_dir(folder)
            write_private(path, bytes(msg.snapshot.data))
        except OSError as e:
            self.get_logger().warn(f'후보 {msg.id} 영상 저장 실패: {e}')

    def on_goal(self, msg):
        x, y = msg.pose.position.x, msg.pose.position.y
        self.db.add_operator_action('GOAL', 'robot1', f'목표 지정 ({x:.2f}, {y:.2f})', sim=self.now())

    def destroy_node(self):
        self.db.close()
        super().destroy_node()


def main():
    rclpy.init()
    node = MissionRecorder()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
