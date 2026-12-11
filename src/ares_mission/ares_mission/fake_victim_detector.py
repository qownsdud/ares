"""가짜 조난자 탐지 (데모용, 3번 기능 대역).

정찰로봇 카메라(비전)로 본 요구조자만 '발견'한다 (victim_scenario.detected):
요구조자가 있는 방 안에 정찰로봇이 들어가 있고, view_range 안, 카메라 시야각(camera_fov_deg) 안,
사이에 벽 · 잔해가 없을 때 (world_yaml 세계 지도로 광선 검사). 복도를 지나며 옆방을 보지는 못한다.
random_victims > 0 이면 임무마다 서로 다른 방 그 수만큼을 골라 방 안 임의 위치에 새로 숨긴다
(random_seed -1: 매번 다르게, 0 이상: 재현). 0 이면 victims 파라미터의 고정 위치를 쓴다.
찾은 후보를 /victim/candidate (ares_interfaces/VictimCandidate: id · map 좌표 · 신뢰도 · 가짜 열화상 jpeg)로
1초마다 다시 보낸다 (받는 쪽은 id 로 거른다). random_decoys 만큼 '사람이 아닌' 오탐 후보도 섞는다
(신뢰도가 낮다) → 관제사가 '취소' 를 눌러 보는 시험용.
/mission/state 가 출동(DISPATCH_R1)이나 IDLE(정지·초기화)로 바뀌면 발견 목록을 비운다.

    구독  /robot1/odom (nav_msgs/Odometry, map 좌표로 취급 · 방향 = 카메라 방향), /mission/state
    발행  /victim/candidate (ares_interfaces/VictimCandidate, 1 Hz 재전송)
"""

import math
import os
import random

import rclpy
from rclpy.executors import ExternalShutdownException
from ares_interfaces.msg import VictimCandidate
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import String

from ares_mission.victim_scenario import detected, place_victims, rooms_param, segment_blocked
from ares_planning.grid_map import GridMap

RUNNING = ('DISPATCH_R1', 'SEARCHING', 'VICTIM_FOUND', 'DISPATCH_R2', 'DELIVERING', 'RETURNING')


def fake_snapshot(confidence, seed, w=96, h=72):
    """가짜 열화상 스냅샷 (jpeg bytes): 어두운 배경에 사람 크기 열점. 신뢰도가 낮을수록 흐리다."""
    import io

    import numpy as np
    from PIL import Image

    rng = np.random.default_rng(seed)
    yy, xx = np.mgrid[0:h, 0:w]
    cx, cy = w / 2 + rng.uniform(-10, 10), h / 2 + rng.uniform(-6, 6)
    blob = np.exp(-(((xx - cx) / 9.0) ** 2 + ((yy - cy) / 18.0) ** 2))
    heat = np.clip(0.15 + 0.8 * confidence * blob + rng.normal(0, 0.04, (h, w)), 0, 1)
    r = np.clip(heat * 2.0, 0, 1)                 # 검정 → 빨강 → 노랑 → 흰색
    g = np.clip(heat * 2.0 - 0.8, 0, 1)
    b = np.clip(heat * 3.0 - 2.2, 0, 1)
    img = (np.stack([r, g, b], axis=-1) * 255).astype(np.uint8)
    buf = io.BytesIO()
    Image.fromarray(img, 'RGB').save(buf, format='JPEG', quality=80)
    return buf.getvalue()


class FakeVictimDetector(Node):

    def __init__(self):
        super().__init__('fake_victim_detector')
        self.declare_parameter('victims', [0.0, 0.0])      # [x1, y1, x2, y2, ...]
        self.declare_parameter('view_range', 8.0)          # 카메라로 알아볼 수 있는 거리 [m]
        self.declare_parameter('enter_depth', 0.7)         # 방 안으로 이만큼 [m] 들어가야 본다 (문턱 제외)
        self.declare_parameter('camera_fov_deg', 360.0)    # 카메라 시야각. 360 이면 방 안을 둘러본다고 가정
        self.declare_parameter('world_yaml', '')           # 벽 · 잔해 세계 지도 (가림 검사). 비우면 방 규칙만
        self.declare_parameter('scout_odom_topic', '/robot1/odom')
        self.declare_parameter('rooms', [0.0, 0.0, 0.0, 0.0])   # [x0, y0, x1, y1, ...] 방 영역
        self.declare_parameter('random_victims', 0)             # 임무마다 랜덤으로 숨길 인원
        self.declare_parameter('random_decoys', 0)              # 임무마다 둘 오탐(사람 아님) 수
        self.declare_parameter('random_seed', -1)
        self.declare_parameter('wall_margin', 1.0)
        self.declare_parameter('candidate_topic', '/victim/candidate')
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        flat = list(g('victims'))
        self.fixed = [(flat[i], flat[i + 1]) for i in range(0, len(flat) - 1, 2)]
        self.rooms = [r for r in rooms_param(g('rooms')) if r.x1 > r.x0 and r.y1 > r.y0]
        self.n_random = int(g('random_victims'))
        self.n_decoys = int(g('random_decoys'))
        self.margin = float(g('wall_margin'))
        seed = int(g('random_seed'))
        self.rng = random.Random(None if seed < 0 else seed)
        self.view_range = float(g('view_range'))
        self.enter_depth = float(g('enter_depth'))
        self.fov = math.radians(max(1.0, min(360.0, float(g('camera_fov_deg')))))
        self.blocked = None
        world = os.path.expanduser(g('world_yaml'))
        if world:
            wm = GridMap.load(world)
            self.blocked = lambda x0, y0, x1, y1: segment_blocked(
                wm.cells, wm.resolution, wm.origin, x0, y0, x1, y1)
        self.hidden = []             # [{'pos': (x, y), 'real': bool, 'conf': float}]
        self.shuffle_victims()
        self.found = []              # [{'id', 'pos', 'conf', 'real', 'stamp', 'jpeg'}]
        self.next_id = 1
        self.state = 'IDLE'

        self.pub = self.create_publisher(VictimCandidate, g('candidate_topic'), 10)
        self.create_subscription(Odometry, self.get_parameter('scout_odom_topic').value, self.on_odom, 10)
        self.create_subscription(String, '/mission/state', self.on_state, 10)
        self.create_timer(1.0, self.publish)      # 찾은 후보를 1초마다 다시 보낸다 (받는 쪽은 id 로 거름)
        self.get_logger().info(
            f'방 {len(self.rooms)}개, 비전: 같은 방 안 {self.enter_depth:g} m 이상 · {self.view_range:g} m · 시야 {math.degrees(self.fov):.0f}° · '
            f'가림 검사 {"켬 (" + world + ")" if self.blocked else "끔 (world_yaml 없음)"}')

    def shuffle_victims(self):
        if self.n_random > 0 and self.rooms:
            spots = place_victims(self.rooms, self.n_random + self.n_decoys, self.rng, self.margin)
            real = spots[:self.n_random]
            decoys = spots[self.n_random:]
        else:
            real, decoys = list(self.fixed), []
        self.hidden = ([{'pos': p, 'real': True, 'conf': round(self.rng.uniform(0.75, 0.97), 2)}
                        for p in real]
                       + [{'pos': p, 'real': False, 'conf': round(self.rng.uniform(0.35, 0.6), 2)}
                          for p in decoys])
        self.get_logger().info(
            f'숨긴 요구조자 {len(real)}명 {real}, 오탐 {len(decoys)}개 {decoys}')

    def on_state(self, msg):
        if msg.data == 'DISPATCH_R1' and self.state not in RUNNING:
            self.found, self.next_id = [], 1     # 새 임무: 다시 숨긴다
            self.shuffle_victims()
        elif msg.data == 'IDLE':
            self.found, self.next_id = [], 1     # 정지 · 초기화
        self.state = msg.data

    def on_odom(self, msg):
        if self.state not in RUNNING:
            return
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        known = [f['pos'] for f in self.found]
        for h in self.hidden:
            if h['pos'] not in known and detected(h['pos'], (p.x, p.y), self.rooms, self.view_range,
                                                  yaw, self.fov, self.blocked, self.enter_depth):
                cid = self.next_id
                self.next_id += 1
                self.found.append({'id': cid, 'pos': h['pos'], 'conf': h['conf'], 'real': h['real'],
                                   'stamp': self.get_clock().now().to_msg(),
                                   'jpeg': fake_snapshot(h['conf'], cid)})
                self.get_logger().info(f'후보 {cid} ({h["pos"][0]:.1f}, {h["pos"][1]:.1f}) '
                                       f'신뢰도 {h["conf"]} [{"요구조자" if h["real"] else "오탐"}] '
                                       f'← 정찰로봇 ({p.x:.1f}, {p.y:.1f}) 에서 '
                                       f'{math.hypot(h["pos"][0] - p.x, h["pos"][1] - p.y):.1f} m')
                self.publish_one(self.found[-1])

    def publish_one(self, f):
        msg = VictimCandidate()
        msg.id = f['id']
        msg.pose.header.frame_id = 'map'
        msg.pose.header.stamp = f['stamp']
        msg.pose.pose.position.x, msg.pose.pose.position.y = f['pos']
        msg.pose.pose.orientation.w = 1.0
        msg.confidence = float(f['conf'])
        msg.source = 'fake_thermal'
        msg.snapshot.header = msg.pose.header
        msg.snapshot.format = 'jpeg'
        msg.snapshot.data = f['jpeg']
        self.pub.publish(msg)

    def publish(self):
        for f in self.found:
            self.publish_one(f)


def main():
    rclpy.init()
    node = FakeVictimDetector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
