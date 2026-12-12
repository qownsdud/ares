"""로봇끼리 길이 겹칠 때 한쪽이 멈췄다가 다시 간다 (ROS 없음). mission_fsm 이 0.1 초마다 update 를 부른다.

가짜 LiDAR 는 기본으로 상대 로봇을 보지 않는다 (costmap 에 지나간 자리가 '유령 장애물'로 남아 길을 막기 때문).
그래서 충돌은 이 규칙이 막는다.

규칙 (한 번에 한 로봇만 멈춘다)
    1) 마주 옴: 두 로봇 모두 이동 중, 거리 < yield_dist, 가까워지는 중, 어느 한쪽이 상대를 향해 감
       → yield_robot(기본 정찰로봇)이 상대가 지나갈 길의 반대쪽으로 비켜서서(side_spot) 기다린다.
          비켜설 자리가 없으면 그 자리에 멈춘다.
    2) 멈춘 로봇 쪽으로 감: 한쪽만 이동 중이고 멈춰 있는 상대를 향해 가며 거리 < stop_dist
       → 움직이던 쪽이 멈춰 기다린다.
    다시 출발: 상대가 resume_dist(1) · stop_resume_dist(2) 보다 멀어짐, (1)에서 상대가 멈춤, (2)에서 상대가
              움직이기 시작해 멀어짐, 또는 yield_timeout_s 지남.
"""

import math
from collections import deque
from dataclasses import dataclass

ROBOTS = ('robot1', 'robot2')


@dataclass
class TrafficConfig:
    yield_robot: str = 'robot1'
    yield_dist: float = 4.0        # (1) 이보다 가깝고 마주 오는 중이면 양보 시작 [m] (비켜설 시간 확보)
    resume_dist: float = 4.5       # (1) 상대가 이보다 멀어지면 다시 출발 [m]
    stop_dist: float = 1.6         # (2) 멈춘 로봇을 향해 가다 이보다 가까우면 멈춤 [m]
    stop_resume_dist: float = 2.0  # (2) 이보다 멀어지면 다시 출발 [m]
    yield_timeout_s: float = 15.0  # 양보 · 멈춤 최대 시간 [s]
    closing_speed: float = 0.05    # 이 속도 [m/s] 이상으로 가까워지면 '가까워지는 중'
    head_on_deg: float = 40.0      # 진행 방향이 상대 쪽으로 이 각도 안이면 '상대를 향해 감'
    min_speed: float = 0.1         # 이보다 느리면 진행 방향을 모르는 것으로 본다 [m/s]
    side_offsets: tuple = (0.8, 0.6, 1.0)   # 비켜설 거리 후보 [m]
    side_clearance: float = 0.35   # 비켜설 자리는 벽에서 이만큼 떨어져 있어야 한다 [m]


def side_spot(me, other, is_free, offsets=(0.8, 0.6, 1.0), clearance=0.35, other_vel=None):
    """me 옆으로 비켜설 자리. is_free(x, y, clearance) 로 검사. 없으면 None.
    other_vel(상대 속도)을 알면 상대가 지나갈 직선에서 더 먼 쪽을 고르고, 모르면 오른쪽 먼저."""
    dx, dy = other[0] - me[0], other[1] - me[1]
    d = math.hypot(dx, dy)
    if d < 1e-6:
        return None
    ux, uy = dx / d, dy / d
    sides = [(uy, -ux), (-uy, ux)]                       # 오른쪽, 왼쪽
    if other_vel is not None and math.hypot(*other_vel) > 1e-6:
        vx, vy = other_vel
        n = math.hypot(vx, vy)

        def gap(side):                                   # 비켜선 자리와 상대 진행 직선 사이 거리
            px, py = me[0] + side[0] - other[0], me[1] + side[1] - other[1]
            return abs(px * vy - py * vx) / n
        sides.sort(key=gap, reverse=True)
    for off in offsets:
        for sx, sy in sides:
            p = (me[0] + sx * off, me[1] + sy * off)
            if is_free(p[0], p[1], clearance) and _segment_free(me, p, is_free, clearance):
                return p
    return None


def _segment_free(a, b, is_free, clearance, step=0.1):
    n = max(1, int(math.hypot(b[0] - a[0], b[1] - a[1]) / step))
    return all(is_free(a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n, clearance * 0.8)
               for i in range(1, n + 1))


class YieldMonitor:
    """update 가 돌려주는 동작:
        None
        ('yield', robot, spot 또는 None, 거리)   (1) 비켜서기
        ('wait', robot, 거리)                    (2) 그 자리 멈춤
        ('resume', robot, 이유)
    """

    def __init__(self, cfg=None):
        self.cfg = cfg or TrafficConfig()
        self.reset()

    def reset(self):
        self.holder = None        # 지금 멈춰 있는 로봇
        self.kind = None          # 'yield' · 'wait'
        self.since = None
        self.prev = None          # (t, 거리)
        self.hist = deque()       # (t, {robot: (x, y)}) 최근 0.5 초 → 속도 추정

    @property
    def yielding(self):
        return self.holder is not None

    @staticmethod
    def other_of(robot):
        return ROBOTS[1] if robot == ROBOTS[0] else ROBOTS[0]

    @property
    def other(self):
        return self.other_of(self.holder or self.cfg.yield_robot)

    def _velocity(self, robot, now, pose):
        old = next((h for h in self.hist if h[1].get(robot) is not None), None)
        if old is None or now - old[0] < 0.05:
            return None
        return ((pose[0] - old[1][robot][0]) / (now - old[0]), (pose[1] - old[1][robot][1]) / (now - old[0]))

    def _heading_at(self, vel, frm, to):
        """vel 로 가는 로봇(frm)이 to 쪽을 향해 가는가."""
        if vel is None or math.hypot(*vel) < self.cfg.min_speed:
            return False
        a = math.atan2(vel[1], vel[0]) - math.atan2(to[1] - frm[1], to[0] - frm[0])
        return abs(math.atan2(math.sin(a), math.cos(a))) <= math.radians(self.cfg.head_on_deg)

    def update(self, now, poses, moving, is_free=None):
        """poses: {robot: (x, y)}, moving: {robot: 이동 목표가 있는가}. is_free 가 없으면 비켜서지 않는다."""
        c = self.cfg
        a, b = ROBOTS
        if poses.get(a) is None or poses.get(b) is None:
            return None
        d = math.hypot(poses[a][0] - poses[b][0], poses[a][1] - poses[b][1])
        closing = False
        if self.prev is not None and now > self.prev[0]:
            closing = (self.prev[1] - d) / (now - self.prev[0]) >= c.closing_speed
        self.prev = (now, d)
        vel = {r: self._velocity(r, now, poses[r]) for r in ROBOTS}
        self.hist.append((now, {r: poses[r] for r in ROBOTS}))
        while self.hist and now - self.hist[0][0] > 0.5:
            self.hist.popleft()
        toward = {r: self._heading_at(vel[r], poses[r], poses[self.other_of(r)]) for r in ROBOTS}

        if self.holder is None:
            me = c.yield_robot
            ot = self.other_of(me)
            if moving.get(me) and moving.get(ot):
                if d < c.yield_dist and closing and (toward[me] or toward[ot]):        # (1) 마주 옴
                    self._hold(me, 'yield', now)
                    spot = side_spot(poses[me], poses[ot], is_free, c.side_offsets, c.side_clearance,
                                     vel[ot]) if is_free else None
                    return ('yield', me, spot, d)
                return None
            for r in ROBOTS:                                                           # (2) 멈춘 로봇 쪽으로
                if moving.get(r) and not moving.get(self.other_of(r)) and toward[r] and d < c.stop_dist:
                    self._hold(r, 'wait', now)
                    return ('wait', r, d)
            return None

        h, ot = self.holder, self.other_of(self.holder)
        why = None
        if self.kind == 'yield':
            if d > c.resume_dist:
                why = f'{d:.1f} m 로 멀어짐'
            elif not moving.get(ot):
                why = '상대가 멈춤'
        else:
            if d > c.stop_resume_dist:
                why = f'{d:.1f} m 로 멀어짐'
        if why is None and now - self.since >= c.yield_timeout_s:
            why = f'{c.yield_timeout_s:.0f} s 기다림'
        if why is None:
            return None
        self.holder = self.kind = self.since = None
        return ('resume', h, why)

    def _hold(self, robot, kind, now):
        self.holder, self.kind, self.since = robot, kind, now
