"""데모용 요구조자 배치 · 탐지 규칙 (ROS 없음). fake_victim_detector 가 쓴다.

방(직사각형) 목록을 받아
    - place_victims: 서로 다른 방 n 개를 골라 방 안 임의 위치에 요구조자를 둔다.
    - detected: 카메라(비전)로 본 것만 '발견'. 조건을 모두 만족해야 한다:
        1) 요구조자가 방 안에 있으면 정찰로봇도 그 방 안으로 enter_depth [m] 이상 들어가 있어야 한다
           (복도 · 옆방 · 문턱에서는 못 봄)
        2) 거리 view_range 안
        3) 카메라 시야각 fov 안 (360° 면 검사 안 함)
        4) 사이에 벽 · 잔해가 없어야 한다 (blocked 가 주어졌을 때, 세계 지도 광선 검사)
    - segment_blocked: 세계 지도(점유 칸)에서 두 점 사이가 막혔는지.
"""

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class Room:
    x0: float
    y0: float
    x1: float
    y1: float

    def contains(self, x, y):
        return self.x0 <= x <= self.x1 and self.y0 <= y <= self.y1


def rooms_param(flat):
    """[x0, y0, x1, y1, ...] → [Room]. 모서리 순서는 상관없다."""
    flat = [float(v) for v in flat]
    if len(flat) % 4:
        raise ValueError(f'rooms 개수({len(flat)})가 4의 배수가 아닙니다')
    rooms = []
    for i in range(0, len(flat), 4):
        x0, y0, x1, y1 = flat[i:i + 4]
        rooms.append(Room(min(x0, x1), min(y0, y1), max(x0, x1), max(y0, y1)))
    return rooms


def place_victims(rooms, n, rng, margin=1.0):
    """서로 다른 방 n 개(방보다 많으면 방 개수만큼)에 한 명씩, 벽에서 margin 떨어진 임의 위치."""
    picked = rng.sample(rooms, min(n, len(rooms)))
    out = []
    for r in picked:
        mx = min(margin, (r.x1 - r.x0) / 2)
        my = min(margin, (r.y1 - r.y0) / 2)
        out.append((round(rng.uniform(r.x0 + mx, r.x1 - mx), 2),
                    round(rng.uniform(r.y0 + my, r.y1 - my), 2)))
    return out


def detected(victim, robot_xy, rooms, view_range, robot_yaw=0.0, fov=2 * math.pi, blocked=None,
             enter_depth=0.0):
    """정찰로봇 카메라로 요구조자가 보이는가 (모듈 설명의 조건 1~4)."""
    vx, vy = victim
    rx, ry = robot_xy
    room = next((r for r in rooms if r.contains(vx, vy)), None)
    if room is not None:
        e = enter_depth
        if not (room.x0 + e <= rx <= room.x1 - e and room.y0 + e <= ry <= room.y1 - e):
            return False                               # 옆방 · 복도 · 문턱에서는 안 보인다
    dx, dy = vx - rx, vy - ry
    if dx * dx + dy * dy > view_range * view_range:
        return False
    if fov < 2 * math.pi - 1e-6:
        off = math.atan2(math.sin(math.atan2(dy, dx) - robot_yaw), math.cos(math.atan2(dy, dx) - robot_yaw))
        if abs(off) > fov / 2:
            return False
    return not (blocked and blocked(rx, ry, vx, vy))


def segment_blocked(cells, resolution, origin, x0, y0, x1, y1, occupied=1, end_margin=0.25):
    """세계 지도에서 (x0, y0) → (x1, y1) 사이에 점유 칸이 있는가. 양 끝 end_margin [m] 는 뺀다
    (요구조자 · 로봇이 벽에 붙어 있어도 자기 칸 때문에 막히지 않게)."""
    d = math.hypot(x1 - x0, y1 - y0)
    if d <= 2 * end_margin:
        return False
    ox, oy, oyaw = origin
    c, s = math.cos(oyaw), math.sin(oyaw)
    h, w = len(cells), len(cells[0])
    n = int((d - 2 * end_margin) / (resolution * 0.5)) + 1
    for i in range(n + 1):
        t = (end_margin + (d - 2 * end_margin) * i / n) / d
        px, py = x0 + (x1 - x0) * t - ox, y0 + (y1 - y0) * t - oy
        col = int(math.floor((c * px + s * py) / resolution))
        row = h - 1 - int(math.floor((-s * px + c * py) / resolution))
        if 0 <= row < h and 0 <= col < w and cells[row][col] == occupied:
            return True
    return False
