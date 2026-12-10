"""관제 UI 가 들고 있는 데이터 모델 (ROS / Qt 비의존)."""

from dataclasses import dataclass, field
import math


@dataclass
class RobotData:
    """콜백이 채우고 화면 타이머가 읽는 로봇 한 대의 최신 값."""

    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0
    speed: float = 0.0
    has_pose: bool = False
    last_rx: float = None          # time.monotonic() 기준 마지막 odom 수신 시각
    plan: list = field(default_factory=list)    # [(x, y), ...]
    trail: list = field(default_factory=list)   # [(x, y), ...]

    def is_connected(self, now, timeout):
        return self.last_rx is not None and (now - self.last_rx) <= timeout


@dataclass
class Victim:
    vid: int
    x: float
    y: float
    first_seen: str


class VictimTracker:
    """PoseArray 로 들어오는 요구조자 위치에 번호를 붙여 관리한다.

    PoseArray 에는 ID 가 없으므로, 이미 아는 요구조자와 match_dist 이내면
    같은 사람으로 보고 위치만 갱신한다. 그 외에는 새 번호를 붙인다.
    """

    def __init__(self, match_dist=1.0):
        self.match_dist = match_dist
        self.victims = []

    def update(self, positions, stamp_text):
        """새로 발견된 Victim 목록을 돌려준다."""
        new = []
        used = set()
        for x, y in positions:
            best = None
            best_d = self.match_dist
            for v in self.victims:
                if v.vid in used:
                    continue
                d = math.hypot(v.x - x, v.y - y)
                if d <= best_d:
                    best, best_d = v, d
            if best is None:
                best = Victim(len(self.victims) + 1, x, y, stamp_text)
                self.victims.append(best)
                new.append(best)
            else:
                best.x, best.y = x, y
            used.add(best.vid)
        return new
