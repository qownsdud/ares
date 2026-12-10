"""경로 추종 핵심 로직 (ROS 없이 테스트 가능한 순수 파이썬).

입력: 경로(점 목록), 로봇 현재 위치 (x, y, yaw)
출력: 속도 명령 (vx, wz)과 상태

한 번 호출 = 한 번의 제어 주기(예: 1/20초).
"""
import math
from dataclasses import dataclass, field


@dataclass
class FollowerParams:
    lookahead: float = 0.8          # 앞쪽 목표점까지 거리 [m]
    max_vx: float = 0.8             # 최대 전진 속도 [m/s] (정책 학습 범위 1.0 안쪽)
    min_vx: float = 0.15            # 감속해도 이보다는 빠르게 (너무 느리면 Go2가 제자리걸음)
    max_wz: float = 1.0             # 최대 회전 속도 [rad/s]
    rotate_in_place_deg: float = 60.0   # 방향 차이가 이보다 크면 제자리 회전 먼저
    k_rotate: float = 1.5           # 제자리 회전 게인 (wz = k * 각도차)
    goal_tolerance: float = 0.3     # 도착 판정 거리 [m] (성공 기준)
    slowdown_dist: float = 1.0      # 목표까지 이 거리부터 감속 [m]


@dataclass
class FollowerResult:
    vx: float
    wz: float
    status: str                     # "FOLLOWING" | "ROTATING" | "ARRIVED" | "NO_PATH"
    target: tuple | None = None     # 고른 앞쪽 목표점 (디버그 · 시각화용)
    heading_error_deg: float = 0.0
    dist_to_goal: float = 0.0


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def to_robot_frame(px, py, rx, ry, ryaw):
    """세상 좌표의 점 (px, py)를 로봇 기준 좌표로 바꾼다. x = 앞, y = 왼쪽."""
    dx, dy = px - rx, py - ry
    c, s = math.cos(-ryaw), math.sin(-ryaw)
    return c * dx - s * dy, s * dx + c * dy


@dataclass
class PurePursuit:
    params: FollowerParams = field(default_factory=FollowerParams)
    path: list = field(default_factory=list)
    _progress: int = 0               # 경로에서 어디까지 왔는지 (뒤로 돌아가지 않게)

    def set_path(self, points):
        """새 경로를 받는다. points = [(x, y), ...] (지도 좌표)."""
        self.path = [(float(x), float(y)) for x, y in points]
        self._progress = 0

    def _closest_index(self, rx, ry):
        # 지금까지 온 지점 이후에서만 가장 가까운 점을 찾는다
        best_i, best_d = self._progress, float("inf")
        for i in range(self._progress, len(self.path)):
            d = math.hypot(self.path[i][0] - rx, self.path[i][1] - ry)
            if d < best_d:
                best_i, best_d = i, d
        self._progress = best_i
        return best_i

    def _lookahead_point(self, rx, ry):
        # 가장 가까운 점부터 앞으로 가며, 로봇에서 lookahead 이상 떨어진 첫 점
        start = self._closest_index(rx, ry)
        for i in range(start, len(self.path)):
            if math.hypot(self.path[i][0] - rx, self.path[i][1] - ry) >= self.params.lookahead:
                return self.path[i]
        return self.path[-1]          # 끝에 가까우면 마지막 점

    def compute(self, rx, ry, ryaw):
        """제어 한 주기. 현재 위치를 넣으면 속도 명령을 돌려준다."""
        p = self.params
        if not self.path:
            return FollowerResult(0.0, 0.0, "NO_PATH")

        gx, gy = self.path[-1]
        dist_goal = math.hypot(gx - rx, gy - ry)

        # 1) 도착?
        if dist_goal < p.goal_tolerance:
            return FollowerResult(0.0, 0.0, "ARRIVED", (gx, gy), 0.0, dist_goal)

        # 2) 앞쪽 목표점을 로봇 기준으로
        tx, ty = self._lookahead_point(rx, ry)
        xr, yr = to_robot_frame(tx, ty, rx, ry, ryaw)
        heading_err = math.atan2(yr, xr)               # 목표점이 몇 도 옆에 있나
        err_deg = math.degrees(heading_err)

        # 3) 방향이 많이 틀어졌으면 제자리 회전
        if abs(err_deg) > p.rotate_in_place_deg:
            wz = clamp(p.k_rotate * heading_err, -p.max_wz, p.max_wz)
            return FollowerResult(0.0, wz, "ROTATING", (tx, ty), err_deg, dist_goal)

        # 4) 전진 속도: 목표 가까우면 감속, 방향이 틀어진 만큼도 감속
        vx = p.max_vx
        if dist_goal < p.slowdown_dist:
            vx *= dist_goal / p.slowdown_dist
        vx *= max(0.0, math.cos(heading_err))
        vx = clamp(vx, p.min_vx, p.max_vx)

        # 5) Pure Pursuit 곡률 → 회전 속도
        ld = math.hypot(xr, yr)
        curvature = 2.0 * yr / (ld * ld) if ld > 1e-6 else 0.0
        wz = clamp(vx * curvature, -p.max_wz, p.max_wz)

        return FollowerResult(vx, wz, "FOLLOWING", (tx, ty), err_deg, dist_goal)
