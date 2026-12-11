"""plan_status (std_msgs/String) 값과 규칙 (ROS 없이 테스트 가능).

    PLANNING  goal 을 받아 계획 중
    NO_PATH   경로 없음 (지도·위치 없음, 시작점·목표가 벽 / 미지 칸 / 지도 밖, 막힘)
    FOLLOWING ares_control 이 추종 중 (follow_status FOLLOWING · ROTATING)
    ARRIVED   도착 (follow_status ARRIVED)
    FAILED    추종 실패 (follow_status FAILED: 진전 없음 등)

plan_status 는 path_planner 만 발행한다. FOLLOWING / ARRIVED / FAILED 는 path_follower 의
follow_status 를 FollowRelay 로 걸러서 다시 낸다 (발행자가 하나라 순서가 꼬이지 않는다).
"""
PLANNING = "PLANNING"
NO_PATH = "NO_PATH"
FOLLOWING = "FOLLOWING"
ARRIVED = "ARRIVED"
FAILED = "FAILED"
ALL = (PLANNING, NO_PATH, FOLLOWING, ARRIVED, FAILED)

_FOLLOW_MAP = {"FOLLOWING": FOLLOWING, "ROTATING": FOLLOWING, "ARRIVED": ARRIVED, "FAILED": FAILED}

_STATE_TEXT = {"outside": "지도 밖", "occupied": "벽", "unknown": "미지 칸"}


def endpoint_problem(grid, start_xy, goal_xy):
    """시작점·목표가 원래 지도에서 벽 / 미지 칸 / 지도 밖이면 이유 문자열, 괜찮으면 None."""
    for name, (x, y) in (("목표", goal_xy), ("출발점", start_xy)):
        state = grid.raw_state_xy(x, y)
        if state != "free":
            return f"{name} ({x:.2f}, {y:.2f}) 가 {_STATE_TEXT[state]}입니다"
    return None


class FollowRelay:
    """follow_status → plan_status 중계 규칙.

    - 경로를 보낸 뒤(arm)에만 중계하고, ARRIVED / FAILED 뒤에는 다음 경로까지 멈춘다.
    - 새 경로 뒤에는 FOLLOWING 을 먼저 봐야 ARRIVED / FAILED 를 믿는다
      (이전 경로의 늦게 온 ARRIVED 를 거른다. path_follower 는 새 경로를 받자마자 FOLLOWING 을 낸다).
    - 같은 값이 계속 오면 (20 Hz) 한 번만 낸다.
    """

    def __init__(self):
        self.armed = False
        self.seen_following = False
        self.last = None

    def arm(self):
        self.armed, self.seen_following, self.last = True, False, None

    def disarm(self):
        self.armed = False

    def on_follow_status(self, raw):
        """반환: 발행할 plan_status 또는 None."""
        status = _FOLLOW_MAP.get(raw.strip())
        if not self.armed or status is None:
            return None
        if status == FOLLOWING:
            self.seen_following = True
        elif not self.seen_following:
            return None
        if status == self.last:
            return None
        self.last = status
        if status in (ARRIVED, FAILED):
            self.armed = False
        return status
