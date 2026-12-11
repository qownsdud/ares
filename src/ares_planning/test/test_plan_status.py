"""plan_status: 시작점·목표 검사, follow_status 중계 규칙."""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from ares_planning import plan_status as ps  # noqa: E402
from ares_planning.grid_map import FREE, OCCUPIED, UNKNOWN, GridMap  # noqa: E402


def small_map():
    """2 m × 1 m (origin (0, 0), 0.1 m/칸). 가운데 x 1.0~1.1 은 벽, 오른쪽 위 칸은 미지."""
    cells = np.full((10, 20), FREE, dtype=np.int8)
    cells[:, 10] = OCCUPIED
    cells[0, 19] = UNKNOWN            # 이미지 row 0 = 맨 위 → y 0.9~1.0, x 1.9~2.0
    return GridMap(cells, 0.1, (0.0, 0.0, 0.0)).inflate(0.15)


def test_raw_state():
    g = small_map()
    assert g.raw_state_xy(0.5, 0.5) == "free"
    assert g.raw_state_xy(1.05, 0.5) == "occupied"
    assert g.raw_state_xy(1.95, 0.95) == "unknown"
    assert g.raw_state_xy(-0.1, 0.5) == "outside"
    assert g.raw_state_xy(0.5, 1.01) == "outside"
    # 부풀린 영역 (벽에서 0.1 m) 은 원래 지도 기준으로는 빈칸 → A* 가 옮겨서 계획
    assert g.raw_state_xy(0.95, 0.5) == "free" and not g.is_free_xy(0.95, 0.5)


def test_endpoint_problem():
    g = small_map()
    assert ps.endpoint_problem(g, (0.5, 0.5), (0.2, 0.2)) is None
    assert "목표" in ps.endpoint_problem(g, (0.5, 0.5), (1.05, 0.5))
    assert "벽" in ps.endpoint_problem(g, (0.5, 0.5), (1.05, 0.5))
    assert "미지" in ps.endpoint_problem(g, (0.5, 0.5), (1.95, 0.95))
    assert "지도 밖" in ps.endpoint_problem(g, (0.5, 0.5), (5.0, 0.5))
    assert "출발점" in ps.endpoint_problem(g, (1.05, 0.5), (0.2, 0.2))
    assert "출발점" in ps.endpoint_problem(g, (-3.0, 0.5), (0.2, 0.2))


def test_relay_ignores_before_arm():
    r = ps.FollowRelay()
    assert r.on_follow_status("FOLLOWING") is None
    assert r.on_follow_status("ARRIVED") is None


def test_relay_normal_sequence():
    r = ps.FollowRelay()
    r.arm()
    assert r.on_follow_status("FOLLOWING") == ps.FOLLOWING
    assert r.on_follow_status("FOLLOWING") is None          # 20 Hz 반복은 한 번만
    assert r.on_follow_status("ROTATING") is None           # ROTATING 도 FOLLOWING
    assert r.on_follow_status("ARRIVED") == ps.ARRIVED
    assert r.on_follow_status("FOLLOWING") is None          # 끝난 뒤에는 다음 경로까지 무시


def test_relay_drops_stale_arrived_from_previous_plan():
    r = ps.FollowRelay()
    r.arm()
    assert r.on_follow_status("ARRIVED") is None            # 새 경로 전 것 (FOLLOWING 아직 못 봄)
    assert r.on_follow_status("FOLLOWING") == ps.FOLLOWING
    assert r.on_follow_status("FAILED") == ps.FAILED


def test_relay_disarm_and_unknown_values():
    r = ps.FollowRelay()
    r.arm()
    assert r.on_follow_status("IDLE") is None
    assert r.on_follow_status(" FOLLOWING \n") == ps.FOLLOWING
    r.disarm()                                                # NO_PATH 뒤 늦게 온 값
    assert r.on_follow_status("ARRIVED") is None
