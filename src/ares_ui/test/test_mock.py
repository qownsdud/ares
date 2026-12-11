"""ui_mock 지도와 고정 시나리오 테스트."""

import math

import pytest

from ares_ui import mission_states as ms
from ares_ui.hospital_map import build_hospital_map, OCCUPIED
from ares_ui.mock_scenario import (
    MockScenario, remove_loops, SEARCH_POINTS, START_R1, START_R2,
    VIA_POINTS, VICTIM_POSITIONS,
)

DT = 0.05


def value_at(geom, grid, x, y):
    return grid[geom.cell_index(x, y)]


def test_map_size_and_layout():
    geom, grid = build_hospital_map()
    assert (geom.width, geom.height) == (800, 400)
    assert len(grid) == 800 * 400
    assert value_at(geom, grid, -19.95, 0.0) == OCCUPIED     # 바깥벽
    assert value_at(geom, grid, 0.0, 0.0) == 0               # 복도
    assert value_at(geom, grid, -5.0, 1.5) == OCCUPIED       # 복도 벽
    assert value_at(geom, grid, -10.0, 1.5) == 0             # 문
    assert value_at(geom, grid, 0.0, 5.0) == OCCUPIED        # 칸막이
    assert value_at(geom, grid, -6.0, 0.9) == OCCUPIED       # 잔해
    for p in SEARCH_POINTS + VICTIM_POSITIONS + (START_R1, START_R2):
        assert value_at(geom, grid, *p) == 0


def run(scn, limit=600.0, on_step=None):
    states = [scn.state]
    t = 0.0
    while scn.running and t < limit:
        scn.step(DT)
        t += DT
        if scn.state != states[-1]:
            states.append(scn.state)
        if on_step:
            on_step(scn)
    return states


def test_scenario_state_sequence():
    scn = MockScenario()
    ok, _ = scn.start()
    assert ok
    states = run(scn)
    assert states == [ms.DISPATCH_R1, ms.SEARCHING, ms.VICTIM_FOUND,
                      ms.DISPATCH_R2, ms.DELIVERING, ms.RETURNING, ms.DONE]
    assert scn.found == list(VICTIM_POSITIONS)
    assert math.dist(scn.r1.position, START_R1) < 1e-6
    assert math.dist(scn.r2.position, START_R2) < 1e-6


def test_scenario_is_deterministic():
    a, b = MockScenario(), MockScenario()
    a.start()
    b.start()
    for _ in range(3000):
        a.step(DT)
        b.step(DT)
        assert a.state == b.state
        assert a.r1.position == b.r1.position
        assert a.r2.position == b.r2.position


def test_robots_never_enter_walls_and_r2_reaches_victim():
    geom, grid = build_hospital_map()
    scn = MockScenario()
    scn.start()
    closest = [float('inf')]
    visited_points = set()

    def check(s):
        for r in (s.r1, s.r2):
            assert value_at(geom, grid, r.x, r.y) == 0, (s.state, r.position)
        closest[0] = min(closest[0], math.dist(s.r2.position, VICTIM_POSITIONS[0]))
        for i, p in enumerate(SEARCH_POINTS):
            if math.dist(s.r1.position, p) < 1e-6:
                visited_points.add(i)

    run(scn, on_step=check)
    assert closest[0] <= 1.0
    assert visited_points == {0, 1, 2}


def test_speed_is_respected():
    scn = MockScenario(speed=0.5)
    scn.start()
    for _ in range(20):
        prev = scn.r1.position
        scn.step(DT)
        assert math.dist(prev, scn.r1.position) <= 0.5 * DT + 1e-9
    assert abs(scn.r1.v - 0.5) < 1e-9


def test_stop_freezes_and_start_resumes():
    scn = MockScenario()
    scn.start()
    for _ in range(100):
        scn.step(DT)
    ok, _ = scn.stop()
    assert ok and scn.state == ms.IDLE
    pos = scn.r1.position
    for _ in range(100):
        scn.step(DT)
    assert scn.r1.position == pos and scn.r1.v == 0.0
    ok, _ = scn.start()
    assert ok and scn.state == ms.DISPATCH_R1
    scn.step(DT)
    assert scn.r1.position != pos


def test_start_while_running_is_rejected():
    scn = MockScenario()
    assert scn.start()[0]
    assert not scn.start()[0]


def test_remove_loops_cuts_dead_end_detour():
    # (0,0) -> (5,0) -> (5,3) 들렀다 (5,0) 복귀 -> (10,0)
    pts = [(x * 0.2, 0.0) for x in range(26)]
    pts += [(5.0, y * 0.2) for y in range(1, 16)]
    pts += [(5.0, 3.0 - y * 0.2) for y in range(1, 16)]
    pts += [(5.0 + x * 0.2, 0.0) for x in range(1, 26)]
    out = remove_loops(pts)
    assert max(p[1] for p in out) < 0.5
    assert out[0] == (0.0, 0.0) and out[-1] == pts[-1]


def test_via_points_match_search_points():
    assert len(VIA_POINTS) == len(SEARCH_POINTS) == 3


def _run(scn, seconds, dt=0.05):
    for _ in range(int(seconds / dt)):
        scn.step(dt)


def test_manual_goal_moves_straight_and_turns():
    scn = MockScenario(speed=1.0)
    ok, msg = scn.set_goal(-14.0, 0.0, math.pi / 2)
    assert ok and '직선' in msg
    assert scn.r1.plan() == [(-18.0, 0.0), (-14.0, 0.0)]   # 화면에 점선으로 보일 경로
    _run(scn, 2.0)
    assert scn.r1.x == pytest.approx(-16.0, abs=1e-6) and scn.r1.v == pytest.approx(1.0)
    _run(scn, 4.0)   # 도착 (2초) + 90° 회전 (약 1초)
    assert (scn.r1.x, scn.r1.y) == pytest.approx((-14.0, 0.0))
    assert scn.r1.yaw == pytest.approx(math.pi / 2)
    assert scn.manual_goal is None and scn.r1.v == 0.0
    assert scn.state == ms.IDLE
    assert scn.r2.position == START_R2      # 2호기는 그대로


def test_manual_goal_aborts_running_scenario_and_stop_cancels():
    scn = MockScenario(speed=1.0)
    scn.start()
    _run(scn, 3.0)
    ok, msg = scn.set_goal(-12.0, -1.0, 0.0)
    assert ok and '중단' in msg
    assert not scn.running and scn.state == ms.IDLE
    _run(scn, 1.0)
    pos = scn.r1.position
    assert scn.stop() == (True, '수동 이동을 멈췄습니다')
    _run(scn, 1.0)
    assert scn.r1.position == pos and scn.r1.v == 0.0
    ok, _ = scn.start()                      # 출동하면 시나리오를 처음부터
    assert ok and scn.state == ms.DISPATCH_R1 and scn.r1.position == START_R1


def test_manual_goal_rejects_invalid_values():
    scn = MockScenario()
    assert scn.set_goal(float('nan'), 0.0, 0.0)[0] is False
    assert scn.manual_goal is None
