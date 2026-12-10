"""ui_mock 지도와 고정 시나리오 테스트."""

import math

from ares_ui import mission_states as ms
from ares_ui.hospital_map import build_hospital_map, OCCUPIED
from ares_ui.mock_scenario import (
    MockScenario, remove_loops, SEARCH_POINTS, START_R1, START_R2,
    VIA_POINTS, VICTIM_POSITIONS,
)
from ares_ui.ui_model import VictimTracker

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


def test_victim_tracker_numbers_and_matching():
    tr = VictimTracker(match_dist=1.0)
    new = tr.update([(1.0, 1.0)], 't1')
    assert [v.vid for v in new] == [1]
    assert tr.update([(1.2, 1.1)], 't2') == []          # 같은 사람
    assert tr.victims[0].first_seen == 't1'
    assert tr.victims[0].x == 1.2
    new = tr.update([(1.2, 1.1), (5.0, 5.0)], 't3')
    assert [v.vid for v in new] == [2]
    assert tr.update([], 't4') == [] and len(tr.victims) == 2
