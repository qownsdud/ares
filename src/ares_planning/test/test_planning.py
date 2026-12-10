"""astar · path_utils 테스트."""
import math
import os
import sys
import time

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from ares_planning import astar  # noqa: E402
from ares_planning.grid_map import OCCUPIED, GridMap  # noqa: E402
from ares_planning.path_utils import (  # noqa: E402
    path_length, remaining_length, resample, simplify,
)

RES = 0.05
MAPS = os.path.join(os.path.dirname(__file__), "..", "maps")


def maze():
    """6 m × 4 m 미로 (origin (-1, -2)). 벽 두 개가 번갈아 막아 S 자로 돌아가야 한다.

         y=2 ┌──────────────────────────┐
             │        │                 │
             │   S    │     │      G    │
             │        │     │           │
        y=-2 └─────────────────────────-┘
             x=-1    x=1   x=3         x=5
    """
    cells = np.zeros((80, 120), dtype=np.int8)
    g = GridMap(cells, RES, (-1.0, -2.0, 0.0))
    cells[0, :] = cells[-1, :] = cells[:, 0] = cells[:, -1] = OCCUPIED
    _, c1 = g.world_to_cell(1.0, 0.0)
    _, c2 = g.world_to_cell(3.0, 0.0)
    r_bottom_gap, _ = g.world_to_cell(0.0, -1.0)   # 벽 1: 위에서 y=-1 까지 (아래쪽 1 m 열림)
    r_top_gap, _ = g.world_to_cell(0.0, 1.0)       # 벽 2: y=1 에서 아래까지 (위쪽 1 m 열림)
    cells[:r_bottom_gap, c1:c1 + 2] = OCCUPIED
    cells[r_top_gap:, c2:c2 + 2] = OCCUPIED
    return GridMap(cells, RES, (-1.0, -2.0, 0.0)).inflate(0.2)


START, GOAL = (0.0, 0.5), (4.0, 0.0)


# --------------------------------------------------------------------------- 5. 미로
@pytest.mark.parametrize("k", [1, 2, 3])
def test_astar_finds_path_in_maze_and_all_points_free(k):
    g = maze()
    path = astar.plan(g, START, GOAL, downsample=k)
    assert path is not None
    assert path[0] == START and path[-1] == GOAL
    for p in path:
        assert g.is_free_xy(*p)
    for a, b in zip(path, path[1:]):           # 이웃 점 사이도 장애물을 지나지 않는다
        assert g.segment_free(a, b)
    # S 자로 돌아간다: 벽 1 아래(y<-1)와 벽 2 위(y>1)를 모두 지난다
    assert min(p[1] for p in path) < -1.0 and max(p[1] for p in path) > 1.0


def test_simplify_and_resample_keep_path_free():
    g = maze()
    raw = astar.plan(g, START, GOAL)
    s = simplify(raw, g)
    assert s[0] == START and s[-1] == GOAL
    assert len(s) < len(raw) / 5                 # 지그재그가 크게 줄어든다
    assert path_length(s) <= path_length(raw) + 1e-9
    for a, b in zip(s, s[1:]):
        assert g.segment_free(a, b)
    r = resample(s, 0.1)
    for p in r:
        assert g.is_free_xy(*p)


# --------------------------------------------------------------------------- 6. 막힌 지도
def test_blocked_map_returns_none():
    g = maze()
    cells = g.cells.copy()
    _, c = g.world_to_cell(2.0, 0.0)
    cells[:, c:c + 2] = OCCUPIED                 # 완전히 가로막는 벽
    blocked = GridMap(cells, RES, g.origin).inflate(0.2)
    assert astar.plan(blocked, START, GOAL) is None


def test_goal_outside_map_returns_none():
    assert astar.plan(maze(), START, (100.0, 0.0)) is None


# --------------------------------------------------------------------------- 7. 벽 모서리
def test_no_diagonal_corner_cutting():
    """대각선 두 칸만 열린 체크무늬: 모서리를 가로지르지 않으면 길이 없다."""
    cells = np.zeros((4, 4), dtype=np.int8)
    cells[1, 2] = cells[2, 1] = OCCUPIED       # (1,1) → (2,2) 는 대각선 모서리뿐
    cells[0, :] = cells[3, :] = cells[:, 0] = cells[:, 3] = OCCUPIED
    g = GridMap(cells, 1.0, (0.0, 0.0, 0.0))
    a = g.cell_to_world(1, 1)
    b = g.cell_to_world(2, 2)
    assert astar.plan(g, a, b, downsample=1, snap_radius=0.0) is None


def test_diagonal_moves_never_squeeze_between_blocked_cells():
    g = maze()
    cg = astar.CoarseGrid(g, 1)
    s = cg.from_world(*START)
    t = cg.from_world(*GOAL)
    cells = astar.search(cg, s, t)
    for (r0, c0), (r1, c1) in zip(cells, cells[1:]):
        assert max(abs(r1 - r0), abs(c1 - c0)) == 1
        if r1 != r0 and c1 != c0:                # 대각선이면 양옆 두 칸이 비어 있다
            assert cg.is_free(r0, c1) and cg.is_free(r1, c0)


def test_diagonal_cost_is_sqrt2():
    g = GridMap(np.zeros((20, 20), dtype=np.int8), 1.0)
    cg = astar.CoarseGrid(g, 1)
    cells = astar.search(cg, (15, 2), (5, 12))   # 순수 대각선 10칸
    assert len(cells) == 11
    assert all(abs(b[0] - a[0]) == 1 and abs(b[1] - a[1]) == 1 for a, b in zip(cells, cells[1:]))


# --------------------------------------------------------------------------- 시작·목표 옮기기
def test_start_and_goal_inside_inflation_are_snapped_within_half_meter():
    g, = [maze()]
    wall_x = 1.0
    start = (wall_x - 0.1, 1.5)                  # 벽 1 바로 옆 (부풀린 영역 안)
    goal = (4.5, -1.85)                          # 바깥벽 바로 옆
    assert not g.is_free_xy(*start) and not g.is_free_xy(*goal)
    path = astar.plan(g, start, goal)
    assert path is not None
    assert path[0] == start                      # 로봇 위치에서 시작
    assert g.is_free_xy(*path[1])
    assert math.dist(path[1], start) <= 0.5 + 1e-9
    assert g.is_free_xy(*path[-1])               # 목표는 가까운 빈칸으로
    assert math.dist(path[-1], goal) <= 0.5 + 1e-9


def test_goal_deep_in_wall_returns_none():
    cells = np.zeros((80, 80), dtype=np.int8)
    cells[20:60, 20:60] = OCCUPIED               # 2 m × 2 m 덩어리
    g = GridMap(cells, RES).inflate(0.2)
    assert astar.plan(g, (0.2, 0.2), (2.0, 2.0)) is None


# --------------------------------------------------------------------------- 8. resample
def _gaps(pts):
    return [math.dist(a, b) for a, b in zip(pts, pts[1:])]


@pytest.mark.parametrize("pts", [
    [(0.0, 0.0), (3.0, 0.0)],
    [(0.0, 0.0), (2.0, 0.0), (2.0, 1.53)],                 # 90° 꺾임
    [(0.0, 0.0), (1.0, 1.0), (2.2, 0.1), (2.2, -1.0)],     # 여러 번 꺾임
    [(-1.0, 0.5), (-1.0, 0.5), (0.43, 0.5)],               # 같은 점 중복
])
def test_resample_spacing_is_0_1_m(pts):
    r = resample(pts, 0.1)
    assert r[0] == pytest.approx(pts[0]) and r[-1] == pytest.approx(pts[-1])
    gaps = _gaps(r)
    for d in gaps[:-1]:
        assert d == pytest.approx(0.1, abs=0.01)
    assert 0.0 < gaps[-1] <= 0.1 + 1e-9                   # 마지막 한 칸만 짧을 수 있다


def test_resample_points_lie_on_original_path():
    pts = [(0.0, 0.0), (2.0, 0.0), (2.0, 1.5)]
    for x, y in resample(pts, 0.1):
        assert abs(y) < 1e-9 or abs(x - 2.0) < 1e-9


def test_path_length_and_remaining():
    pts = [(0.0, 0.0), (3.0, 0.0), (3.0, 4.0)]
    assert path_length(pts) == pytest.approx(7.0)
    assert remaining_length(pts, 0.0, 0.0) == pytest.approx(7.0)
    assert remaining_length(pts, 1.0, 0.3) == pytest.approx(6.0)     # 첫 구간에 투영
    assert remaining_length(pts, 3.2, 2.0) == pytest.approx(2.0)
    assert remaining_length(pts, 3.0, 4.0) == pytest.approx(0.0)


# --------------------------------------------------------------------------- 테스트 지도 · 성능
def test_bundled_test_hospital_map_plans():
    g = GridMap.load(os.path.join(MAPS, "test_hospital.yaml")).inflate(0.35)
    assert (g.width, g.height, g.resolution) == (600, 300, 0.05)
    path = astar.plan(g, (-13.5, 0.0), (10.0, 4.5))
    assert path is not None
    for a, b in zip(path, path[1:]):
        assert g.segment_free(a, b)


def big_hospital(h=836, w=1532):
    """실제 병원 지도 크기 (1532×836, 0.05 m) 의 복도 + 방 지도 (성능 확인용)."""
    cells = np.zeros((h, w), dtype=np.int8)
    cells[:4, :] = cells[-4:, :] = cells[:, :4] = cells[:, -4:] = OCCUPIED
    mid = h // 2
    for wall in (mid - 30, mid + 30):            # 복도 폭 3 m
        cells[wall:wall + 4, :] = OCCUPIED
    for x in range(150, w - 100, 150):          # 7.5 m 간격 칸막이
        cells[:mid - 30, x:x + 4] = OCCUPIED
        cells[mid + 34:, x:x + 4] = OCCUPIED
    for x in range(4, w - 4, 150):              # 방마다 문 1 m (20칸)
        for wall in (mid - 30, mid + 30):
            cells[wall:wall + 4, x + 60:x + 80] = 0
    return GridMap(cells, RES, (-10.0, -20.0, 0.0)).inflate(0.35)


def test_large_map_plans_within_2_seconds():
    g = big_hospital()
    cg = astar.CoarseGrid(g, 2)
    start = g.cell_to_world(60, 40)              # 왼쪽 위 방
    goal = g.cell_to_world(g.height - 60, g.width - 40)   # 오른쪽 아래 방
    t = time.perf_counter()
    path = astar.plan(g, start, goal, coarse=cg)
    dt = time.perf_counter() - t
    assert path is not None
    assert dt < 2.0, f"계획 {dt:.2f}s"
