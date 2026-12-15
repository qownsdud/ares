import math

import numpy as np

from ares_mission.fake_mapper import FREE, OCCUPIED, UNKNOWN, MapperGrid


def grid():
    # 10 m x 10 m, 0.1 m/칸, 원점 (-5, -5)
    return MapperGrid(100, 100, 0.1, -5.0, -5.0)


def cell(g, x, y):
    return g.data[int(math.floor((y - g.oy) / g.res)), int(math.floor((x - g.ox) / g.res))]


def test_starts_unknown():
    g = grid()
    assert (g.data == UNKNOWN).all()


def test_hit_beam_free_then_wall():
    g = grid()
    # 로봇 (0, 0) 에서 +x 쪽 광선 하나가 3 m 에 맞음
    g.integrate(0.0, 0.0, 0.0, [0.0], [3.0], 8.0)
    assert cell(g, 1.0, 0.0) == FREE
    assert cell(g, 2.8, 0.0) == FREE
    assert cell(g, 3.0, 0.0) == OCCUPIED
    assert cell(g, 4.0, 0.0) == UNKNOWN           # 벽 너머는 모름
    assert cell(g, 0.0, 1.0) == UNKNOWN           # 광선이 안 간 곳은 모름


def test_rows_follow_y_up_and_yaw():
    g = grid()
    # yaw 90° 로봇의 정면(0 rad) = +y 방향. row 0 = 맨 아래이므로 y 가 크면 row 가 크다
    g.integrate(0.0, 0.0, math.pi / 2, [0.0], [2.0], 8.0)
    assert cell(g, 0.0, 2.0) == OCCUPIED
    assert cell(g, 0.0, -2.0) == UNKNOWN
    rows, _ = np.nonzero(g.data == OCCUPIED)
    assert rows[0] == int(math.floor((2.0 + 5.0) / 0.1))


def test_no_hit_free_to_max_and_wall_stays():
    g = grid()
    g.integrate(0.0, 0.0, 0.0, [0.0], [3.0], 8.0)
    g.integrate(0.0, 0.0, 0.0, [0.0], [float('inf')], 4.0)   # 못 맞힘 → 4 m 까지 빈칸
    assert cell(g, 3.0, 0.0) == OCCUPIED                    # 한 번 본 벽은 안 지운다
    assert cell(g, 3.5, 0.0) == FREE
    assert cell(g, 4.5, 0.0) == UNKNOWN


def test_out_of_bounds_ignored_and_reset():
    g = grid()
    g.integrate(4.5, 4.5, 0.0, [0.0], [3.0], 8.0)             # 벽이 지도 밖
    assert (g.data == OCCUPIED).sum() == 0
    g.mark_footprint(0.0, 0.0, 0.35)
    free, occ, unk = g.counts()
    assert free > 0 and occ == 0 and unk == 100 * 100 - free
    g.reset()
    assert (g.data == UNKNOWN).all()


# ---- reveal: 보인 곳에 미리 아는 지도를 그대로 드러낸다 ----------------------------------

def walled_prior():
    """10 x 10 m, 0.1 m/칸. x = 2 m 에 세로 벽 (y -5 ~ 5), 나머지 빈칸"""
    prior = np.zeros((100, 100), dtype=np.int8)
    prior[:, 70] = OCCUPIED                       # col 70 = x 2.0 ~ 2.1
    return prior


def full_scan(n=360):
    return -math.pi, 2 * math.pi / n, n


def test_reveal_copies_prior_inside_view_and_wall_itself():
    g = MapperGrid(100, 100, 0.1, -5.0, -5.0, prior=walled_prior())
    amin, inc, n = full_scan()
    ang = amin + inc * np.arange(n)
    # 로봇 (0, 0): +x 쪽 광선만 벽까지 2 m, 나머지 방향은 1 m 에서 막혔다고 하자
    ranges = np.where(np.abs(ang) < math.radians(20), 2.0 / np.cos(ang), 1.0)
    g.reveal(0.0, 0.0, 0.0, amin, inc, ranges, 8.0)
    assert cell(g, 1.5, 0.0) == FREE
    assert cell(g, 2.05, 0.0) == OCCUPIED          # 벽 칸 자체도 드러남 (공식 지도 값)
    assert cell(g, 2.05, 0.5) == OCCUPIED          # 광선 사이 칸도 빈틈 없이
    assert cell(g, 3.0, 0.0) == UNKNOWN            # 벽 너머는 모름
    assert cell(g, 0.0, 2.0) == UNKNOWN            # 1 m 에서 막힌 방향


def test_reveal_respects_yaw_and_fov():
    g = MapperGrid(100, 100, 0.1, -5.0, -5.0, prior=walled_prior())
    # 앞쪽 90° 만 보는 LiDAR, 로봇은 +y 를 봄 → +y 쪽만 드러남
    n = 91
    inc = math.radians(1.0)
    g.reveal(0.0, 0.0, math.pi / 2, -math.radians(45), inc, np.full(n, np.inf), 3.0)
    assert cell(g, 0.0, 2.0) == FREE
    assert cell(g, 0.0, -2.0) == UNKNOWN
    assert cell(g, 2.5, 0.0) == UNKNOWN


def test_reveal_needs_prior():
    g = grid()
    try:
        g.reveal(0.0, 0.0, 0.0, -math.pi, 0.1, [1.0], 8.0)
    except ValueError:
        return
    raise AssertionError('prior 없이 reveal 은 오류여야 한다')


def test_reveal_matches_official_hospital_map():
    """실제 공식 병원 지도 + 가짜 LiDAR: 드러난 칸은 공식 지도와 같고, 로봇 둘레는 빈틈이 없다"""
    import os
    from ares_mission.lidar_sim import scan
    from ares_planning.grid_map import GridMap
    here = os.path.dirname(os.path.abspath(__file__))
    world = GridMap.load(os.path.join(here, '..', 'maps', 'carter_hospital_navigation.yaml'))
    # GridMap 은 이미지 순서 (row 0 = 위) · FREE 0 / OCCUPIED 1 / UNKNOWN -1 → OccupancyGrid 순서로
    prior = np.flipud(np.where(world.cells == 1, OCCUPIED, np.where(world.cells == 0, FREE, UNKNOWN))).astype(np.int8)
    ox, oy = world.origin[0], world.origin[1]
    g = MapperGrid(world.width, world.height, world.resolution, ox, oy, prior=prior)
    x, y, yaw = 3.4, 1.25, 0.3                     # 정찰로봇 기지 근처 복도
    angles, ranges = scan(world.cells, world.resolution, world.origin, x, y, yaw, num_beams=360, range_max=8.0)
    g.reveal(x, y, yaw, float(angles[0]), float(angles[1] - angles[0]), ranges, 8.0)
    seen = g.data != UNKNOWN
    assert seen.sum() > 2000
    hits = np.isfinite(ranges) & (ranges < 8.0)
    a = yaw + angles[hits]
    hr, hc = g._cells(x + np.cos(a) * ranges[hits], y + np.sin(a) * ranges[hits])
    other = np.ones_like(seen)
    other[hr, hc] = False                          # 맞힌 점 (언제나 벽) 은 빼고
    assert (g.data[seen & other] == prior[seen & other]).all()
    # 로봇 둘레 1 m 는 (공식 지도가 빈칸인 곳) 전부 드러남 = 광선 사이 빈틈 없음
    r0 = int((y - oy) / world.resolution)
    c0 = int((x - ox) / world.resolution)
    win = slice(r0 - 20, r0 + 21), slice(c0 - 20, c0 + 21)
    yy, xx = np.mgrid[-20:21, -20:21]
    disk = (yy ** 2 + xx ** 2) <= 20 ** 2
    assert (g.data[win][disk & (prior[win] == FREE)] == FREE).all()
