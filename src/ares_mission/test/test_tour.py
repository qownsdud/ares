import itertools
import math
import os
import random

import pytest

from ares_mission import tour


def brute(first, n, d, home):
    rest = [i for i in range(n) if i != first]
    return min(([first] + list(p) for p in itertools.permutations(rest)),
               key=lambda o: tour.tour_length(o, d, home))


def test_line_goes_outward_then_back():
    # 기지 x=0, 방 x=1..4 일렬, 첫 방 x=2.
    # 2→1→3→4→기지 = 1+2+1+4 = 8 보다 2→3→4→1→기지 = 1+1+3+1 = 6 이 짧다 (먼 쪽을 먼저, 돌아오며 1)
    rooms = [(1, 0), (2, 0), (3, 0), (4, 0)]
    order = tour.plan_order(1, rooms, (0, 0))
    d = tour.distance_matrix(rooms + [(0, 0)], tour.straight)
    assert order[0] == 1 and order[-1] == 0          # 기지에 가장 가까운 방을 마지막에
    assert tour.tour_length(order, d, 4) == pytest.approx(6.0)


@pytest.mark.parametrize('seed', range(20))
def test_held_karp_matches_brute_force(seed):
    rng = random.Random(seed)
    n = rng.randint(2, 7)
    pts = [(rng.uniform(-20, 20), rng.uniform(-20, 20)) for _ in range(n + 1)]
    d = tour.distance_matrix(pts, tour.straight)
    first = rng.randrange(n)
    order = tour.best_order(first, n, d, n)
    assert order[0] == first and sorted(order) == list(range(n))
    assert tour.tour_length(order, d, n) == pytest.approx(tour.tour_length(brute(first, n, d, n), d, n))


def test_many_rooms_uses_heuristic_and_visits_all():
    rng = random.Random(1)
    n = tour.MAX_EXACT + 3
    pts = [(rng.uniform(0, 50), rng.uniform(0, 50)) for _ in range(n + 1)]
    d = tour.distance_matrix(pts, tour.straight)
    order = tour.best_order(5, n, d, n)
    assert order[0] == 5 and sorted(order) == list(range(n))
    # 근사라도 랜덤 순서보다는 훨씬 짧다
    rand = [5] + rng.sample([i for i in range(n) if i != 5], n - 1)
    assert tour.tour_length(order, d, n) < tour.tour_length(rand, d, n)


def test_single_room():
    assert tour.plan_order(0, [(3, 3)], (0, 0)) == [0]


def test_unreachable_falls_back_to_straight():
    d = tour.distance_matrix([(0, 0), (3, 4)], lambda a, b: None)
    assert d[0][1] == pytest.approx(5.0)


def test_path_distance_goes_around_wall():
    np = pytest.importorskip('numpy')
    from ares_planning.grid_map import FREE, OCCUPIED, GridMap
    cells = np.full((60, 60), FREE, dtype=np.int8)
    cells[0:50, 30] = OCCUPIED            # 이미지 위쪽에서 내려온 벽: 아래 (y 작은 쪽) 로 돌아가야 한다
    g = GridMap(cells, 0.1, (0.0, 0.0, 0.0))
    dist = tour.path_distance(g, inflation=0.1, downsample=1)
    a, b = (1.5, 4.0), (4.5, 4.0)
    v = dist(a, b)
    assert v is not None and v > tour.straight(a, b) + 2.0


HOSPITAL = os.path.join(os.path.dirname(__file__), '..', 'maps', 'carter_hospital_navigation.yaml')


def test_hospital_order_is_shorter_than_config_order():
    pytest.importorskip('ares_planning')
    import yaml
    from ares_planning.grid_map import GridMap
    cfg = os.path.join(os.path.dirname(__file__), '..', 'config', 'mission_carter_hospital.yaml')
    with open(cfg, encoding='utf-8') as f:
        p = yaml.safe_load(f)['mission_fsm']['ros__parameters']
    w = p['explore_waypoints']
    rooms = [(w[i], w[i + 1]) for i in range(0, len(w), 3)]
    home = tuple(p['robot1_home'][:2])
    dist = tour.path_distance(GridMap.load(HOSPITAL))
    d = tour.distance_matrix(rooms + [home], dist)
    n = len(rooms)
    assert all(math.isfinite(v) for row in d for v in row)
    for first in range(n):
        order = tour.best_order(first, n, d, n)
        assert order[0] == first and sorted(order) == list(range(n))
    # 설정 순서 (첫 방 0) 보다 길지 않다
    assert tour.tour_length(tour.best_order(0, n, d, n), d, n) <= tour.tour_length(list(range(n)), d, n) + 1e-6
