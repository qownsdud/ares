"""탐색 순서 정하기 (ROS 없이 테스트 가능한 순수 파이썬).

첫 방은 정해 두고 (랜덤이든 설정 첫 번째든), 나머지 방은 '첫 방 → 나머지 전부 → 기지 복귀'
총 이동 거리가 가장 짧은 순서로 돈다.

- 거리는 지도 위 A* 경로 길이 (벽을 돌아가는 실제 거리). 지도가 없거나 길이 안 나오면 직선 거리.
- 방이 MAX_EXACT 개 이하면 Held-Karp (모든 경우를 따지는 동적 계획법) 로 정확한 최적,
  넘으면 가까운 곳부터 + 2-opt 다듬기로 근사한다.
"""
import math

MAX_EXACT = 12


def straight(a, b):
    return math.hypot(b[0] - a[0], b[1] - a[1])


def distance_matrix(points, dist):
    """points 사이 거리표. dist(a, b) 가 None 이면 직선 거리로 대신한다. 대칭으로 가정."""
    n = len(points)
    d = [[0.0] * n for _ in range(n)]
    for i in range(n):
        for j in range(i + 1, n):
            v = dist(points[i], points[j])
            if v is None or not math.isfinite(v):
                v = straight(points[i], points[j])
            d[i][j] = d[j][i] = float(v)
    return d


def tour_length(order, d, home):
    """order (방 번호들) 를 돈 뒤 home 으로 돌아오는 거리. 기지 → 첫 방은 순서와 무관해 뺀다."""
    total = sum(d[a][b] for a, b in zip(order, order[1:]))
    return total + (d[order[-1]][home] if order else 0.0)


def best_order(first, n, d, home):
    """방 0..n-1 중 first 부터 시작해 모두 돌고 home(거리표 번호) 으로 돌아오는 가장 짧은 순서."""
    rest = [i for i in range(n) if i != first]
    if not rest:
        return [first]
    if len(rest) <= MAX_EXACT:
        return _held_karp(first, rest, d, home)
    return _two_opt(_nearest(first, rest, d), d, home)


def _held_karp(first, rest, d, home):
    m = len(rest)
    full = (1 << m) - 1
    # cost[mask][j]: first 에서 출발해 mask 의 방을 모두 돌고 rest[j] 에서 끝나는 최소 거리
    cost = [[math.inf] * m for _ in range(1 << m)]
    prev = [[-1] * m for _ in range(1 << m)]
    for j in range(m):
        cost[1 << j][j] = d[first][rest[j]]
    for mask in range(1, full + 1):
        row = cost[mask]
        for j in range(m):
            c = row[j]
            if c == math.inf or not mask & (1 << j):
                continue
            for k in range(m):
                if mask & (1 << k):
                    continue
                nm = mask | (1 << k)
                v = c + d[rest[j]][rest[k]]
                if v < cost[nm][k]:
                    cost[nm][k] = v
                    prev[nm][k] = j
    last = min(range(m), key=lambda j: cost[full][j] + d[rest[j]][home])
    order, mask, j = [], full, last
    while j != -1:
        order.append(rest[j])
        mask, j = mask & ~(1 << j), prev[mask][j]
    return [first] + order[::-1]


def _nearest(first, rest, d):
    order, left = [first], set(rest)
    while left:
        nxt = min(left, key=lambda k: d[order[-1]][k])
        order.append(nxt)
        left.remove(nxt)
    return order


def _two_opt(order, d, home):
    best, improved = order, True
    while improved:
        improved = False
        for i in range(1, len(best) - 1):
            for j in range(i + 1, len(best)):
                cand = best[:i] + best[i:j + 1][::-1] + best[j + 1:]
                if tour_length(cand, d, home) < tour_length(best, d, home) - 1e-9:
                    best, improved = cand, True
    return best


def plan_order(first, rooms, home, dist=None):
    """rooms [(x, y)], home (x, y) → 방 번호 순서. dist(a, b): 경로 거리 함수 (None 이면 직선)."""
    pts = list(rooms) + [home]
    d = distance_matrix(pts, dist or straight)
    return best_order(first, len(rooms), d, len(rooms))


def path_distance(grid, inflation=0.35, downsample=2):
    """지도(GridMap) 위 A* 경로 길이 함수를 만든다. 길이 없으면 None."""
    from ares_planning import astar
    from ares_planning.grid_map import GridMap
    from ares_planning.path_utils import path_length

    g = GridMap(grid.cells, grid.resolution, grid.origin)
    g.inflate(inflation)
    coarse = astar.CoarseGrid(g, downsample)

    def dist(a, b):
        pts = astar.plan(g, a, b, coarse=coarse)
        return None if pts is None else path_length(pts)

    return dist
