"""A* 경로 탐색 (ROS 없이 테스트 가능한 순수 파이썬 + numpy).

- 8방향 이동, 대각선 비용 √2, 휴리스틱 octile 거리.
- 대각선은 양옆 두 칸이 모두 비어 있을 때만 (벽 모서리를 가로지르지 않게).
- downsample=k: 지도 k×k 칸을 계획 칸 1개로 묶는다 (그 안에 막힌 칸이 하나라도 있으면 막힘).
  0.05 m 지도 + k=2 → 0.1 m 칸. 큰 지도에서도 빠르다.
- 시작·목표가 막힌 칸(부풀린 영역 포함)이면 snap_radius(0.5 m) 안의 가장 가까운 빈칸으로 옮긴다.

반환: [(x, y), ...] 세상 좌표. 첫 점 = start_xy (로봇 위치 그대로), 마지막 점 = 목표
(목표를 옮겼으면 옮긴 칸의 중심). 중간 점은 계획 칸의 중심. 길이 없으면 None.
다듬기(직선화)와 0.1 m 간격 다시 찍기는 path_utils 에서 한다.
"""
import heapq
import math

import numpy as np

SQRT2 = math.sqrt(2.0)
DEFAULT_DOWNSAMPLE = 2
DEFAULT_SNAP_RADIUS = 0.5     # [m]


class CoarseGrid:
    """GridMap.blocked 를 k×k 로 묶은 계획용 격자. 둘레에 막힌 칸 1줄을 덧댄다."""

    def __init__(self, grid, k=DEFAULT_DOWNSAMPLE):
        k = max(1, int(k))
        self.grid = grid
        self.k = k
        h, w = grid.blocked.shape
        self.h = -(-h // k)
        self.w = -(-w // k)
        padded = np.ones((self.h * k, self.w * k), dtype=bool)   # 지도 밖 = 막힘
        padded[:h, :w] = grid.blocked
        coarse = padded.reshape(self.h, k, self.w, k).any(axis=(1, 3))
        # 둘레 1칸 덧대기: 이웃 검사에서 범위 확인이 필요 없다
        self.W = self.w + 2
        framed = np.ones((self.h + 2, self.W), dtype=bool)
        framed[1:-1, 1:-1] = coarse
        self.blocked = framed
        self.free_flat = (~framed).ravel().tolist()               # 파이썬 list 가 numpy 인덱싱보다 빠르다

    # 계획 칸 (R, C) = 덧대기 전 기준. 평면 인덱스 = (R + 1) * W + (C + 1)
    def index(self, R, C):
        return (R + 1) * self.W + (C + 1)

    def rc(self, i):
        return i // self.W - 1, i % self.W - 1

    def from_world(self, x, y):
        row, col = self.grid.world_to_cell(x, y)
        if not self.grid.in_bounds(row, col):
            return None
        return row // self.k, col // self.k

    def to_world(self, R, C):
        """계획 칸 중심의 세상 좌표. 이미지 연속 좌표로 계산하므로 y 뒤집기가 그대로 적용된다."""
        return self.grid.pixel_to_world((C + 0.5) * self.k, (R + 0.5) * self.k)

    def is_free(self, R, C):
        return 0 <= R < self.h and 0 <= C < self.w and self.free_flat[self.index(R, C)]

    def nearest_free(self, R, C, radius_cells):
        """(R, C) 가 막혔으면 radius_cells 안에서 가장 가까운 빈 칸. 없으면 None."""
        if self.is_free(R, C):
            return R, C
        r = int(math.ceil(radius_cells))
        best = None
        for dR in range(-r, r + 1):
            for dC in range(-r, r + 1):
                d2 = dR * dR + dC * dC
                if d2 > radius_cells * radius_cells or not self.is_free(R + dR, C + dC):
                    continue
                if best is None or d2 < best[0]:
                    best = (d2, (R + dR, C + dC))
        return best[1] if best else None


def _octile(dr, dc):
    dr, dc = abs(dr), abs(dc)
    return (dr + dc) + (SQRT2 - 2.0) * min(dr, dc)


def search(cg, start_rc, goal_rc):
    """계획 칸 단위 A*. 반환: 칸 목록 [(R, C), ...] 또는 None."""
    W = cg.W
    free = cg.free_flat
    s = cg.index(*start_rc)
    g_idx = cg.index(*goal_rc)
    if not (free[s] and free[g_idx]):
        return None
    gR, gC = goal_rc
    # (오프셋, 비용, 대각선이면 양옆 오프셋)
    moves = [(1, 1.0, None), (-1, 1.0, None), (W, 1.0, None), (-W, 1.0, None),
             (W + 1, SQRT2, (W, 1)), (W - 1, SQRT2, (W, -1)),
             (-W + 1, SQRT2, (-W, 1)), (-W - 1, SQRT2, (-W, -1))]
    g = {s: 0.0}
    parent = {s: -1}
    closed = set()
    heap = [(_octile(start_rc[0] - gR, start_rc[1] - gC), 0.0, s)]
    push, pop = heapq.heappush, heapq.heappop
    while heap:
        _, cost, i = pop(heap)
        if i == g_idx:
            break
        if i in closed:
            continue
        closed.add(i)
        for off, step, side in moves:
            j = i + off
            if not free[j]:
                continue
            if side is not None and not (free[i + side[0]] and free[i + side[1]]):
                continue                      # 벽 모서리 가로지르기 금지
            ng = cost + step
            if ng < g.get(j, math.inf):
                g[j] = ng
                parent[j] = i
                R, C = j // W - 1, j % W - 1
                push(heap, (ng + _octile(R - gR, C - gC), ng, j))
    else:
        return None
    cells = []
    i = g_idx
    while i != -1:
        cells.append(cg.rc(i))
        i = parent[i]
    cells.reverse()
    return cells


def plan(grid, start_xy, goal_xy, downsample=DEFAULT_DOWNSAMPLE,
         snap_radius=DEFAULT_SNAP_RADIUS, coarse=None):
    """지도 위 start_xy → goal_xy 경로. 반환: [(x, y), ...] 또는 None.

    같은 지도로 여러 번 계획하면 coarse=CoarseGrid(grid, k) 를 만들어 넘기면 빠르다.
    """
    cg = coarse if coarse is not None else CoarseGrid(grid, downsample)
    radius_cells = snap_radius / (grid.resolution * cg.k)

    s_rc = cg.from_world(*start_xy)
    g_rc = cg.from_world(*goal_xy)
    if s_rc is None or g_rc is None:
        return None
    s_free = cg.nearest_free(*s_rc, radius_cells)
    g_free = cg.nearest_free(*g_rc, radius_cells)
    if s_free is None or g_free is None:
        return None

    cells = search(cg, s_free, g_free)
    if cells is None:
        return None

    goal = (float(goal_xy[0]), float(goal_xy[1]))
    pts = [(float(start_xy[0]), float(start_xy[1]))]
    if s_free != s_rc:
        pts.append(cg.to_world(*cells[0]))          # 막힌 곳에서 출발: 먼저 빈 칸으로
    pts += [cg.to_world(R, C) for R, C in cells[1:-1]]
    last = cg.to_world(*cells[-1])
    if g_free == g_rc:
        pts.append(goal)                            # 목표 칸이 비어 있음: 목표 그대로
    elif grid.is_free_xy(*goal) and grid.segment_free(last, goal):
        pts += [last, goal]                         # 계획 칸은 막혔지만 목표 점 자체는 빈칸
    else:
        pts.append(last)                            # 목표를 가장 가까운 빈칸으로 옮김
    return pts
