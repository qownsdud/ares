"""ui_mock 이 발행하는 병원 모양 가짜 지도 (40 m x 20 m, 0.05 m/칸).

배치 (map 좌표, m)::

    y=+10 ┌───────────────────┬───────────────────┐
          │   북서 방 (NW)     │   북동 방 (NE)     │
          │      ● 지점1       │      ● 지점3       │
    y=+1.5├──────┤문├─────────┴─────────┤문├──────┤
          │ 시작   잔해      복도                   │
    y=-1.5├──────┤문├─────────┬─────────┤문├──────┤
          │   남서 방 (SW)     │   남동 방 (SE)     │
          │                   │      ● 지점2  잔해  │
    y=-10 └───────────────────┴───────────────────┘
        x=-20       x=-10     x=0       x=10       x=20

문은 x=-10, x=10 에 폭 1.5 m 로 뚫려 있다.
"""

from array import array
import math

from ares_ui.map_geometry import MapGeometry

MAP_ORIGIN_X = -20.0
MAP_ORIGIN_Y = -10.0
MAP_RESOLUTION = 0.05
MAP_SIZE_X = 40.0
MAP_SIZE_Y = 20.0

WALL_THICKNESS = 0.2
CORRIDOR_HALF_WIDTH = 1.5       # 복도 중심선 y=0 에서 벽 중심까지
DOOR_CENTERS_X = (-10.0, 10.0)
DOOR_WIDTH = 1.5
DIVIDER_X = 0.0                 # 방 사이 칸막이

# 잔해: (중심 x, 중심 y, 한 변 길이)
DEBRIS = (
    (-6.0, 0.9, 0.6),    # 복도 한쪽
    (14.5, -3.0, 0.8),   # 남동 방
)

FREE = 0
OCCUPIED = 100


def hospital_geometry():
    return MapGeometry(
        origin_x=MAP_ORIGIN_X,
        origin_y=MAP_ORIGIN_Y,
        resolution=MAP_RESOLUTION,
        width=int(round(MAP_SIZE_X / MAP_RESOLUTION)),
        height=int(round(MAP_SIZE_Y / MAP_RESOLUTION)),
    )


def _fill_rect(grid, geom, x0, y0, x1, y1, value):
    """map 좌표 사각형 [x0, x1] x [y0, y1] 을 value 로 채운다."""
    res = geom.resolution
    eps = 1e-9
    c0 = max(0, math.floor((min(x0, x1) - geom.origin_x) / res + eps))
    c1 = min(geom.width, math.ceil((max(x0, x1) - geom.origin_x) / res - eps))
    r0 = max(0, math.floor((min(y0, y1) - geom.origin_y) / res + eps))
    r1 = min(geom.height, math.ceil((max(y0, y1) - geom.origin_y) / res - eps))
    for row in range(r0, r1):
        base = row * geom.width
        for col in range(c0, c1):
            grid[base + col] = value


def build_hospital_map():
    """(MapGeometry, OccupancyGrid.data 용 array('b')) 를 만든다. 항상 같다."""
    geom = hospital_geometry()
    grid = array('b', [FREE]) * (geom.width * geom.height)
    xmin, ymin = MAP_ORIGIN_X, MAP_ORIGIN_Y
    xmax, ymax = xmin + MAP_SIZE_X, ymin + MAP_SIZE_Y
    t = WALL_THICKNESS
    h = t / 2.0

    # 바깥벽
    _fill_rect(grid, geom, xmin, ymin, xmax, ymin + t, OCCUPIED)
    _fill_rect(grid, geom, xmin, ymax - t, xmax, ymax, OCCUPIED)
    _fill_rect(grid, geom, xmin, ymin, xmin + t, ymax, OCCUPIED)
    _fill_rect(grid, geom, xmax - t, ymin, xmax, ymax, OCCUPIED)

    # 복도 양쪽 벽
    for wy in (CORRIDOR_HALF_WIDTH, -CORRIDOR_HALF_WIDTH):
        _fill_rect(grid, geom, xmin, wy - h, xmax, wy + h, OCCUPIED)

    # 방 사이 칸막이 (북쪽, 남쪽)
    _fill_rect(grid, geom, DIVIDER_X - h, CORRIDOR_HALF_WIDTH,
               DIVIDER_X + h, ymax, OCCUPIED)
    _fill_rect(grid, geom, DIVIDER_X - h, ymin,
               DIVIDER_X + h, -CORRIDOR_HALF_WIDTH, OCCUPIED)

    # 문 (복도 벽에 구멍)
    for dx in DOOR_CENTERS_X:
        for wy in (CORRIDOR_HALF_WIDTH, -CORRIDOR_HALF_WIDTH):
            _fill_rect(grid, geom, dx - DOOR_WIDTH / 2.0, wy - t,
                       dx + DOOR_WIDTH / 2.0, wy + t, FREE)

    # 잔해
    for cx, cy, size in DEBRIS:
        s = size / 2.0
        _fill_rect(grid, geom, cx - s, cy - s, cx + s, cy + s, OCCUPIED)

    return geom, grid
