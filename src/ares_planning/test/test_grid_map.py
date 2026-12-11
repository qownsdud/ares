"""grid_map 테스트: 좌표 변환 (Critical Point), 지도 읽기, 벽 부풀리기."""
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from ares_planning.grid_map import FREE, OCCUPIED, UNKNOWN, GridMap  # noqa: E402

RES = 0.05


def small_map(origin=(-1.0, -2.0, 0.0), h=40, w=60):
    """3 m × 2 m, origin (-1, -2). 이미지 맨 위 행에만 표시용 장애물."""
    cells = np.zeros((h, w), dtype=np.int8)
    return GridMap(cells, RES, origin)


# --------------------------------------------------------------------------- 1. 좌표 왕복
@pytest.mark.parametrize("yaw", [0.0, 0.3, math.pi / 2, -2.0])
def test_world_cell_world_roundtrip_error_within_half_resolution(yaw):
    g = small_map(origin=(-1.0, -2.0, yaw))
    rng = np.random.default_rng(0)
    xmin, ymin, xmax, ymax = g.world_bounds()
    n = 0
    for x, y in rng.uniform([xmin, ymin], [xmax, ymax], size=(500, 2)):
        row, col = g.world_to_cell(x, y)
        if not g.in_bounds(row, col):
            continue                      # 회전 지도의 바운딩 박스 모서리
        cx, cy = g.cell_to_world(row, col)
        # 칸 중심과 원래 점은 각 축(지도 축 기준)으로 res/2 이내
        c, s = math.cos(yaw), math.sin(yaw)
        ex = c * (x - cx) + s * (y - cy)
        ey = -s * (x - cx) + c * (y - cy)
        assert abs(ex) <= RES / 2 + 1e-9 and abs(ey) <= RES / 2 + 1e-9
        n += 1
    assert n > 200


def test_cell_world_cell_roundtrip_is_exact():
    g = small_map()
    for row in range(g.height):
        for col in range(g.width):
            assert g.world_to_cell(*g.cell_to_world(row, col)) == (row, col)


# --------------------------------------------------------------------------- 2. y 축 뒤집기
def test_bottom_left_cell_is_near_origin():
    g = small_map()                                 # origin (-1, -2)
    x, y = g.cell_to_world(g.height - 1, 0)         # 이미지 맨 아래 왼쪽
    assert (x, y) == pytest.approx((-1.0 + RES / 2, -2.0 + RES / 2))
    assert g.world_to_cell(-1.0 + 1e-6, -2.0 + 1e-6) == (g.height - 1, 0)


def test_top_left_cell_has_largest_y():
    g = small_map()
    x, y = g.cell_to_world(0, 0)                    # 이미지 맨 위 왼쪽
    assert (x, y) == pytest.approx((-1.0 + RES / 2, -2.0 + g.height * RES - RES / 2))
    ys = [g.cell_to_world(r, 0)[1] for r in range(g.height)]
    assert ys == sorted(ys, reverse=True)           # 행이 커질수록 y 는 작아진다
    assert y == max(ys)


def test_x_grows_with_col_and_y_grows_upward():
    g = small_map()
    r, c = g.world_to_cell(0.0, 0.0)
    assert g.world_to_cell(0.5, 0.0) == (r, c + 10)     # +x → 오른쪽 열
    assert g.world_to_cell(0.0, 0.5) == (r - 10, c)     # +y → 위쪽 행 (row 감소)


def test_origin_yaw_90deg_rotates_axes():
    g = small_map(origin=(0.0, 0.0, math.pi / 2))
    # 지도 +x 축(열 증가) = 세상 +y 방향
    x0, y0 = g.cell_to_world(g.height - 1, 0)
    x1, y1 = g.cell_to_world(g.height - 1, 1)
    assert (x1 - x0, y1 - y0) == pytest.approx((0.0, RES))


def test_world_bounds():
    g = small_map()
    assert g.world_bounds() == pytest.approx((-1.0, -2.0, -1.0 + 60 * RES, -2.0 + 40 * RES))


# --------------------------------------------------------------------------- 3. 두 형식이 같은 지도
def _pattern(h=30, w=50):
    """이미지 순서 칸 배열: 아래쪽 벽, 왼쪽 위 모름 덩어리, 비대칭이라 뒤집히면 티가 난다."""
    cells = np.zeros((h, w), dtype=np.int8)
    cells[h - 3:, :] = OCCUPIED                    # 지도 아래쪽 벽 (이미지 아래)
    cells[2:6, 3:9] = UNKNOWN                      # 지도 위쪽 왼편
    cells[10:20, 30] = OCCUPIED
    return cells


def test_occupancy_grid_and_image_give_same_map(tmp_path):
    cells = _pattern()
    g_img = GridMap(cells, RES, (-1.0, -2.0, 0.0))
    yaml_path = tmp_path / "m.yaml"
    g_img.save(str(yaml_path))
    loaded = GridMap.load(str(yaml_path))

    # OccupancyGrid: 0번 행 = 지도 아래쪽 → 이미지를 위아래로 뒤집은 순서
    og = np.where(cells == OCCUPIED, 100, np.where(cells == UNKNOWN, -1, 0))
    data = np.flipud(og).ravel().tolist()
    g_og = GridMap.from_occupancy_grid(cells.shape[1], cells.shape[0], RES, (-1.0, -2.0), data)

    np.testing.assert_array_equal(loaded.cells, cells)
    np.testing.assert_array_equal(g_og.cells, cells)
    assert loaded.origin == g_og.origin == (-1.0, -2.0, 0.0)
    assert loaded.resolution == g_og.resolution == RES
    # 세상 좌표로도 같은 칸을 본다: 아래쪽 벽 = y 작은 쪽
    for g in (loaded, g_og):
        assert not g.is_free_xy(0.0, -2.0 + RES)          # 아래쪽 벽
        assert g.is_free_xy(0.0, -2.0 + 10 * RES)


def test_occupancy_grid_row0_is_bottom():
    # 2×3 지도, OccupancyGrid data 첫 행(아래쪽)만 장애물
    g = GridMap.from_occupancy_grid(3, 2, 1.0, (0.0, 0.0), [100, 100, 100, 0, 0, 0])
    assert g.cells.tolist() == [[FREE] * 3, [OCCUPIED] * 3]   # 이미지 순서: 아래 행이 장애물
    assert not g.is_free_xy(1.5, 0.5) and g.is_free_xy(1.5, 1.5)


def test_load_negate_and_thresholds(tmp_path):
    from PIL import Image
    img = np.array([[0, 255, 128]], dtype=np.uint8)    # 검정, 흰색, 회색
    Image.fromarray(img, mode="L").save(tmp_path / "a.png")
    (tmp_path / "a.yaml").write_text(
        "image: a.png\nresolution: 0.1\norigin: [1.0, 2.0, 0.0]\nnegate: 0\n"
        "occupied_thresh: 0.65\nfree_thresh: 0.196\n")
    g = GridMap.load(str(tmp_path / "a.yaml"))
    assert g.cells.tolist() == [[OCCUPIED, FREE, UNKNOWN]]
    (tmp_path / "b.yaml").write_text(
        "image: a.png\nresolution: 0.1\norigin: [1.0, 2.0, 0.0]\nnegate: 1\n"
        "occupied_thresh: 0.65\nfree_thresh: 0.196\n")
    assert GridMap.load(str(tmp_path / "b.yaml")).cells.tolist() == [[FREE, OCCUPIED, UNKNOWN]]


def test_from_occupancy_grid_rejects_wrong_size():
    with pytest.raises(ValueError):
        GridMap.from_occupancy_grid(3, 2, 0.05, (0, 0), [0] * 5)


# --------------------------------------------------------------------------- 4. inflate
def wall_map():
    """4 m × 2 m 빈 지도, x = 1.0 에 세로 벽 1칸."""
    cells = np.zeros((40, 80), dtype=np.int8)
    g = GridMap(cells, RES, (0.0, 0.0, 0.0))
    _, col = g.world_to_cell(1.0 + RES / 2, 1.0)
    cells[:, col] = OCCUPIED
    return GridMap(cells, RES, (0.0, 0.0, 0.0)), col


def test_inflate_blocks_next_to_wall_and_frees_half_meter_away():
    g, wc = wall_map()
    g.inflate(0.35)
    row = 20
    assert not g.is_free(row, wc + 1)                     # 벽 바로 옆
    assert not g.is_free(row, wc + 7)                     # 0.35 m 칸 (경계 포함)
    assert g.is_free(row, wc + 8)                         # 0.40 m
    assert g.is_free(row, wc + 10)                        # 0.5 m 떨어진 칸
    assert g.is_free(row, wc - 10)
    assert (g.cells[:, wc + 1] == FREE).all()             # 원래 지도는 그대로


def test_inflate_is_round_not_square():
    cells = np.zeros((41, 41), dtype=np.int8)
    cells[20, 20] = OCCUPIED
    g = GridMap(cells, RES).inflate(0.35)                 # 7칸
    assert not g.is_free(20, 27) and not g.is_free(27, 20)
    assert g.is_free(20 + 6, 20 + 6)                      # 대각 0.42 m → 빈칸
    assert not g.is_free(20 + 4, 20 + 5)                  # 0.32 m


def test_unknown_counts_as_obstacle():
    cells = np.zeros((10, 10), dtype=np.int8)
    cells[5, 5] = UNKNOWN
    g = GridMap(cells, RES)
    assert not g.is_free(5, 5)


def test_add_obstacles_keeps_original_and_can_clear():
    cells = np.zeros((40, 40), dtype=np.int8)
    g = GridMap(cells, RES, (0.0, 0.0, 0.0)).inflate(0.1)
    assert g.is_free_xy(1.0, 1.0)
    g.add_obstacles([(1.0, 1.0)], 0.2)
    assert not g.is_free_xy(1.0, 1.0)
    assert not g.is_free_xy(1.0 + 0.28, 1.0)              # 0.2 + 부풀리기 0.1 안쪽
    assert g.is_free_xy(1.0 + 0.4, 1.0)
    assert (g.cells == FREE).all()                         # 원래 지도 보존
    g.inflate(0.0)                                         # 반경을 바꿔도 더한 장애물은 유지
    assert not g.is_free_xy(1.0, 1.0)
    g.clear_obstacles()
    assert g.is_free_xy(1.0, 1.0)
