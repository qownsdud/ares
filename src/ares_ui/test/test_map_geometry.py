"""ui_mock 지도 생성에 쓰는 map 좌표 ↔ 셀 변환 테스트.

웹 UI 쪽 같은 변환 테스트: ui_web/src/map/mapGeometry.test.ts
"""

import math

import pytest

from ares_ui.map_geometry import (
    MapGeometry,
    pixel_to_world,
    quaternion_from_yaw,
    world_to_pixel,
    yaw_from_quaternion,
)


def approx(a, b, tol=1e-9):
    return all(abs(p - q) <= tol for p, q in zip(a, b))


def test_origin_is_bottom_left_corner_of_image():
    # origin 은 그리드 (0,0) 셀의 모서리 = 이미지 좌하단 (u=0, v=height)
    assert approx(world_to_pixel(0.0, 0.0, 0.0, 0.0, 1.0, 10), (0.0, 10.0))


def test_y_axis_is_flipped():
    # map 에서 y 가 커지면 이미지에서 v 는 작아진다 (위로 올라간다)
    _, v_low = world_to_pixel(0.0, 1.0, 0.0, 0.0, 1.0, 10)
    _, v_high = world_to_pixel(0.0, 5.0, 0.0, 0.0, 1.0, 10)
    assert v_high < v_low
    assert v_low == pytest.approx(9.0)
    assert v_high == pytest.approx(5.0)


def test_x_axis_not_flipped():
    u1, _ = world_to_pixel(1.0, 0.0, 0.0, 0.0, 1.0, 10)
    u5, _ = world_to_pixel(5.0, 0.0, 0.0, 0.0, 1.0, 10)
    assert u1 == pytest.approx(1.0)
    assert u5 == pytest.approx(5.0)


def test_origin_offset_and_resolution():
    # 40 x 20 m, 0.05 m/칸, origin (-20, -10) -> 800 x 400 픽셀
    g = MapGeometry(-20.0, -10.0, 0.05, 800, 400)
    assert approx(g.world_to_pixel(-20.0, -10.0), (0.0, 400.0))   # 좌하단
    assert approx(g.world_to_pixel(20.0, 10.0), (800.0, 0.0))     # 우상단
    assert approx(g.world_to_pixel(0.0, 0.0), (400.0, 200.0))     # 가운데
    assert approx(g.world_to_pixel(-20.0, 10.0), (0.0, 0.0))      # 좌상단
    # 1 m = 20 픽셀
    assert approx(g.world_to_pixel(1.0, 1.0), (420.0, 180.0))


def test_cell_center():
    g = MapGeometry(-20.0, -10.0, 0.05, 800, 400)
    # 셀 (col=0,row=0) 중심 = origin + res/2 -> 이미지 맨 아래 줄 픽셀 중심
    u, v = g.world_to_pixel(-20.0 + 0.025, -10.0 + 0.025)
    assert u == pytest.approx(0.5)
    assert v == pytest.approx(399.5)


def test_world_to_cell_and_index_match_occupancygrid_layout():
    g = MapGeometry(1.0, 2.0, 0.5, 4, 3)
    assert g.world_to_cell(1.1, 2.1) == (0, 0)
    assert g.world_to_cell(2.9, 3.4) == (3, 2)
    assert g.cell_index(2.9, 3.4) == 2 * 4 + 3
    assert g.world_to_cell(0.9, 2.1) is None      # 왼쪽 밖
    assert g.world_to_cell(1.1, 3.6) is None      # 위쪽 밖 (높이 1.5 m)


@pytest.mark.parametrize('yaw', [0.0, 0.3, math.pi / 2, -2.0, math.pi])
@pytest.mark.parametrize('point', [(0.0, 0.0), (3.2, -1.7), (-25.0, 14.5)])
def test_round_trip(yaw, point):
    args = (-5.0, 2.5, 0.05, 321)
    u, v = world_to_pixel(point[0], point[1], *args, origin_yaw=yaw)
    x, y = pixel_to_world(u, v, *args, origin_yaw=yaw)
    assert approx((x, y), point, 1e-9)


def test_origin_yaw_90deg():
    # origin 이 90도 회전: 그리드 +col 방향 = map +y, 그리드 +row 방향 = map -x
    g = MapGeometry(0.0, 0.0, 1.0, 10, 10, origin_yaw=math.pi / 2)
    assert approx(g.world_to_pixel(0.0, 3.0), (3.0, 10.0))   # col 3, row 0
    assert approx(g.world_to_pixel(-2.0, 0.0), (0.0, 8.0))   # col 0, row 2


def test_invalid_resolution():
    with pytest.raises(ValueError):
        world_to_pixel(0.0, 0.0, 0.0, 0.0, 0.0, 10)


def test_world_bounds():
    g = MapGeometry(-20.0, -10.0, 0.05, 800, 400)
    assert approx(g.world_bounds(), (-20.0, -10.0, 20.0, 10.0), 1e-9)


@pytest.mark.parametrize('yaw', [0.0, 0.7, -1.5, math.pi - 0.01])
def test_quaternion_round_trip(yaw):
    assert yaw_from_quaternion(*quaternion_from_yaw(yaw)) == pytest.approx(yaw)
