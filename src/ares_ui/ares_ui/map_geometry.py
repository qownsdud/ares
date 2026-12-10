"""map 좌표 ↔ 지도 이미지 픽셀 변환 (Critical Point: 좌표 정렬).

ROS / Qt 에 의존하지 않는 순수 Python 모듈이라 단위 테스트가 쉽다.

규약
----
* map 좌표: REP-103, x 오른쪽(동), y 위쪽(북), 단위 m.
* OccupancyGrid: data[row * width + col]. 셀 (col=0, row=0) 의 모서리가
  info.origin 위치이고, row 는 origin 의 +y 방향으로 증가한다.
  origin 은 yaw 회전을 가질 수 있다.
* 이미지 픽셀: 좌상단 모서리가 (0, 0), u 오른쪽, v 아래쪽, 연속 좌표.
  픽셀 i 는 [i, i+1) 구간을 차지한다.
  그리드 row 0 은 이미지 맨 아래 줄(v = height - 1)이 된다 (y 축 반전).
"""

from array import array
from dataclasses import dataclass
import math


def world_to_pixel(x, y, origin_x, origin_y, resolution, height,
                   origin_yaw=0.0):
    """map 좌표 (x, y) [m] → 이미지 픽셀 (u, v) [연속 좌표].

    1) origin 기준 상대 위치를 구하고
    2) origin 의 yaw 만큼 역회전해 그리드 축으로 맞추고
    3) resolution 으로 나눠 셀 단위로 바꾼 뒤
    4) y 축을 반전한다 (이미지는 v 가 아래로 증가).
    """
    if resolution <= 0.0:
        raise ValueError('resolution must be positive')
    dx = x - origin_x
    dy = y - origin_y
    c = math.cos(origin_yaw)
    s = math.sin(origin_yaw)
    gx = (c * dx + s * dy) / resolution
    gy = (-s * dx + c * dy) / resolution
    return gx, height - gy


def pixel_to_world(u, v, origin_x, origin_y, resolution, height,
                   origin_yaw=0.0):
    """이미지 픽셀 (u, v) → map 좌표 (x, y). world_to_pixel 의 역변환."""
    if resolution <= 0.0:
        raise ValueError('resolution must be positive')
    gx = u * resolution
    gy = (height - v) * resolution
    c = math.cos(origin_yaw)
    s = math.sin(origin_yaw)
    return origin_x + c * gx - s * gy, origin_y + s * gx + c * gy


def yaw_from_quaternion(x, y, z, w):
    """쿼터니언 → yaw [rad] (z 축 회전)."""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def quaternion_from_yaw(yaw):
    """yaw [rad] → 쿼터니언 (x, y, z, w)."""
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


@dataclass(frozen=True)
class MapGeometry:
    """OccupancyGrid.info 에서 좌표 변환에 필요한 값만 모은 것."""

    origin_x: float
    origin_y: float
    resolution: float
    width: int
    height: int
    origin_yaw: float = 0.0

    def world_to_pixel(self, x, y):
        return world_to_pixel(x, y, self.origin_x, self.origin_y,
                              self.resolution, self.height, self.origin_yaw)

    def pixel_to_world(self, u, v):
        return pixel_to_world(u, v, self.origin_x, self.origin_y,
                              self.resolution, self.height, self.origin_yaw)

    def world_to_cell(self, x, y):
        """map 좌표 → OccupancyGrid 셀 (col, row). 지도 밖이면 None."""
        u, v = self.world_to_pixel(x, y)
        col = math.floor(u)
        row = math.floor(self.height - v)
        if 0 <= col < self.width and 0 <= row < self.height:
            return col, row
        return None

    def cell_index(self, x, y):
        """map 좌표 → OccupancyGrid.data 인덱스. 지도 밖이면 None."""
        cell = self.world_to_cell(x, y)
        if cell is None:
            return None
        col, row = cell
        return row * self.width + col

    def world_bounds(self):
        """지도 네 모서리의 map 좌표 범위 (xmin, ymin, xmax, ymax)."""
        corners = [self.pixel_to_world(u, v)
                   for u in (0, self.width) for v in (0, self.height)]
        xs = [c[0] for c in corners]
        ys = [c[1] for c in corners]
        return min(xs), min(ys), max(xs), max(ys)


# /map 을 아직 받지 못했을 때 격자를 그릴 기본 영역 (50 m x 30 m)
DEFAULT_GEOMETRY = MapGeometry(origin_x=-25.0, origin_y=-15.0,
                               resolution=0.05, width=1000, height=600)

UNKNOWN_GRAY = 160


def _build_gray_lut():
    lut = bytearray(256)
    for u in range(256):
        value = u - 256 if u >= 128 else u  # int8 로 해석
        if value < 0 or value > 100:
            lut[u] = UNKNOWN_GRAY
        else:
            lut[u] = 255 - round(value * 255 / 100)
    return bytes(lut)


_GRAY_LUT = _build_gray_lut()


def occupancy_to_gray8(data, width, height):
    """OccupancyGrid.data → 8 bit 회색조 이미지 바이트 (위쪽 줄부터).

    0(빈 곳)=흰색, 100(장애물)=검정, -1(미지)=회색.
    그리드 row 0 이 이미지 맨 아래 줄이 되도록 줄 순서를 뒤집는다.
    반환 길이는 width * height 이고 한 줄은 width 바이트다.
    """
    if len(data) != width * height:
        raise ValueError(
            f'data length {len(data)} != width*height {width * height}')
    if isinstance(data, array) and data.typecode == 'b':
        raw = data.tobytes()
    else:
        raw = array('b', data).tobytes()
    gray = raw.translate(_GRAY_LUT)
    return b''.join(gray[row * width:(row + 1) * width]
                    for row in range(height - 1, -1, -1))
