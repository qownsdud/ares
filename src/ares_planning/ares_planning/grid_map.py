"""격자 지도: 읽기 · 좌표 변환 · 벽 부풀리기 (ROS 없이 테스트 가능한 순수 파이썬 + numpy).

좌표 규약 (프로젝트 Critical Point: 좌표 정렬)

    이미지 (row, col)                         세상 좌표 (x, y) [m]
    row 0 ─▶ ┌───────────────┐                     ▲ y
             │ (0,0)         │  ← 지도 위쪽        │
             │               │                     │
             │               │                     │
  row H-1 ─▶ │(H-1,0)        │  ← 지도 아래쪽      └──────▶ x
             └───────────────┘                  origin = 이미지 "왼쪽 아래" 칸의
                                                         왼쪽 아래 모서리

  - 칸 배열 cells 는 **이미지 순서**(row 0 = 맨 위)로 저장한다.
  - world_to_cell: gy = (y - origin_y) / res  →  row = H - 1 - floor(gy)   (y 축 뒤집기)
  - cell_to_world: 칸의 **중심** 좌표를 돌려준다.
  - origin yaw 가 있으면 origin 을 중심으로 회전된 지도로 본다 (map_server 와 같음).
  - ROS nav_msgs/OccupancyGrid 의 data 는 0번 행이 지도 **아래쪽**이라 이미지와 행 순서가
    반대다. from_occupancy_grid 가 뒤집어서 넣는다.

칸 상태: 0 = 빈칸, 1 = 장애물, -1 = 모름. 계획에서는 모름도 장애물로 취급한다.
"""
import math
import os
from dataclasses import dataclass, field

import numpy as np

FREE = 0
OCCUPIED = 1
UNKNOWN = -1

# map_saver 가 저장하는 픽셀 값 (trinary)
PGM_FREE = 254
PGM_OCCUPIED = 0
PGM_UNKNOWN = 205

DEFAULT_INFLATION = 0.35          # 벽에서 떨어질 거리 [m] (Go2 몸 반폭 + 여유)
OCCUPANCY_GRID_THRESHOLD = 50     # OccupancyGrid 값이 이 이상이면 장애물 (0~100)


def _disk_offsets(radius_cells):
    """반경 안 (칸 중심 거리 <= radius_cells) 의 (drow, dcol) 목록.

    0.35 / 0.05 = 6.9999… 같은 부동소수점 오차로 경계 칸이 빠지지 않게 1e-6 여유를 둔다.
    """
    radius_cells += 1e-6
    r = int(math.floor(radius_cells))
    return [(dr, dc) for dr in range(-r, r + 1) for dc in range(-r, r + 1)
            if dr * dr + dc * dc <= radius_cells * radius_cells]


def _dilate(mask, offsets):
    """bool 배열을 offsets 만큼 밀어 OR 한다 (scipy 없이 팽창)."""
    out = mask.copy()
    h, w = mask.shape
    for dr, dc in offsets:
        if dr == 0 and dc == 0:
            continue
        # out[r + dr, c + dc] |= mask[r, c]
        rs, re_ = max(0, -dr), min(h, h - dr)
        cs, ce = max(0, -dc), min(w, w - dc)
        if rs >= re_ or cs >= ce:
            continue
        out[rs + dr:re_ + dr, cs + dc:ce + dc] |= mask[rs:re_, cs:ce]
    return out


@dataclass
class GridMap:
    cells: np.ndarray                 # int8 (H, W), 이미지 순서. 원래 지도 (바꾸지 않는다)
    resolution: float                 # [m/칸]
    origin: tuple = (0.0, 0.0, 0.0)   # 이미지 왼쪽 아래 모서리의 세상 좌표 (x, y, yaw)
    inflation_radius: float = 0.0
    extra: np.ndarray = field(default=None, repr=False)     # add_obstacles 로 더한 장애물
    blocked: np.ndarray = field(default=None, repr=False)   # 계획에 쓰는 막힌 칸 (부풀린 뒤)

    def __post_init__(self):
        self.cells = np.asarray(self.cells, dtype=np.int8)
        if self.cells.ndim != 2:
            raise ValueError("cells 는 2차원 배열이어야 합니다")
        if not self.resolution > 0:
            raise ValueError("resolution 은 양수여야 합니다")
        self.origin = tuple(float(v) for v in (tuple(self.origin) + (0.0, 0.0, 0.0))[:3])
        if self.extra is None:
            self.extra = np.zeros(self.cells.shape, dtype=bool)
        self._update_blocked()

    # ------------------------------------------------------------------ 크기
    @property
    def height(self):
        return self.cells.shape[0]

    @property
    def width(self):
        return self.cells.shape[1]

    # ------------------------------------------------------------------ 만들기
    @classmethod
    def from_occupancy_grid(cls, width, height, resolution, origin_xy, data,
                            origin_yaw=0.0, threshold=OCCUPANCY_GRID_THRESHOLD):
        """nav_msgs/OccupancyGrid 의 info + data 로 만든다.

        data[k], k = row_og * width + col, row_og 0 = 지도 **아래쪽** → 이미지 순서로 뒤집는다.
        값: -1 모름, threshold 이상 장애물, 나머지 빈칸.
        """
        arr = np.asarray(data, dtype=np.int16)
        if arr.size != width * height:
            raise ValueError(f"data 크기 {arr.size} != width*height {width * height}")
        arr = arr.reshape(height, width)
        cells = np.full(arr.shape, FREE, dtype=np.int8)
        cells[arr >= threshold] = OCCUPIED
        cells[arr < 0] = UNKNOWN
        return cls(np.flipud(cells).copy(), float(resolution),
                   (float(origin_xy[0]), float(origin_xy[1]), float(origin_yaw)))

    @classmethod
    def load(cls, yaml_path):
        """ROS map_server 형식 (yaml + pgm/png) 을 읽는다. image 는 yaml 기준 상대 경로."""
        import yaml
        from PIL import Image

        with open(yaml_path, encoding="utf-8") as f:
            meta = yaml.safe_load(f)
        image_path = meta["image"]
        if not os.path.isabs(image_path):
            image_path = os.path.join(os.path.dirname(os.path.abspath(yaml_path)), image_path)
        resolution = float(meta["resolution"])
        origin = [float(v) for v in meta.get("origin", [0.0, 0.0, 0.0])]
        negate = int(meta.get("negate", 0))
        occ_th = float(meta.get("occupied_thresh", 0.65))
        free_th = float(meta.get("free_thresh", 0.196))

        with Image.open(image_path) as img:
            if img.mode in ("RGBA", "LA"):
                img = img.convert("RGBA")
                rgba = np.asarray(img, dtype=np.float64)
                gray = rgba[..., :3].mean(axis=2)
                alpha = rgba[..., 3]
            else:
                gray = np.asarray(img.convert("L"), dtype=np.float64)
                alpha = None
        # map_server: negate=0 이면 어두울수록 점유 확률이 높다
        p = gray / 255.0 if negate else (255.0 - gray) / 255.0
        cells = np.full(gray.shape, UNKNOWN, dtype=np.int8)
        cells[p > occ_th] = OCCUPIED
        cells[p < free_th] = FREE
        if alpha is not None:
            cells[alpha == 0] = UNKNOWN
        return cls(cells, resolution, tuple(origin))

    def save(self, yaml_path, image_name=None):
        """map_server 형식으로 저장 (원래 지도만, trinary pgm)."""
        from PIL import Image

        image_name = image_name or os.path.splitext(os.path.basename(yaml_path))[0] + ".pgm"
        img = np.full(self.cells.shape, PGM_UNKNOWN, dtype=np.uint8)
        img[self.cells == FREE] = PGM_FREE
        img[self.cells == OCCUPIED] = PGM_OCCUPIED
        out_dir = os.path.dirname(os.path.abspath(yaml_path))
        os.makedirs(out_dir, exist_ok=True)
        Image.fromarray(img, mode="L").save(os.path.join(out_dir, image_name))
        ox, oy, oyaw = self.origin
        with open(yaml_path, "w", encoding="utf-8") as f:
            f.write(f"image: {image_name}\n"
                    f"mode: trinary\n"
                    f"resolution: {self.resolution}\n"
                    f"origin: [{ox}, {oy}, {oyaw}]\n"
                    f"negate: 0\n"
                    f"occupied_thresh: 0.65\n"
                    f"free_thresh: 0.196\n")

    # ------------------------------------------------------------------ 좌표 변환
    def _to_grid(self, x, y):
        """세상 (x, y) → 지도 기준 연속 좌표 (gx, gy) [칸]. origin 회전을 되돌린다."""
        ox, oy, yaw = self.origin
        dx, dy = x - ox, y - oy
        c, s = math.cos(yaw), math.sin(yaw)
        return (c * dx + s * dy) / self.resolution, (-s * dx + c * dy) / self.resolution

    def _from_grid(self, gx, gy):
        ox, oy, yaw = self.origin
        c, s = math.cos(yaw), math.sin(yaw)
        ux, uy = gx * self.resolution, gy * self.resolution
        return ox + c * ux - s * uy, oy + s * ux + c * uy

    def world_to_cell(self, x, y):
        """세상 (x, y) → 이미지 칸 (row, col). 지도 밖일 수도 있다 (in_bounds 로 확인)."""
        gx, gy = self._to_grid(x, y)
        col = int(math.floor(gx))
        row = self.height - 1 - int(math.floor(gy))
        return row, col

    def cell_to_world(self, row, col):
        """이미지 칸 (row, col) → 그 칸 **중심**의 세상 좌표 (x, y)."""
        return self.pixel_to_world(col + 0.5, row + 0.5)

    def pixel_to_world(self, u, v):
        """이미지 연속 좌표 (u = 왼쪽에서 오른쪽 [칸], v = 위에서 아래 [칸]) → 세상 좌표."""
        return self._from_grid(u, self.height - v)

    def in_bounds(self, row, col):
        return 0 <= row < self.height and 0 <= col < self.width

    def world_bounds(self):
        """지도 네 모서리의 세상 좌표 범위 (xmin, ymin, xmax, ymax)."""
        pts = [self.pixel_to_world(u, v) for u in (0, self.width) for v in (0, self.height)]
        xs, ys = [p[0] for p in pts], [p[1] for p in pts]
        return min(xs), min(ys), max(xs), max(ys)

    # ------------------------------------------------------------------ 막힌 칸
    def _update_blocked(self):
        raw = (self.cells != FREE) | self.extra          # 모름도 장애물
        r = self.inflation_radius / self.resolution
        self.blocked = _dilate(raw, _disk_offsets(r)) if r > 0 else raw

    def inflate(self, radius_m=DEFAULT_INFLATION):
        """벽(장애물·모름)에서 radius_m 이내 (칸 중심 거리) 칸을 막는다. 원래 지도는 그대로."""
        if radius_m < 0:
            raise ValueError("radius_m 은 0 이상이어야 합니다")
        self.inflation_radius = float(radius_m)
        self._update_blocked()
        return self

    def add_obstacles(self, points_xy, radius_m):
        """"가 보니 막혀 있음" 을 지도에 더한다. 각 점에서 radius_m 이내 칸을 장애물로 (원래 지도 보존).

        더한 장애물도 inflate 반경만큼 다시 부풀린다. clear_obstacles 로 되돌린다.
        """
        offsets = _disk_offsets(radius_m / self.resolution)
        for x, y in points_xy:
            r0, c0 = self.world_to_cell(x, y)
            for dr, dc in offsets:
                r, c = r0 + dr, c0 + dc
                if self.in_bounds(r, c):
                    self.extra[r, c] = True
        self._update_blocked()
        return self

    def clear_obstacles(self):
        self.extra[:] = False
        self._update_blocked()
        return self

    def is_free(self, row, col):
        """계획에 쓸 수 있는 칸인지 (지도 안 + 부풀린 장애물 아님)."""
        return self.in_bounds(row, col) and not self.blocked[row, col]

    def is_free_xy(self, x, y):
        return self.is_free(*self.world_to_cell(x, y))

    def raw_state_xy(self, x, y):
        """원래 지도 기준 그 점의 상태: "outside" | "occupied" | "unknown" | "free".

        부풀린 영역은 보지 않는다 (부풀린 영역 안의 점은 A* 가 가까운 빈칸으로 옮긴다).
        """
        row, col = self.world_to_cell(x, y)
        if not self.in_bounds(row, col):
            return "outside"
        v = int(self.cells[row, col])
        return "free" if v == FREE else "unknown" if v == UNKNOWN else "occupied"

    def segment_free(self, a, b, step_ratio=0.5):
        """두 세상 좌표 점 사이 직선이 막힌 칸을 지나지 않는지 (resolution*step_ratio 간격, numpy 로 한 번에)."""
        d = math.hypot(b[0] - a[0], b[1] - a[1])
        n = max(1, int(math.ceil(d / (self.resolution * step_ratio))))
        t = np.linspace(0.0, 1.0, n + 1)
        xs = a[0] + (b[0] - a[0]) * t
        ys = a[1] + (b[1] - a[1]) * t
        ox, oy, yaw = self.origin
        c, s = math.cos(yaw), math.sin(yaw)
        gx = (c * (xs - ox) + s * (ys - oy)) / self.resolution
        gy = (-s * (xs - ox) + c * (ys - oy)) / self.resolution
        cols = np.floor(gx).astype(np.int64)
        rows = self.height - 1 - np.floor(gy).astype(np.int64)
        if (rows < 0).any() or (rows >= self.height).any() or (cols < 0).any() or (cols >= self.width).any():
            return False
        return not self.blocked[rows, cols].any()
