"""딛을 수 있는 칸 판단 (E39 안 B). 매퍼 옵션 --step-layer (환경변수 INTEGRATION_STEP=1) 에서 쓴다. ROS 없이 시험할 수 있게 따로 둔다.

장면 (깊이 영상 한 장) 마다:
  1. 로봇에서 수평 rmax (2.0 m) 안의 점만, 5 cm 칸마다 최고 높이 (점 min_pts 개 이상인 칸만)
  2. 칸마다 반지름 radius (0.15 m) 안 칸들의 하위 q (5%) 높이를 구해
  3. 자기 칸 − 그 값 > rise (0.12 m) 이면 '딛을 수 없음'. E38 걷기 시험은 떠 있는 막대 0.10 m 까지만 5/5 였으나,
     0.10 은 C4 의 가짜 막힘 자리 (보이는 모양이 충돌 모양보다 높은 잔해) 를 더 잡아 0.12 로 올림 (12/16: 받침은 0.10 과 같게 잡음)
쌓기 (매퍼): 딛을 수 없음 +HIT, 딛을 수 있음 −MISS, 1.15 이상이면 100. HIT 0.7 이라 두 장 이상 보여야 막힌다.
"""
import math

import numpy as np

HIT, MISS, LO, HI, OCC = 0.7, 0.5, -3.5, 4.5, 1.15


def disc_offsets(radius, res):
    n = int(round(radius / res))
    dy, dx = np.mgrid[-n:n + 1, -n:n + 1]
    m = dx * dx + dy * dy <= (radius / res) ** 2 + 1e-6
    return np.column_stack((dy[m], dx[m])), n


def frame_step_cells(gx, gy, z, dist, res=0.05, rmax=2.0, radius=0.15, rise=0.12, q=5.0, min_pts=2, with_rise=False):
    """gx, gy: 점의 칸 번호 (정수), z: 높이 [m], dist: 로봇에서의 수평 거리 [m].
    돌려줌 (step_gy, step_gx, ok_gy, ok_gx): 딛을 수 없는 칸, 딛을 수 있는 칸 (이 장면에서 본 칸만)
    with_rise=True 면 하나 더: ok_rise = 딛을 수 있는 칸의 (자기 칸 − 둘레 하위 q) [m] (낮은 장애물 비용, --dwa-low-cost)"""
    keep = (dist <= rmax) & (z >= -0.10) & (z <= 1.65)
    empty = np.empty(0, np.int64)
    if not np.any(keep):
        return (empty, empty, empty, empty) + ((np.empty(0, np.float32),) if with_rise else ())
    gx, gy, z = gx[keep].astype(np.int64), gy[keep].astype(np.int64), z[keep].astype(np.float32)
    off, n = disc_offsets(radius, res)
    x0, y0 = gx.min() - n, gy.min() - n
    w, h = int(gx.max() - x0 + n + 1), int(gy.max() - y0 + n + 1)
    li = (gy - y0) * w + (gx - x0)
    cnt = np.bincount(li, minlength=h * w)
    mx = np.full(h * w, -np.inf, np.float32)
    np.maximum.at(mx, li, z)
    hc = np.where(cnt >= min_pts, mx, np.inf).reshape(h, w)          # 안 본 칸 = inf (정렬하면 뒤로)
    st = np.full((len(off), h, w), np.inf, np.float32)
    for k, (dy, dx) in enumerate(off):
        st[k, max(0, dy):h + min(0, dy), max(0, dx):w + min(0, dx)] = hc[max(0, -dy):h - max(0, dy), max(0, -dx):w - max(0, dx)]
    st.sort(axis=0)
    nv = np.isfinite(st).sum(axis=0)
    pos = (q / 100.0) * np.maximum(nv - 1, 0)                       # numpy percentile 의 선형 보간과 같다
    lo_i = np.floor(pos).astype(np.int64)
    hi_i = np.minimum(lo_i + 1, np.maximum(nv - 1, 0))
    a = np.take_along_axis(st, lo_i[None], 0)[0]
    b = np.take_along_axis(st, hi_i[None], 0)[0]
    with np.errstate(invalid="ignore"):                                # 아무것도 안 본 칸: inf − inf
        low = a + (b - a) * (pos - lo_i)
    seen = np.isfinite(hc)
    step = seen & (hc - low > rise)
    sy, sx = np.nonzero(step)
    oy, ox = np.nonzero(seen & ~step)
    if with_rise:
        return sy + y0, sx + x0, oy + y0, ox + x0, np.maximum(hc - low, 0.0)[oy, ox].astype(np.float32)
    return sy + y0, sx + x0, oy + y0, ox + x0


# ---- 낮은 장애물 비용 (--dwa-low-cost): 막힘은 아니지만 발이 걸릴 수 있는 칸 ----
LOW_RISE = 0.05           # 주변보다 이만큼 넘게 (그리고 rise 0.12 이하로) 높으면 '낮은 칸'


def low_cost(cos_a, sin_a, xyh, half=0.25, look=1.2, step=0.05, rise=0.12):
    """방향 후보마다 낮은 칸 비용 [m]. xyh: (N, 3) 몸 기준 x (앞), y (왼쪽), 높이 [m] 의 낮은 칸.
    발이 닿는 띠 (몸 중심에서 옆으로 half, 앞으로 0 ~ look) 를 step 마다 나눠, 낮은 칸이 있는 마디마다
    step × (그 마디에서 가장 높은 칸 / rise) 를 더한다 = '높이 rise 짜리 낮은 장애물 위를 지나는 길이' (0 ~ look).
    점수에서는 무게 × 이 값을 뺀다 (막힘 −10 과 달리 비용이라 평지 길이 없으면 그래도 지난다)."""
    cos_a, sin_a = np.asarray(cos_a, np.float32), np.asarray(sin_a, np.float32)
    out = np.zeros(cos_a.shape, np.float32)
    xyh = np.asarray(xyh, np.float32).reshape(-1, 3)
    if xyh.shape[0] == 0:
        return out
    x, y, w = xyh[:, 0][None, :], xyh[:, 1][None, :], np.clip(xyh[:, 2] / rise, 0.0, 1.0)[None, :]
    along = cos_a[:, None] * x + sin_a[:, None] * y
    perp = -sin_a[:, None] * x + cos_a[:, None] * y
    m = (along >= 0.0) & (along < look) & (np.abs(perp) < half)
    nb = int(math.ceil(look / step))
    k, n = np.nonzero(m)
    if k.size == 0:
        return out
    b = np.minimum((along[k, n] / step).astype(np.int64), nb - 1)
    bins = np.zeros((cos_a.shape[0], nb), np.float32)
    np.maximum.at(bins, (k, b), np.broadcast_to(w, m.shape)[k, n])
    return bins.sum(axis=1) * step


# ---- 아래로 기울인 광선 라이다 (시뮬 --step-rays, 매퍼 INTEGRATION_STEP_SRC=ray|both) ----
RAY_H = 0.47              # 광선이 나가는 높이 [m] (바닥 기준, 몸 위. SLAM 평면 라이다와 같은 높이, 몸 기울기는 따르지 않음)
RAY_AZ = 360              # 한 줄의 가로 광선 수 (1°): 2.0 m 에서 3.5 cm, 2.5 m 에서 4.4 cm 간격 → 6 cm 받침이 가로로 빠지지 않음
BAR_W, BAR_T = 0.06, 0.03  # 막아야 할 가장 가는 것: 의자 받침 폭 6 cm, 두께 (보수적으로 3 cm)


def floor_ray_rings(r0=0.30, r1=2.5, h=RAY_H, w=BAR_W, t=BAR_T):
    """바닥에 닿는 거리 r 의 줄들 (아래로 내린 각도). 이웃 줄 사이 (바닥에서 잰 간격) 가
    막대 폭 + 두께 / tan(내린 각) = w + t * r / h 보다 작으면, 막대가 어느 방향으로 놓여도 한 줄은 그 윗면이나 옆면에 맞는다.
    (막대 높이 z 에서는 간격이 (h - z) / h 배로 더 좁다 → 바닥 기준이 더 보수적)"""
    rs = [r0]
    while rs[-1] < r1:
        rs.append(rs[-1] + w + t * rs[-1] / h)
    rs = np.array(rs[:-1] + [r1])
    return rs, np.degrees(np.arctan2(h, rs))
