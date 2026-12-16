"""딛을 수 있는 칸 판단 (E39 안 B). 매퍼 옵션 --step-layer (환경변수 INT4_STEP=1) 에서 쓴다. ROS 없이 시험할 수 있게 따로 둔다.

장면 (깊이 영상 한 장) 마다:
  1. 로봇에서 수평 rmax (2.0 m) 안의 점만, 5 cm 칸마다 최고 높이 (점 min_pts 개 이상인 칸만)
  2. 칸마다 반지름 radius (0.15 m) 안 칸들의 하위 q (5%) 높이를 구해
  3. 자기 칸 − 그 값 > rise (0.12 m) 이면 '딛을 수 없음'. E38 걷기 시험은 떠 있는 막대 0.10 m 까지만 5/5 였으나,
     0.10 은 C4 의 가짜 막힘 자리 (보이는 모양이 충돌 모양보다 높은 잔해) 를 더 잡아 0.12 로 올림 (12/16: 받침은 0.10 과 같게 잡음)
쌓기 (매퍼): 딛을 수 없음 +HIT, 딛을 수 있음 −MISS, 1.15 이상이면 100. HIT 0.7 이라 두 장 이상 보여야 막힌다.
"""
import numpy as np

HIT, MISS, LO, HI, OCC = 0.7, 0.5, -3.5, 4.5, 1.15


def disc_offsets(radius, res):
    n = int(round(radius / res))
    dy, dx = np.mgrid[-n:n + 1, -n:n + 1]
    m = dx * dx + dy * dy <= (radius / res) ** 2 + 1e-6
    return np.column_stack((dy[m], dx[m])), n


def frame_step_cells(gx, gy, z, dist, res=0.05, rmax=2.0, radius=0.15, rise=0.12, q=5.0, min_pts=2):
    """gx, gy: 점의 칸 번호 (정수), z: 높이 [m], dist: 로봇에서의 수평 거리 [m].
    돌려줌 (step_gy, step_gx, ok_gy, ok_gx): 딛을 수 없는 칸, 딛을 수 있는 칸 (이 장면에서 본 칸만)"""
    keep = (dist <= rmax) & (z >= -0.10) & (z <= 1.65)
    empty = np.empty(0, np.int64)
    if not np.any(keep):
        return empty, empty, empty, empty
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
    return sy + y0, sx + x0, oy + y0, ox + x0
