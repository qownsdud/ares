"""기록한 장면 점으로 안 B 를 다시 계산: 기준 0.10/0.12/0.14, 가짜 자리 (-44.17, 32.3) 높이 차 분포"""
import os; HOME = os.path.expanduser("~")          # 기록 · 로그 위치는 홈 아래 (절대 경로를 저장소에 두지 않음)
import sys, json, numpy as np
sys.path.insert(0, f"{HOME}/ares-dwa/int4"); import step_layer as S
from scipy import ndimage as nd
from pathlib import Path
L = Path(f"{HOME}/ares_logs/day_1216/stepDump")
Hh = np.load(f"{HOME}/ares_logs/day_1216/trav/maps.npz")["H"]; flat = nd.maximum_filter(Hh, size=3) < 0.03
B = json.load(open(f"{HOME}/ares_logs/day_1216/legs/base.json"))["SM_Chair_01a7"]; top = np.array(B["top"]); xs, ys = np.array(B["xs"]), np.array(B["ys"])
yy, xx = np.nonzero((top > 0.10) & (top < 0.30)); C = (-44.35, 31.32)
A = np.c_[xs[xx], ys[yy]]; A = A[np.hypot(A[:, 0] - C[0], A[:, 1] - C[1]) > 0.30]
def rise_cells(gx, gy, z, res=0.05, radius=0.15, q=5.0, min_pts=2):          # step_layer 와 같은 계산, 칸마다 (높이, 주변 하위 5%) 를 돌려줌
    off, n = S.disc_offsets(radius, res); x0, y0 = gx.min() - n, gy.min() - n; w, h = int(gx.max() - x0 + n + 1), int(gy.max() - y0 + n + 1)
    li = (gy - y0) * w + (gx - x0); cnt = np.bincount(li, minlength=h * w); mx = np.full(h * w, -np.inf, np.float32); np.maximum.at(mx, li, z)
    hc = np.where(cnt >= min_pts, mx, np.inf).reshape(h, w); st = np.full((len(off), h, w), np.inf, np.float32)
    for k, (dy, dx) in enumerate(off): st[k, max(0, dy):h + min(0, dy), max(0, dx):w + min(0, dx)] = hc[max(0, -dy):h - max(0, dy), max(0, -dx):w - max(0, dx)]
    st.sort(axis=0); nv = np.isfinite(st).sum(0); pos = (q / 100) * np.maximum(nv - 1, 0); lo = np.floor(pos).astype(int); hi = np.minimum(lo + 1, np.maximum(nv - 1, 0))
    a = np.take_along_axis(st, lo[None], 0)[0]; b = np.take_along_axis(st, hi[None], 0)[0]
    with np.errstate(invalid="ignore"): low = a + (b - a) * (pos - lo)
    ii, jj = np.nonzero(np.isfinite(hc)); return ii + y0, jj + x0, hc[ii, jj], low[ii, jj]
res = {}; fake = []
for run in sorted(p for p in L.iterdir() if (p / "step_frames.npz").exists()):
    D = np.load(run / "step_frames.npz"); x0, y0, R = float(D["x_min"]), float(D["y_min"]), float(D["res"]); ofs = np.r_[0, np.cumsum(D["n"])]
    lo = {th: np.zeros(Hh.shape, np.float32) for th in (0.10, 0.12, 0.14)}
    fi, fj = int((32.3 - y0) / R), int((-44.17 - x0) / R)
    for k in range(len(D["n"])):
        s = slice(ofs[k], ofs[k + 1]); gx, gy, z = D["gx"][s].astype(np.int64), D["gy"][s].astype(np.int64), D["z"][s]
        if len(gx) == 0: continue
        ii, jj, hc, low = rise_cells(gx, gy, z); r = hc - low
        for th, Lg in lo.items():
            st = r > th; Lg[ii[st], jj[st]] = np.clip(Lg[ii[st], jj[st]] + S.HIT, S.LO, S.HI); Lg[ii[~st], jj[~st]] = np.clip(Lg[ii[~st], jj[~st]] - S.MISS, S.LO, S.HI)
        m = np.hypot(ii - fi, jj - fj) <= 5                       # 가짜 자리 0.25 m 안
        for a, b, h_, l_ in zip(ii[m], jj[m], hc[m], low[m]): fake.append(dict(run=run.name, t=float(D["t"][k]), i=int(a), j=int(b), h=float(h_), low=float(l_), rise=float(h_ - l_), true_h=float(Hh[a, b]),
                                                                                  dist=float(np.hypot(D["bx"][k] - (x0 + (b + .5) * R), D["by"][k] - (y0 + (a + .5) * R)))))
    for th, Lg in lo.items():
        blk = Lg >= S.OCC; seen_cells = Lg != 0
        ai, aj = ((A[:, 1] - y0) / R).astype(int), ((A[:, 0] - x0) / R).astype(int); arm = np.unique(np.c_[ai, aj], axis=0)
        fl = blk & flat; lab, n = nd.label(fl)
        res[f"{run.name}|{th}"] = dict(blocked=int(blk.sum()), false_flat=int(fl.sum()), false_groups=int(n), false_near_spot=int(fl[fi - 8:fi + 9, fj - 8:fj + 9].sum()),
                                      arm_blocked=round(float(blk[arm[:, 0], arm[:, 1]].mean()), 2), frames=int(len(D["n"])))
        print(run.name, th, res[f"{run.name}|{th}"])
json.dump(dict(res=res, fake=fake), open(L / "replay.json", "w"))
F = [f for f in fake]; r = np.array([f["rise"] for f in F]); h = np.array([f["h"] for f in F]); th_ = np.array([f["true_h"] for f in F])
print("가짜 자리 0.25 m 안 칸-장면", len(F), "실제 높이 (스캔) 최대", th_.max().round(3))
print("  잰 높이 분위 5/25/50/75/95/max", np.percentile(h, [5, 25, 50, 75, 95, 100]).round(3))
print("  높이 차 분위 5/25/50/75/95/max", np.percentile(r, [5, 25, 50, 75, 95, 100]).round(3))
for t in (0.10, 0.12, 0.14): print(f"  높이 차 > {t}: {np.mean(r > t):.1%}")
