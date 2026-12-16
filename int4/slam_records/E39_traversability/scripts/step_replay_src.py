"""한 주행에서 같이 기록한 깊이 · 광선 점으로 입력별 (깊이만 / 광선만 / 둘 다) 안 B 지도를 다시 만든다 (기준 0.12)"""
import os; HOME = os.path.expanduser("~")          # 기록 · 로그 위치는 홈 아래 (절대 경로를 저장소에 두지 않음)
import sys, json, numpy as np
sys.path.insert(0, f"{HOME}/ares-dwa/int4"); import step_layer as S
from scipy import ndimage as nd
D = np.load(sys.argv[1]); x0, y0, R = float(D["x_min"]), float(D["y_min"]), float(D["res"]); o = np.r_[0, np.cumsum(D["n"])]; src = D["src"]
Hh = np.load(f"{HOME}/ares_logs/day_1216/trav/maps.npz")["H"]; flat = nd.maximum_filter(Hh, size=3) < 0.03
B = json.load(open(f"{HOME}/ares_logs/day_1216/legs/base.json"))["SM_Chair_01a7"]; top = np.array(B["top"]); xs, ys = np.array(B["xs"]), np.array(B["ys"])
yy, xx = np.nonzero((top > 0.10) & (top < 0.30)); C = (-44.35, 31.32)
A = np.c_[xs[xx], ys[yy]]; A = A[np.hypot(A[:, 0] - C[0], A[:, 1] - C[1]) > 0.30]; arm = np.unique(np.c_[((A[:, 1] - y0) / R).astype(int), ((A[:, 0] - x0) / R).astype(int)], axis=0)
fi, fj = int((32.3 - y0) / R), int((-44.17 - x0) / R); out = {}
for name, use in (("깊이만", {0}), ("광선만", {1}), ("둘 다", {0, 1})):
    L = np.zeros(Hh.shape, np.float32); seen = np.zeros(Hh.shape, bool)
    for k in range(len(D["n"])):
        if src[k] not in use: continue
        s = slice(o[k], o[k + 1]); sy, sx, oy, ox = S.frame_step_cells(D["gx"][s].astype(np.int64), D["gy"][s].astype(np.int64), D["z"][s], D["d"][s], min_pts=1 if src[k] else 2)
        L[sy, sx] = np.clip(L[sy, sx] + S.HIT, S.LO, S.HI); L[oy, ox] = np.clip(L[oy, ox] - S.MISS, S.LO, S.HI); seen[sy, sx] = seen[oy, ox] = True
    blk = L >= S.OCC; fl = blk & flat; lab, n = nd.label(fl); sz = nd.sum(fl, lab, range(1, n + 1))
    cen = [(round(x0 + (c[1] + .5) * R, 2), round(y0 + (c[0] + .5) * R, 2), int(z)) for c, z in zip(nd.center_of_mass(fl, lab, range(1, n + 1)), sz)]
    out[name] = dict(frames=int(sum(src[k] in use for k in range(len(src)))), blocked=int(blk.sum()), false_flat=int(fl.sum()), groups=cen,
                     near_spot=int(fl[fi - 8:fi + 9, fj - 8:fj + 9].sum()), arm_seen=round(float(seen[arm[:, 0], arm[:, 1]].mean()), 2), arm_blocked=round(float(blk[arm[:, 0], arm[:, 1]].mean()), 2))
    np.save(sys.argv[1].replace("step_frames.npz", f"step_{['깊이만','광선만','둘 다'].index(name)}.npy"), blk)
    print(name, out[name])
json.dump(out, open(sys.argv[1].replace("step_frames.npz", "replay_src.json"), "w"), ensure_ascii=False)
