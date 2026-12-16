"""안 B 끔 vs 켬 (C4): 받침 접촉 (발 추정), 기울기, A* 길 · 몸과 받침 거리, 의자 앞 멈춤, 평지 가짜 막힘"""
import os; HOME = os.path.expanduser("~")          # 기록 · 로그 위치는 홈 아래 (절대 경로를 저장소에 두지 않음)
import csv, json, math, sys, numpy as np
from pathlib import Path
L = Path(sys.argv[1]); B = json.load(open(f"{HOME}/ares_logs/day_1216/legs/base.json"))["SM_Chair_01a7"]
top = np.array(B["top"]); xs, ys = np.array(B["xs"]), np.array(B["ys"])
yy, xx = np.nonzero((top > 0.10) & (top < 0.30)); A = np.c_[xs[xx], ys[yy]]          # 받침 (1 cm 칸, 높이 0.10~0.30)
py, px = np.nonzero((top >= 0.30) & (top < 0.45)); C = (xs[px].mean(), ys[py].mean())
FEET = np.array([[0.19, 0.14], [0.19, -0.14], [-0.19, 0.14], [-0.19, -0.14]])
BODY = np.array([0.33, 0.16])        # 몸 (다리 포함) 반 길이 · 반 폭 [m], Go2 서 있을 때 약 0.66 × 0.32 (추정)
TR = [r for r in csv.DictReader(open(L / "trace.csv")) if r["robot"] == "robot1"]
def amin(px_, py_): return float(np.min(np.hypot(A[:, 0] - px_, A[:, 1] - py_)))
out = []
for d in sorted(p for p in L.iterdir() if p.is_dir() and (p / "result.json").exists()):
    r = json.load(open(d / "result.json"))
    P = np.array([[float(x[k]) for k in ("t", "x", "y", "z", "yaw", "up", "vx", "vy")] for x in TR if r["t_start"] <= float(x["t"]) <= r["t_end"]])
    dc = np.hypot(P[:, 1] - C[0], P[:, 2] - C[1]); near = dc < 1.3
    fmin = np.full(len(P), 9.0); bmin = np.full(len(P), 9.0)
    for i in np.flatnonzero(near):
        c, s = math.cos(P[i, 4]), math.sin(P[i, 4]); R = np.array([[c, s], [-s, c]])
        F = P[i, 1:3] + FEET @ R; fmin[i] = np.min(np.hypot(F[:, None, 0] - A[None, :, 0], F[:, None, 1] - A[None, :, 1]))
        loc = (A - P[i, 1:3]) @ R.T                     # 받침 점을 몸 좌표로
        q = np.clip(np.abs(loc) - BODY, 0, None); bmin[i] = float(np.min(np.hypot(q[:, 0], q[:, 1])))
    z0 = np.median(P[:, 3]); tilt = np.degrees(np.arccos(np.clip(P[:, 5], -1, 1)))
    on = (fmin < 0.04) & ((P[:, 3] - z0 > 0.04) | (tilt > 8)); ev = int(np.sum(on[1:] & ~on[:-1]) + on[0])
    dt = float(np.median(np.diff(P[:, 0])))
    stop = near & (np.hypot(P[:, 6], P[:, 7]) < 0.05)
    pm = 9.0
    for _, path in r.get("paths", []):
        for (x, y) in path:
            if math.hypot(x - C[0], y - C[1]) < 1.3: pm = min(pm, amin(x, y))
    o = dict(run=d.name, arrived=r["arrived"], time=round(r.get("time", 0), 1), contacts=ev, on_bar_s=round(float(on.sum()) * dt, 1), foot_arm_min=round(float(fmin.min()), 3),
             tilt_near=round(float(tilt[near].max()), 1) if near.any() else None, tilt_all=round(float(tilt.max()), 1), path_arm_min=round(pm, 2), centre_arm_min=round(float(min(amin(x, y) for x, y in P[near, 1:3])), 2) if near.any() else None,
             body_arm_min=round(float(bmin.min()), 3), stop_s=round(float(stop.sum()) * dt, 1), n_paths=len(r.get("paths", [])))
    g = d / "ares_maps" / "grid_latest.npz"
    if g.exists():
        G = np.load(g); grid = G["grid"]; o["cells100"] = int((grid == 100).sum()); o["cells65"] = int((grid == 65).sum()); o["step_cells"] = int(G["step"].sum()) if G["step"].size else 0
    sp = np.hypot(P[:, 6], P[:, 7]); st0 = P[0, 1:3]
    leave = np.flatnonzero(np.hypot(P[:, 1] - st0[0], P[:, 2] - st0[1]) > 0.5)
    fake = np.hypot(P[:, 1] + 44.17, P[:, 2] - 32.3) < 1.0
    o.update(leave_start_s=round(float(P[leave[0], 0] - P[0, 0]), 1) if len(leave) else None, near_fake_stop_s=round(float((fake & (sp < 0.05)).sum()) * dt, 1),
             stop_all_s=round(float((sp < 0.05).sum()) * dt, 1), straight=r.get("straight", 0) or 0,
             retreat=(d / "controller.log").read_text(errors="ignore").count("RETREAT"), course=r.get("course"))
    out.append(o); print(o)
json.dump(out, open(L / "metrics.json", "w"), indent=0, ensure_ascii=False)
