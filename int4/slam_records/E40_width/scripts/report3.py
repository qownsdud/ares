"""한 번씩: 도착, 되돌기, 멈춤, 받침 · 문틀 · 벽 접촉 (몸 상자 0.66 × 0.32 추정), 몸–장애물 최소 거리, A* 길 못 찾음 (직선 대체)"""
import os; HOME = os.path.expanduser("~")          # 기록 · 로그 위치는 홈 아래 (절대 경로를 저장소에 두지 않음)
import sys, json, csv, math, subprocess, numpy as np
from pathlib import Path
L = Path(sys.argv[1]); subprocess.run(["python3", f"{HOME}/ares_logs/day_1216/stepDWA/analyze.py", str(L)], capture_output=True)
MET = {m["run"]: m for m in json.load(open(L / "metrics.json"))}
TR = list(csv.DictReader(open(L / "trace.csv")))
def boxd(W, px, py, yaw):
    if not len(W): return 9.0, None
    c, s = math.cos(yaw), math.sin(yaw); loc = (W - [px, py]) @ np.array([[c, -s], [s, c]]); q = np.clip(np.abs(loc) - [0.33, 0.16], 0, None); d = np.hypot(q[:, 0], q[:, 1]); k = d.argmin(); return float(d[k]), W[k]
rows = []
for d in sorted(p for p in L.iterdir() if (p / "result.json").exists()):
    r = json.load(open(d / "result.json")); m = MET.get(d.name, {}); G = np.load(d / "ares_maps/grid_latest.npz"); g = G["grid"]; st = G["step"] if "step" in G.files else np.zeros_like(g, bool)
    x0, y0, R = float(G["x_min"]), float(G["y_min"]), float(G["res"]); T = [x for x in TR if x["robot"] == "robot1" and r["t_start"] <= float(x["t"]) <= r["t_end"]]
    if not T: continue
    xs = np.array([float(x["x"]) for x in T]); ys = np.array([float(x["y"]) for x in T])
    i0, i1, j0, j1 = int((ys.min() - 1.5 - y0) / R), int((ys.max() + 1.5 - y0) / R), int((xs.min() - 1.5 - x0) / R), int((xs.max() + 1.5 - x0) / R)
    yy, xx = np.nonzero((g[i0:i1, j0:j1] == 100) & ~st[i0:i1, j0:j1]); W = np.c_[x0 + (xx + j0 + .5) * R, y0 + (yy + i0 + .5) * R]
    door = W[(W[:, 0] > -43.7) & (W[:, 0] < -42.0) & (W[:, 1] > 31.3) & (W[:, 1] < 31.9)] if r["course"] == "C4" else W[:0]
    near = []; dmin = 9.0; ddoor = 9.0; touch_t = []
    for x in T[::2]:
        px, py, yaw = float(x["x"]), float(x["y"]), float(x["yaw"]); dd, w = boxd(W, px, py, yaw); dmin = min(dmin, dd)
        if dd < 0.02: touch_t.append(float(x["t"]) - r["t_start"])
        if len(door): ddoor = min(ddoor, boxd(door, px, py, yaw)[0])
    # 접촉 횟수: 0.02 m 안 이 1 s 넘게 떨어져 다시 생기면 새 번
    n_touch = sum(1 for a, b in zip([-9] + touch_t, touch_t) if b - a > 1.0)
    rows.append(dict(run=d.name, arrived=r.get("arrived"), time=m.get("time"), retreat=m.get("retreat"), stop_s=m.get("stop_all_s"), chair_stop_s=m.get("stop_s"), base_climb=m.get("contacts") if r["course"] == "C4" else None,
                     tilt=m.get("tilt_near") if r["course"] == "C4" else None, body_base=m.get("body_arm_min") if r["course"] == "C4" else None,
                     door_m=round(ddoor, 2) if r["course"] == "C4" else None, body_obst_min=round(dmin, 2), touch_n=n_touch, touch_s=round(len(touch_t) * 2 * 0.1, 1) if False else len(touch_t), astar_fail=m.get("straight")))
for x in rows: print(x)
json.dump(rows, open(L / "report3.json", "w"), ensure_ascii=False, indent=1)
