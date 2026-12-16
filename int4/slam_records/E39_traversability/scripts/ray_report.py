import os; HOME = os.path.expanduser("~")          # 기록 · 로그 위치는 홈 아래 (절대 경로를 저장소에 두지 않음)
import sys, json, csv, math, subprocess, numpy as np
from scipy import ndimage as nd
from pathlib import Path
L = Path(sys.argv[1]); subprocess.run(["python3", f"{HOME}/ares_logs/day_1216/stepDWA/analyze.py", str(L)], capture_output=True)
flat = np.load(f"{HOME}/ares_logs/day_1216/trav/flat_strict.npy")
for m in json.load(open(L / "metrics.json")):
    d = L / m["run"]; r = json.load(open(d / "result.json")); G = np.load(d / "ares_maps/grid_latest.npz"); st, g = G["step"], G["grid"]; x0, y0, R = float(G["x_min"]), float(G["y_min"]), float(G["res"])
    fi, fj = int((32.3 - y0) / R), int((-44.17 - x0) / R); fl = st & flat
    # 문틀: 출발점 아래 문짝 줄 (y≈31.6, x -42.9..-42.1) 과 그 끝 (-43.4, 31.6) 둘레의 라이다 100 칸
    wall = (g == 100) & ~st; yy, xx = np.nonzero(wall); W = np.c_[x0 + (xx + .5) * R, y0 + (yy + .5) * R]
    W = W[(W[:, 0] > -43.7) & (W[:, 0] < -42.0) & (W[:, 1] > 31.3) & (W[:, 1] < 31.9)]
    T = [x for x in csv.DictReader(open(L / "trace.csv")) if x["robot"] == "robot1" and r["t_start"] <= float(x["t"]) <= r["t_end"]]; best = 9.0
    for x in T:
        px, py, yaw = float(x["x"]), float(x["y"]), float(x["yaw"]); c, s = math.cos(yaw), math.sin(yaw)
        loc = (W - [px, py]) @ np.array([[c, -s], [s, c]]); q = np.clip(np.abs(loc) - [0.33, 0.16], 0, None); best = min(best, float(np.hypot(q[:, 0], q[:, 1]).min()) if len(W) else 9)
    print(f"{m['run']}: 도착 {m['time']} s, 받침 올라탐 {m['contacts']}번, 최대 기울기 {m['tilt_near']}°, 몸–받침 {m['body_arm_min']} m (중심 {m['centre_arm_min']}), 되돌기 {m['retreat']}번, "
          f"의자 앞 멈춤 {m['stop_s']} s, 가짜 자리 근처 멈춤 {m['near_fake_stop_s']} s, 직선 대체 {m['straight']}, 가짜 막힘 {int(fl.sum())}칸 (그 자리 {int(fl[fi-8:fi+9, fj-8:fj+9].sum())}), 몸–문틀 {best:.2f} m")
