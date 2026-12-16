"""평지 가짜 막힘 (합성): 지난 주행 D8 robot1 위치 (5 Hz) 에서 카메라가 보는 칸에 각도 오차를 넣은 높이를 만들고, 장면마다 판단 → 로그 오즈 (+1.35 / -0.5, 1.15 이상 막힘; 지금 매퍼와 같은 값)
각도 오차: 깊이 영상과 TF 시각 차 · 자세 추정 오차를 뭉뚱그린 것. z 오차 = 앞 거리 × εp + 옆 거리 × εr, 장면마다 새로 뽑음"""
import os; HOME = os.path.expanduser("~")          # 기록 · 로그 위치는 홈 아래 (절대 경로를 저장소에 두지 않음)
import csv, sys, time, json, numpy as np
from scipy import ndimage as nd
R = 0.05; X0, Y0 = -52.0, -8.0
M = np.load("maps.npz"); H = M["H"]
def disc(r): n = int(round(r / R)); y, x = np.mgrid[-n:n + 1, -n:n + 1]; return (x * x + y * y) <= (r / R) ** 2 + 1e-6
flat = (nd.maximum_filter(H, footprint=disc(0.40)) < 0.01)          # 0.4 m 안이 모두 평평한 칸
T = [r for r in csv.DictReader(open(f"{HOME}/ares_logs/night_1215/dwa/full_D8/trace.csv")) if r["robot"] == "robot1"]
P = np.array([[float(r["x"]), float(r["y"]), float(r["yaw"]), float(r["up"])] for r in T]); P = P[P[:, 3] >= 0.97]
W = 64; yy, xx = np.mgrid[-W:W, -W:W]
CAM_F, CAM_Z, PITCH = 0.32, 0.30, np.radians(18); TH, TV = np.tan(np.radians(43.6)), np.tan(np.radians(35.55))
res = {}
for sig in (0.5, 1.0, 2.0):
    rs = np.random.default_rng(0)
    for r in (0.10, 0.15):
        for mode in ("frame", "maxmap"):
            L = np.zeros(H.shape, np.float32); seenF = np.zeros(H.shape, bool); MX = np.full(H.shape, -9, np.float32); t0 = time.time()
            for px, py, yaw, up in P:
                ci, cj = int((py - Y0) / R), int((px - X0) / R); I = ci + yy; J = cj + xx
                ok = (I >= 0) & (I < H.shape[0]) & (J >= 0) & (J < H.shape[1]); I = np.clip(I, 0, H.shape[0] - 1); J = np.clip(J, 0, H.shape[1] - 1)
                x = X0 + (J + 0.5) * R; y = Y0 + (I + 0.5) * R; h = H[I, J]
                cx, cy = px + CAM_F * np.cos(yaw), py + CAM_F * np.sin(yaw); dx, dy = x - cx, y - cy
                f = dx * np.cos(yaw) + dy * np.sin(yaw); l = -dx * np.sin(yaw) + dy * np.cos(yaw); dz = h - CAM_Z
                Z = f * np.cos(PITCH) - dz * np.sin(PITCH); u = f * np.sin(PITCH) + dz * np.cos(PITCH)
                vis = ok & (Z >= 0.2) & (Z <= 2.8) & (np.abs(l) <= TH * Z) & (np.abs(u) <= TV * Z) & ((x - px) ** 2 + (y - py) ** 2 > 0.09)
                ep, er = np.radians(rs.normal(0, sig, 2)); hm = np.where(vis, h + f * ep + l * er, np.nan)
                if mode == "frame":
                    lo = nd.minimum_filter(np.where(vis, hm, 9.0), footprint=disc(r))
                    hit = vis & (hm - lo > 0.10); fl = vis & ~hit
                    L[I[hit], J[hit]] = np.clip(L[I[hit], J[hit]] + 1.35, -3.5, 4.5); L[I[fl], J[fl]] = np.clip(L[I[fl], J[fl]] - 0.5, -3.5, 4.5)
                else:
                    MX[I[vis], J[vis]] = np.maximum(MX[I[vis], J[vis]], hm[vis])
                seenF[I[vis], J[vis]] = True
            if mode == "frame": B = L >= 1.15
            else:
                Hm = np.where(MX > -9, MX, 9.0); B = seenF & (Hm - nd.minimum_filter(Hm, footprint=disc(r)) > 0.10)
            m = seenF & flat; res[f"{sig}|{r}|{mode}"] = dict(flat_cells=int(m.sum()), false=int((B & m).sum()), rate=round(float((B & m).mean() / max(m.mean(), 1e-9)) * 100, 3), s=round(time.time() - t0))
            print(sig, r, mode, res[f"{sig}|{r}|{mode}"], flush=True)
json.dump(res, open("flat_noise.json", "w"), indent=0)
