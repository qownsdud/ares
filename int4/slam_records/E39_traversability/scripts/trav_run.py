"""주행 기록 (위치 · 기울기) 위에서: 의자 · 난간을 언제 · 몇 m 에서 보는지, 0.25 m 부풀리기로 막히는 곳"""
import os; HOME = os.path.expanduser("~")          # 기록 · 로그 위치는 홈 아래 (절대 경로를 저장소에 두지 않음)
import json, csv, numpy as np
from scipy import ndimage as nd
R = 0.05; X0, Y0 = -52.0, -8.0
M = np.load("maps.npz"); H = M["H"]; seen = M["seen"]; cur100 = M["cur100"]; cur65 = M["cur65"]; new = M["new_0.15_p95p5"]
def disc(r): n = int(round(r / R)); y, x = np.mgrid[-n:n + 1, -n:n + 1]; return (x * x + y * y) <= (r / R) ** 2 + 1e-6
# 1) 부풀리기 0.25 m 후 로봇 중심이 갈 수 있는 곳 (시작점에서 이어진 곳)
st = (round((1.25 - Y0) / R), round((3.4 - X0) / R)); res = {}
for nm, B in (("cur", cur100), ("new", new)):
    free = seen & ~nd.binary_dilation(B, structure=disc(0.25)); lab, _ = nd.label(free); res[nm] = lab == lab[st]
lost = res["cur"] & ~res["new"]; lab, n = nd.label(lost); sizes = nd.sum(lost, lab, range(1, n + 1))
big = [(int(s), [round(X0 + c[1] * R, 1), round(Y0 + c[0] * R, 1)]) for s, c in zip(sizes, nd.center_of_mass(lost, lab, range(1, n + 1))) if s * R * R >= 0.5]
print(f"갈 수 있는 넓이 지금 {res['cur'].sum() * R * R:.0f} m², 새 방식 {res['new'].sum() * R * R:.0f} m², 잃는 곳 {lost.sum() * R * R:.1f} m²; 0.5 m² 넘게 잃는 덩어리:", sorted(big, reverse=True)[:15])
np.savez_compressed("reach.npz", cur=res["cur"], new=res["new"])
# 2) 카메라 시야 (frustum): 위치 · yaw 는 trace (0.2 s), 몸 기울기는 무시 (매퍼는 TF 로 보정)
CAM_F, CAM_Z, PITCH = 0.32, 0.30, np.radians(18); TH, TV = np.tan(np.radians(87.2 / 2)), np.tan(np.radians(71.1 / 2))
def visible(px, py, yaw, x, y, h):
    cx, cy = px + CAM_F * np.cos(yaw), py + CAM_F * np.sin(yaw); dx0, dy0 = x - cx, y - cy
    f = dx0 * np.cos(yaw) + dy0 * np.sin(yaw); l = -dx0 * np.sin(yaw) + dy0 * np.cos(yaw); dz = h - CAM_Z
    Z = f * np.cos(PITCH) - dz * np.sin(PITCH); u = f * np.sin(PITCH) + dz * np.cos(PITCH)
    return (Z >= 0.20) & (Z <= 2.8) & (np.abs(l) <= TH * Z) & (np.abs(u) <= TV * Z) & ((x - px) ** 2 + (y - py) ** 2 > 0.09)
F = json.load(open(f"{HOME}/ares_logs/night_1215/dwa/furniture.json")); chairs = [f for f in F if f["name"].startswith("SM_Chair_01a")]
targets = []
for f in chairs:
    i0, i1 = int((f["lo"][1] - Y0) / R), int((f["hi"][1] - Y0) / R) + 1; j0, j1 = int((f["lo"][0] - X0) / R), int((f["hi"][0] - X0) / R) + 1
    ii, jj = np.nonzero((H[i0:i1, j0:j1] > 0.10) & (H[i0:i1, j0:j1] < 0.24)); targets.append((f["name"].replace("SM_Chair_", ""), X0 + (jj + j0 + 0.5) * R, Y0 + (ii + i0 + 0.5) * R, H[ii + i0, jj + j0]))
i0, i1, j0, j1 = int((4.4 - Y0) / R), int((4.8 - Y0) / R), int((-44.8 - X0) / R), int((-42.8 - X0) / R)
ii, jj = np.nonzero((H[i0:i1, j0:j1] > 0.04) & (H[i0:i1, j0:j1] < 0.30)); targets.append(("난간 끝", X0 + (jj + j0 + 0.5) * R, Y0 + (ii + i0 + 0.5) * R, H[ii + i0, jj + j0]))
print("난간 끝 칸 높이", np.round(np.sort(targets[-1][3]), 2), "x", np.round(targets[-1][1].min(), 2), np.round(targets[-1][1].max(), 2))
rows = []
for run in ("full_D8", "full_base"):
    T = [r for r in csv.DictReader(open(f"{HOME}/ares_logs/night_1215/dwa/{run}/trace.csv")) if r["robot"] == "robot1"]
    t = np.array([float(r["t"]) for r in T]); P = np.array([[float(r["x"]), float(r["y"]), float(r["yaw"]), float(r["up"])] for r in T])
    for nm, x, y, h in targets:
        d = np.hypot(P[:, 0, None] - x, P[:, 1, None] - y).min(axis=1); k = int(d.argmin())
        if d[k] > 3.0: continue
        vis = np.array([visible(p[0], p[1], p[2], x, y, h).sum() if p[3] >= 0.97 and dd < 3.5 else 0 for p, dd in zip(P, d)])
        first = int(np.argmax(vis >= 2)) if (vis >= 2).any() else None
        rows.append(dict(run=run, what=nm, closest_m=round(float(d[k]), 2), t_closest=round(float(t[k]), 1),
                         first_seen_t=None if first is None else round(float(t[first]), 1), dist_at_first=None if first is None else round(float(d[first]), 2),
                         lead_s=None if first is None else round(float(t[k] - t[first]), 1), frames=int((vis >= 2).sum())))
json.dump(rows, open("detect.json", "w"), indent=0)
print("| 주행 | 대상 | 가장 가까이 (m) | 처음 보는 거리 (m) | 가장 가까워지기 몇 s 전 | 본 장면 수 |")
for r in rows: print(f"| {r['run']} | {r['what']} | {r['closest_m']} | {r['dist_at_first']} | {r['lead_s']} | {r['frames']} |")
