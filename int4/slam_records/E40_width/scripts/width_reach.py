"""A* 막힘 부풀리기 (정사각 부풀리기 = 플래너 dilate_mask 와 같음) 를 넓힐 때 새로 막히는 문 · 통로와 잃는 넓이 (병원 기준 지도)"""
import os; HOME = os.path.expanduser("~")          # 기록 · 로그 위치는 홈 아래 (절대 경로를 저장소에 두지 않음)
import json, glob, csv, numpy as np
from scipy import ndimage as nd
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
plt.rcParams["font.family"] = ["NanumGothic", "DejaVu Sans"]
REF = np.load(f"{HOME}/ares_logs/night_1215/dwa/hospital_ref.npz"); g = REF["g"].astype(int); X0, Y0, R = float(REF["ox"]), float(REF["oy"]), float(REF["res"])
hard = g >= 90; known = g >= 0; passable = known & ~hard
P = json.load(open(f"{HOME}/ares_logs/night_1215/placements.json")); people = [(k, *map(float, s.split(",")[:2])) for k, v in P.items() for s in v.split(";")]
ij = lambda x, y: (int((y - Y0) / R), int((x - X0) / R))
def sq(m, r): return nd.binary_dilation(m, structure=np.ones((2 * r + 1, 2 * r + 1), bool))
START = (3.4, 1.25)
CASES = {"0.25 m (5칸, 지금)": 5, "0.30 m (6칸)": 6, "0.33 m (올림 7칸 = 0.35 m)": 7}
reach, out = {}, {}
for name, r in CASES.items():
    ok = passable & ~sq(hard, r); lab, _ = nd.label(ok, structure=np.ones((3, 3))); si = ij(*START); reach[r] = lab == lab[si]
base = reach[5]; edt = nd.distance_transform_edt(~hard) * R
for name, r in CASES.items():
    if r == 5: continue
    cut = base & ~sq(hard, r) & ~reach[r]                    # 0.25 에서는 갈 수 있던 몸 중심 자리 중, r 에서는 본 덩어리와 끊긴 곳
    lab, n = nd.label(cut, structure=np.ones((3, 3))); regs = []
    for k in range(1, n + 1):
        m = lab == k; a = m.sum() * R * R
        if a < 0.5: continue
        cov = sq(m, r) & passable; area = float(cov.sum() * R * R)             # 그 몸 중심 자리에서 몸이 닿는 넓이
        cy, cx = nd.center_of_mass(m)
        # 끊긴 곳 (문): 0.25 로는 열려 있고 r 로는 막힌 칸 중 이 덩어리와 본 덩어리 둘 다에 닿는 칸
        newb = base & sq(hard, r); door = newb & sq(m, 2) & sq(reach[r], r + 2)
        dy, dx = np.nonzero(door); gap = float(2 * edt[door].max()) if door.any() else None
        dxy = (round(X0 + (dx.mean() + .5) * R, 2), round(Y0 + (dy.mean() + .5) * R, 2)) if door.any() else None
        inside = [p for p in people if (lambda i, j: 0 <= i < g.shape[0] and 0 <= j < g.shape[1] and sq(m, r + 10)[i, j])(*ij(p[1], p[2]))]
        regs.append(dict(center=(round(X0 + (cx + .5) * R, 2), round(Y0 + (cy + .5) * R, 2)), centre_m2=round(float(a), 2), area_m2=round(area, 1), door=dxy, gap_m=round(gap, 2) if gap else None, people=inside))
    out[name] = sorted(regs, key=lambda d: -d["area_m2"])
    print(name, "끊긴 곳", len(regs), "잃는 넓이 합", round(sum(d["area_m2"] for d in regs), 1), "m²")
    for d in out[name]: print("   ", d)
# 문 폭 (C2 문, C4 문) — 자리에서 가장 넓은 틈 2 × 벽까지 거리
for nm, (x, y) in {"C2 문 근처": (-43.0, 7.0), "C4 문 (출발점 남쪽)": (-43.0, 31.6)}.items():
    i, j = ij(x, y); w = edt[i - 30:i + 31, j - 30:j + 31]; print(nm, "주변 1.5 m 안 가장 큰 2×벽 거리", round(2 * float(w.max()), 2))
# 실제 Go2 가 지나간 곳: 지난 주행 궤적에서 몸 중심–벽 거리가 가장 작았던 곳
mins = []
for f in glob.glob(f"{HOME}/ares_logs/night_1215/dwa/*/trace.csv") + glob.glob(f"{HOME}/ares_logs/night_1215/dwa/batch*/trace.csv"):
    for x in csv.DictReader(open(f)):
        if x["robot"] != "robot1" or float(x["up"]) < 0.9: continue
        i, j = ij(float(x["x"]), float(x["y"]))
        if 0 <= i < g.shape[0] and 0 <= j < g.shape[1]: mins.append((float(edt[i, j]), round(float(x["x"]), 2), round(float(x["y"]), 2), f.split("/")[-2]))
mins.sort(); print("궤적 몸 중심–벽 (기준 지도) 가장 작은 5", mins[:5])
json.dump(dict(regions=out, trace_min=mins[:20]), open(f"{HOME}/ares_logs/day_1216/width/offline/width_reach.json", "w"), ensure_ascii=False, indent=1)
# 그림
fig, ax = plt.subplots(figsize=(16, 9.5)); img = np.full(g.shape + (3,), 0.85); img[passable] = 1.0; img[hard] = 0.15
img[base & ~reach[6] & ~sq(hard, 6)] = (0.95, 0.65, 0.2); img[base & ~reach[7] & ~sq(hard, 7) & reach[6]] = (0.85, 0.25, 0.25)
ax.imshow(img, origin="lower", extent=(X0, X0 + g.shape[1] * R, Y0, Y0 + g.shape[0] * R))
for k, x, y in people: ax.plot(x, y, "o", ms=7, mfc=(0.2, 0.4, 0.9), mec="white")
for name, regs in out.items():
    for d in regs:
        if d["door"]: ax.annotate(f'{d["area_m2"]} m²', d["door"], xytext=(5, 5), textcoords="offset points", fontsize=8)
ax.set_title("A* 막힘 부풀리기를 넓히면 끊기는 곳 — 주황: 0.30 m 에서 끊김, 빨강: 0.33 m (7칸) 에서 더 끊김, 파랑: 사람 15명")
ax.set_xlim(-50, 28); ax.set_ylim(-6, 38); ax.set_aspect("equal"); fig.tight_layout(); fig.savefig(f"{HOME}/ares_logs/day_1216/width/offline/width_reach.png", dpi=110)
