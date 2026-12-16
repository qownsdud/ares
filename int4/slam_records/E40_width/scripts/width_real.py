"""실제 탐색 지도 (12/15 밤 full_D8 · full_base) 로 A* 부풀리기 0.25 / 0.30 / 0.35 (0.33 올림) 에서 몸이 닿는 넓이 비교, 잃는 곳 · 문 · 사람"""
import os; HOME = os.path.expanduser("~")          # 기록 · 로그 위치는 홈 아래 (절대 경로를 저장소에 두지 않음)
import json, numpy as np
from PIL import Image
from scipy import ndimage as nd
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
P = json.load(open(f"{HOME}/ares_logs/night_1215/placements.json")); people = [(k, *map(float, s.split(",")[:2])) for k, v in P.items() for s in v.split(";")]
REF = np.load(f"{HOME}/ares_logs/night_1215/dwa/hospital_ref.npz"); gr = REF["g"].astype(int)
def sq(m, r): return nd.binary_dilation(m, structure=np.ones((2 * r + 1, 2 * r + 1), bool))
OUT = {}
fig, axs = plt.subplots(1, 2, figsize=(20, 7))
for ax, run in zip(axs, ("full_D8", "full_base")):
    pg = np.flipud(np.array(Image.open(f"{HOME}/ares_logs/night_1215/dwa/{run}/ares_maps/hospital_light_latest.pgm"))); X0, Y0, R = -49.25, -5.2, 0.05
    hard = pg == 0; passable = pg == 254; ij = lambda x, y: (int((y - Y0) / R), int((x - X0) / R)); edt = nd.distance_transform_edt(~hard) * R
    reach, cov = {}, {}
    for r in (5, 6, 7):
        lab, _ = nd.label(passable & ~sq(hard, r), structure=np.ones((3, 3))); reach[r] = lab == lab[ij(3.4, 1.25)]; cov[r] = sq(reach[r], r) & passable
    OUT[run] = {"0.25 m 닿는 넓이": round(float(cov[5].sum() * R * R))}
    img = np.full(pg.shape + (3,), 0.85); img[passable] = 1; img[hard] = 0.15
    for r, col in ((6, (0.95, 0.6, 0.15)), (7, (0.85, 0.2, 0.2))):
        lost = cov[5] & ~cov[r]; lab, n = nd.label(lost, structure=np.ones((3, 3))); regs = []
        for k in range(1, n + 1):
            m = lab == k; a = float(m.sum() * R * R)
            if a < 1.0: continue
            cy, cx = nd.center_of_mass(m)
            door = sq(m, 2) & reach[5] & ~reach[r] & sq(reach[r], r + 2) if False else (reach[5] & sq(hard, r) & ~sq(hard, 5) & sq(m, r + 1) & sq(reach[r], r + 2))
            dy, dx = np.nonzero(door)
            d = dict(area_m2=round(a, 1), center=(round(X0 + (cx + .5) * R, 1), round(Y0 + (cy + .5) * R, 1)),
                     door=(round(X0 + (np.median(dx) + .5) * R, 2), round(Y0 + (np.median(dy) + .5) * R, 2)) if len(dx) else None,
                     door_gap_m=round(2 * float(edt[door].max()), 2) if len(dx) else None,
                     people=[f"{p[0]} ({p[1]}, {p[2]})" for p in people if (lambda i, j: 0 <= i < pg.shape[0] and 0 <= j < pg.shape[1] and m[i, j])(*ij(p[1], p[2]))])
            if r == 7 and cov[6][m].mean() < 0.5: d["0.30 에서도 잃음"] = True
            regs.append(d)
            if r == 6 or not d.get("0.30 에서도 잃음"): img[m] = col
        regs.sort(key=lambda d: -d["area_m2"]); key = "0.30 m" if r == 6 else "0.35 m (0.33 올림)"
        OUT[run][key] = dict(lost_m2=round(sum(d["area_m2"] for d in regs), 1), regions=regs)
        for d in regs[:6]:
            if d["door"]: ax.plot(*d["door"], "x", color=col, ms=12, mew=3); ax.annotate(f'{d["area_m2"]} m²', d["door"], xytext=(6, 6), textcoords="offset points", fontsize=9)
    ax.imshow(img, origin="lower", extent=(X0, X0 + pg.shape[1] * R, Y0, Y0 + pg.shape[0] * R))
    for k, x, y in people: ax.plot(x, y, "o", ms=7, mfc=(0.2, 0.4, 0.9), mec="white")
    ax.set_title(f"{run}: orange = lost at A* 0.30 m, red = also lost at 0.35 m (0.33 ceil), x = door, blue = people (15)"); ax.set_xlim(-50, 28); ax.set_ylim(-6, 38); ax.set_aspect("equal")
fig.tight_layout(); fig.savefig(f"{HOME}/ares_logs/day_1216/width/offline/width_real.png", dpi=100)
json.dump(OUT, open(f"{HOME}/ares_logs/day_1216/width/offline/width_real.json", "w"), ensure_ascii=False, indent=1); print(json.dumps(OUT, ensure_ascii=False, indent=1))
