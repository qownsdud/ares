"""오프라인: 지금 높이 구간 방식 vs 딛을 수 있는 칸 (높이 차 > 0.10 m) — 완벽한 높이 지도 (hscan) 기준"""
import os; HOME = os.path.expanduser("~")          # 기록 · 로그 위치는 홈 아래 (절대 경로를 저장소에 두지 않음)
import json, time, numpy as np
from PIL import Image
from scipy import ndimage as nd
R = 0.05; X0, Y0 = -52.0, -8.0
H = np.nan_to_num(np.load("T165.npy"), nan=0.0).astype(np.float32)     # 5 cm 칸 최고 높이 (≤ 1.65)
RUN = f"{HOME}/ares_logs/night_1215/dwa/full_D8"
pg = np.flipud(np.array(Image.open(f"{RUN}/ares_maps/hospital_light_latest.pgm")))      # origin -49.25, -5.2
G = np.full(H.shape, 205, np.uint8); oi, oj = round((-5.2 - Y0) / R), round((-49.25 - X0) / R); G[oi:oi + pg.shape[0], oj:oj + pg.shape[1]] = pg
seen = G != 205; walls = (G == 0) & (H < 0.07)                         # 라이다만 본 벽 (높이 광선은 벽 안에서 시작해 바닥을 침)
def disc(r): n = int(round(r / R)); y, x = np.mgrid[-n:n + 1, -n:n + 1]; return (x * x + y * y) <= (r / R) ** 2 + 1e-6
def rng(Hm, r, how):
    fp = disc(r)
    if how == "maxmin": return nd.maximum_filter(Hm, footprint=fp) - nd.minimum_filter(Hm, footprint=fp)
    return nd.percentile_filter(Hm, 95, footprint=fp) - nd.percentile_filter(Hm, 5, footprint=fp)
cur65 = seen & (H >= 0.12) & (H < 0.24); cur100 = (seen & (H >= 0.24)) | walls
NEW = {}
for r in (0.10, 0.15):
    for how in ("p95p5", "maxmin"):
        t = time.time(); D = rng(H, r, how); NEW[(r, how)] = dict(block=(seen & ((D > 0.10) | (H > 0.10))) | walls, by_range=seen & (D > 0.10), dt=time.time() - t)
np.savez_compressed("maps.npz", H=H, seen=seen, walls=walls, cur65=cur65, cur100=cur100, **{f"new_{r}_{h}": v["block"] for (r, h), v in NEW.items()})
# 1회 계산 시간: 로봇 주변 창 (4 m · 6 m)
tm = {}
for W in (4.0, 6.0):
    n = int(W / R); sub = H[400:400 + n, 900:900 + n].copy()
    for (r, how) in NEW:
        t = time.time(); [rng(sub, r, how) for _ in range(20)]; tm[f"{W:.0f}m_{r}_{how}"] = round((time.time() - t) / 20 * 1000, 2)
print("time ms", tm)
# 의자
F = json.load(open(f"{HOME}/ares_logs/night_1215/dwa/furniture.json")); chairs = [f for f in F if f["name"].startswith("SM_Chair_01a")]
def cells(f, pad=0.0):
    i0, i1 = int((f["lo"][1] - pad - Y0) / R), int((f["hi"][1] + pad - Y0) / R) + 1; j0, j1 = int((f["lo"][0] - pad - X0) / R), int((f["hi"][0] + pad - X0) / R) + 1; return slice(i0, i1), slice(j0, j1)
lethal = disc(0.25)
out = []
for f in chairs:
    s = cells(f); h = H[s]; arm = (h > 0.10) & (h < 0.24)
    nb = NEW[(0.15, "p95p5")]["block"][s]
    out.append(dict(name=f["name"], c=[round((f["lo"][0] + f["hi"][0]) / 2, 2), round((f["lo"][1] + f["hi"][1]) / 2, 2)], seen=float(seen[s].mean()), arm_cells=int(arm.sum()),
                    cur65=int((cur65[s] & arm).sum()), cur100=int((cur100[s] & arm).sum()), new=int((nb & arm).sum())))
json.dump(out, open("chairs.json", "w"), indent=0)
for o in out: print(o)
# 계단 난간 끝 (-43.3, 4.6)
s = (slice(int((4.4 - Y0) / R), int((4.8 - Y0) / R)), slice(int((-44.0 - X0) / R), int((-42.8 - X0) / R)))
print("rail: H", H[s].max(axis=0).round(2), "\n cur65", cur65[s].any(axis=0).astype(int), "\n cur100", cur100[s].any(axis=0).astype(int), "\n new", NEW[(0.15, 'p95p5')]['block'][s].any(axis=0).astype(int))
# 평지 (완벽 높이) 에서 바뀌는 칸 · 낮은 둔덕
for (r, how), v in NEW.items():
    add = v["block"] & ~cur100; print(f"new r{r} {how}: 막힘 {v['block'].sum()}, 지금 100 이 아닌데 막힘 {add.sum()} (지금 65 였던 것 {(add & cur65).sum()}, 지금 0 이던 것 {(add & ~cur65).sum()}) 계산 {v['dt']:.2f}s 전체")
