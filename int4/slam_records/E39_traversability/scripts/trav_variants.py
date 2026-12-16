import os; HOME = os.path.expanduser("~")          # 기록 · 로그 위치는 홈 아래 (절대 경로를 저장소에 두지 않음)
import csv, json, numpy as np
from scipy import ndimage as nd
R = 0.05; X0, Y0 = -52.0, -8.0
M = np.load("maps.npz"); H = M["H"]; seen = M["seen"]; cur100 = M["cur100"]; walls = M["walls"]
def disc(r): n = int(round(r / R)); y, x = np.mgrid[-n:n + 1, -n:n + 1]; return (x * x + y * y) <= (r / R) ** 2 + 1e-6
def rng(r, how):
    fp = disc(r)
    if how == "maxmin": return nd.maximum_filter(H, footprint=fp) - nd.minimum_filter(H, footprint=fp)
    return nd.percentile_filter(H, 95, footprint=fp) - nd.percentile_filter(H, 5, footprint=fp)
floor_loc = nd.percentile_filter(H, 5, footprint=disc(0.6))            # 주변 바닥 (0.6 m 안 하위 5%)
st = (round((1.25 - Y0) / R), round((3.4 - X0) / R))
def reach(B):
    free = seen & ~nd.binary_dilation(B, structure=disc(0.25)); lab, _ = nd.label(free); return lab == lab[st]
base = reach(cur100); A0 = base.sum() * R * R
tr = []
for run in ("full_D8", "full_base"):
    for r in csv.DictReader(open(f"{HOME}/ares_logs/night_1215/dwa/{run}/trace.csv")):
        if r["robot"] == "robot1": tr.append((round((float(r["y"]) - Y0) / R), round((float(r["x"]) - X0) / R)))
tr = np.array(tr)
out = {}
print("| 방식 | 반지름 | 높이 차 | 갈 수 있는 넓이 (지금 %.0f m²) | 잃는 넓이 | 지난 주행 길이 중 막힌 칸 위 | 서쪽 병동 위쪽 (-41, 24) |" % A0)
for r in (0.10, 0.15):
    for how in ("p95p5", "maxmin"):
        D = rng(r, how)
        for rule, B in (("높이 차만", D > 0.10), ("높이 차 + 바닥에서 0.10 (바닥=0)", (D > 0.10) | (H > 0.10)), ("높이 차 + 주변 바닥에서 0.10", (D > 0.10) | (H - floor_loc > 0.10))):
            B = (seen & B) | walls; rc = reach(B); lost = base & ~rc
            infl = nd.binary_dilation(B & ~cur100, structure=disc(0.25))
            on = infl[tr[:, 0], tr[:, 1]].mean()
            west = rc[round((24.6 - Y0) / R), round((-41.4 - X0) / R)]
            print(f"| {rule} | {r} | {how} | {rc.sum() * R * R:.0f} | {lost.sum() * R * R:.1f} m² | {on * 100:.1f}% | {'감' if west else '못 감'} |")
            out[f"{rule}|{r}|{how}"] = dict(B=B, rc=rc)
np.savez_compressed("variants.npz", **{k.replace('|', '__').replace(' ', '_'): v["B"] for k, v in out.items()})
# 둔덕 위를 지난 주행이 실제로 걸었나
h_tr = H[tr[:, 0], tr[:, 1]]; print("지난 주행 robot1 발밑 높이 >0.03 m 비율", (h_tr > 0.03).mean().round(3), "> 0.07", (h_tr > 0.07).mean().round(3), "최대", h_tr.max().round(3))
