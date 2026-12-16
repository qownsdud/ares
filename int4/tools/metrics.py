#!/usr/bin/env python3
"""주행 기록 → 지나침 · 탐색 비율 · 위치 오차. 정답 위치 (trace.csv) 와 고정된 기준 지도 (int4/tools/ref_area.npz) 로 잰다.

    metrics.py "<사람 x,y,방향[,자세];...>"=<run폴더> ... [--fov 87] [--json out.json]
    metrics.py --make-ref <run폴더>...        기준 지도를 만든다 (완주 주행들의 지도를 칸마다 다수결로 합침)
지나침 = 사람이 robot1 에서 3 m 안, 벽에 안 가리는 곳에 있었는데 (들어와서 나갈 때까지 한 번) 그동안 YOLO 가 한 번도 못 잡은 것
  아직 못 찾은 사람 = 들어오기 전에 확정되지 않은 사람. 시연에서 나쁘게 보이는 것은 이쪽이라 따로 센다
  YOLO 기록 (yolo.csv) 이 없는 옛 주행은 "확정" (두 번 잡힘) 이 그때까지 있었는지로 본다 → mode=confirm
탐색 비율의 기준 면적 = 탐색 범위 안에서 robot1 출발점과 이어지고 벽 · 가구에서 0.3 m 넘게 떨어진 칸 (로봇 몸의 중심이 갈 수 있는 곳)
"""
import csv, json, math, os, re, sys
from pathlib import Path
import cv2, numpy as np

HERE = Path(__file__).resolve().parent; REF = HERE / "ref_area.npz"; BOX = (-11.5, 9.0, -2.2, 9.5); NEAR = 3.0; CAM = 4.0


def body(p):
    f = p.split(","); x, y, a = float(f[0]), float(f[1]), math.radians(float(f[2])); pose = f[3].strip() if len(f) > 3 else "stand"
    u = {"side": (math.cos(a), math.sin(a)), "prone": (math.sin(a), -math.cos(a))}.get(pose, (0, 0)); return dict(pose=pose, a=np.array([x, y]), u=1.6 * np.array(u), c=np.array([x, y]) + .8 * np.array(u))


def dist(g, q):
    n = g["u"] @ g["u"]; k = min(1, max(0, (np.asarray(q) - g["a"]) @ g["u"] / n)) if n else 0; return float(np.linalg.norm(g["a"] + k * g["u"] - q))


def make_ref(runs):
    W = F = O = None
    for r in runs:
        z = np.load(Path(r) / "mapper.npz"); g = z["g"]; W = (g >= 90).astype(int) + (0 if W is None else W); F = ((g >= 0) & (g < 90)).astype(int) + (0 if F is None else F); O = ((g > 0) & (g < 90)).astype(int) + (0 if O is None else O); ox, oy, res = float(z["ox"]), float(z["oy"]), float(z["res"])
    wall = (W > F) & (W >= 2); free = (F >= W) & (F >= 2); known = wall | free; d = cv2.distanceTransform(free.astype(np.uint8), cv2.DIST_L2, 5) * res; yy, xx = np.mgrid[:W.shape[0], :W.shape[1]]; X, Y = ox + (xx + .5) * res, oy + (yy + .5) * res
    ok = (d > 0.3) & (X > BOX[0]) & (X < BOX[1]) & (Y > BOX[2]) & (Y < BOX[3]); _, L = cv2.connectedComponents(ok.astype(np.uint8), connectivity=4); area = L == L[int((1.25 - oy) / res), int((3.4 - ox) / res)]
    np.savez_compressed(REF, wall=wall, area=area, known=known, low=O * 2 > W + F, ox=ox, oy=oy, res=res, runs=[Path(r).name for r in runs]); print(f"기준 면적 {area.sum() * res * res:.1f} m2 ({area.sum()} 칸), 주행 {len(runs)}개 → {REF}")


class Ref:
    def __init__(s): z = np.load(REF); s.wall, s.area, s.ox, s.oy, s.res = z["wall"], z["area"], float(z["ox"]), float(z["oy"]), float(z["res"]); s.n = int(s.area.sum())
    def ij(s, x, y): return np.clip(((np.asarray(y) - s.oy) / s.res).astype(int), 0, s.wall.shape[0] - 1), np.clip(((np.asarray(x) - s.ox) / s.res).astype(int), 0, s.wall.shape[1] - 1)

    def los(s, p, q):
        d = math.dist(p, q); k = np.arange(0.25, max(0.3, d - 0.35), 0.05) / max(d, 1e-3); return not s.wall[s.ij(p[0] + (q[0] - p[0]) * k, p[1] + (q[1] - p[1]) * k)].any()

    def see(s, m, x, y, a, half):
        th = a + np.deg2rad(np.arange(-half, half + .1, 0.8)); r = np.arange(0.3, CAM, 0.04)[:, None]; i, j = s.ij(x + r * np.cos(th), y + r * np.sin(th)); o = np.cumsum(s.wall[i, j], axis=0) == 0; m[i[o], j[o]] = True


def mission(run, T):
    """임무 시작 · 끝 (시뮬 시각)"""
    nav = (run / "nav.log").read_text(errors="ignore"); f = lambda p: [float(x) for x in re.findall(r"\[(\d+\.\d+)\][^\n]*" + p, nav)]; s, e = f("임무 시작"), f("임무 종료"); sim = lambda w: float(np.interp(w, T[:, 0], T[:, 1])); return (sim(s[0]) if s else T[0, 1]), (sim(e[0]) if e else T[-1, 1]), sim, nav


def analyse(run, ppl, fov):
    run = Path(run).expanduser(); R = Ref(); P = [body(p) for p in ppl.split(";")]; rows = [q for q in csv.DictReader(open(run / "trace.csv"))]; A = lambda n: np.array([[float(q[k]) for k in ("wall", "t", "x", "y", "yaw")] for q in rows if q["robot"] == n]); T, T2 = A("robot1"), A("robot2"); t0, t1, sim, nav = mission(run, T)
    cmd = (run / "cmd.txt").read_text() if (run / "cmd.txt").exists() else ""; fov = fov or (120.0 if "--cam-fov 120" in cmd else 87.0); conf = [(sim(float(w)), np.array([float(a), float(b)])) for w, a, b in re.findall(r"\[(\d+\.\d+)\].*SURVIVOR CONFIRMED #\d+\] map=\((-?[\d.]+), (-?[\d.]+)\)", (run / "people.log").read_text(errors="ignore"))]
    Y = [q for f in ("yolo.csv", "yolo_head.csv") if (run / f).exists() for q in csv.DictReader(open(run / f))]; exact = bool(Y); hits = [(float(q["t"]), np.array([float(q["a"]), float(q["b"])])) for q in Y if q["kind"] == "at"]; boxes = [(float(q["t"]), float(q["a"]), float(q["c"])) for q in Y if q["kind"] == "box"]; frames = np.array(sorted(float(q["t"]) for q in Y if q["kind"] == "frame"))
    f = 160 / math.tan(math.radians(fov / 2)); pose = lambda t: T[min(len(T) - 1, np.searchsorted(T[:, 1], t))]
    def caught(g, a, b):
        c = [t for t, q in hits if a <= t <= b and dist(g, q) < 1.2]
        for t, x0, x1 in boxes:          # 박스는 잡았는데 깊이가 없거나 틀린 것도 잡은 것으로: 방향이 맞으면
            if a <= t <= b:
                p = pose(t); cx, cy = p[2] + .32 * math.cos(p[4]), p[3] + .32 * math.sin(p[4])
                for e in (g["a"], g["c"], g["a"] + g["u"]):
                    th = math.atan2(e[1] - cy, e[0] - cx) - p[4]; th = math.atan2(math.sin(th), math.cos(th))
                    if abs(th) < 1.2 and math.dist(e, (cx, cy)) < 7 and R.los((cx, cy), e) and x0 - 12 <= 160 - f * math.tan(th) <= x1 + 12: c.append(t); break
        return min(c) if c else None
    K = T[(T[:, 1] >= t0) & (T[:, 1] <= t1)]; V = []; PP = []
    for n, g in enumerate(P):
        inn = None; least = 9
        for w in [*K, None]:
            near = w is not None and dist(g, w[2:4]) < NEAR and (R.los(w[2:4], g["a"]) or R.los(w[2:4], g["c"]) if g["u"].any() else R.los(w[2:4], g["a"]))
            if near and inn is None: inn = w; b0 = math.atan2(g["c"][1] - w[3], g["c"][0] - w[2]) - w[4]; b0 = math.degrees(math.atan2(math.sin(b0), math.cos(b0))); B = []; least = 9
            if near: last = w; least = min(least, dist(g, w[2:4])); B.append(abs(math.degrees(math.atan2(math.sin(math.atan2(g["c"][1] - w[3], g["c"][0] - w[2]) - w[4]), math.cos(math.atan2(g["c"][1] - w[3], g["c"][0] - w[2]) - w[4])))))
            elif inn is not None and (w is None or w[1] - last[1] > 2.0):          # 2초 넘게 벗어나면 한 번이 끝난 것
                a, b = inn[1], last[1]
                if b - a >= 0.5:
                    c = caught(g, a - .1, b + .1) if exact else next((t for t, q in conf if dist(g, q) < 1.5 and t <= b + 1), None); V.append(dict(person=n + 1, pose=g["pose"], t=round(a - t0, 1), dur=round(b - a, 1), bearing=round(b0), min_bearing=round(min(B)), min_dist=round(least, 1), caught=c is not None, known=any(t < a - .1 and dist(g, q) < 1.5 for t, q in conf), t_caught=round(c - t0, 1) if c else None))
                inn = None
        c = [t for t, q in conf if dist(g, q) < 1.5]; h = caught(g, t0, t1) if exact else None; q = pose(h) if h else None; th = None
        if q is not None: th = math.atan2(g["c"][1] - q[3], g["c"][0] - q[2]) - q[4]; th = round(math.degrees(math.atan2(math.sin(th), math.cos(th))))
        PP.append(dict(person=n + 1, pose=g["pose"], confirmed=round(min(c) - t0, 1) if c else None, first_hit=round(h - t0, 1) if h else None, first_angle=th, entries=sum(v["person"] == n + 1 for v in V), passed=sum(v["person"] == n + 1 and not v["caught"] for v in V)))
    m = np.zeros(R.wall.shape, bool); cc = []; hp = [(float(q["t"]), float(q["yaw"])) for q in csv.DictReader(open(run / "head.csv"))] if (run / "head.csv").exists() else []; hi = 0
    for w in K[::1]:
        R.see(m, w[2], w[3], w[4], fov / 2)
        while hi < len(hp) and hp[hi][0] <= w[1]: (hp[hi][0] >= t0) and R.see(m, w[2], w[3], hp[hi][1], 43.5); hi += 1
        cc.append((w[1] - t0, (m & R.area).sum() / R.n))
    mc = []
    if (run / "maps.npz").exists():
        z = np.load(run / "maps.npz")
        for t, b in zip(z["t"], z["free"]): mc.append((float(t) - t0, (np.unpackbits(b)[:R.area.size].reshape(R.area.shape).astype(bool) & R.area).sum() / R.n))
        mc = [q for q in mc if q[0] <= t1 - t0 + 6]
    g = np.load(run / "mapper.npz")["g"]; mf = float(((g >= 0) & (g < 90) & R.area).sum() / R.n); at = lambda c, v: next((round(t) for t, q in c if q >= v), None)
    sub = [(sim(float(w)), np.array([float(a), float(b)])) for w, a, b in re.findall(r"\[(\d+\.\d+)\].*후보 \d+ \((-?[\d.]+), (-?[\d.]+)\) 신뢰도", (run / "bridge.log").read_text(errors="ignore"))]; E = [dict(t=round(t - t0, 1), x=float(q[0]), y=float(q[1]), person=int(k + 1), err_body=round(dist(P[k], q), 2), err_center=round(float(np.linalg.norm(P[k]["c"] - q)), 2), pose=P[k]["pose"]) for t, q in sub for k in [int(np.argmin([dist(g_, q) for g_ in P]))]]
    k2 = np.interp(T[:, 1], T2[:, 1], T2[:, 2]), np.interp(T[:, 1], T2[:, 1], T2[:, 3]); go = (T[:, 1] >= t0) & (T[:, 1] <= t1); both = float(np.hypot(T[:, 2] - k2[0], T[:, 3] - k2[1])[go].min())
    return dict(run=run.name, mode="yolo" if exact else "confirm", fov=fov, mission_s=round(t1 - t0), entries=len(V), passed=sum(not v["caught"] for v in V), new=sum(not v["known"] for v in V), passed_new=sum(not v["caught"] and not v["known"] for v in V), found=len({e["person"] for e in E if e["err_body"] < 1.2}), people=len(P), first_found=min([p["confirmed"] for p in PP if p["confirmed"] is not None], default=None), map_cov=round(mf, 3), cam_cov=round(cc[-1][1], 3), map_t50=at(mc, .5), map_t90=at(mc, .9), cam_t50=at(cc, .5), cam_t90=at(cc, .9), robots_min_dist=round(both, 2), persons=PP, visits=V, cand=E, curve_cam=cc[::25], curve_map=mc, seen=m)


if __name__ == "__main__":
    a = sys.argv[1:]
    if a[0] == "--make-ref": make_ref(a[1:]); sys.exit()
    fov = float(a[a.index("--fov") + 1]) if "--fov" in a else 0; out = a[a.index("--json") + 1] if "--json" in a else None; J = []
    print("| 주행 | 방식 | 지나침 / 3 m 안에 들어옴 | 그중 아직 못 찾은 사람 | 찾은 사람 | 첫 확정 [s] | 임무 [s] | 지도 비율 | 카메라 비율 | 지도 50/90% [s] | 카메라 50/90% [s] | 로봇 사이 최소 [m] |\n|" + "---|" * 12)
    for q in a:
        if "=" not in q or q.startswith("--"): continue
        p, d = q.split("=", 1); r = analyse(d, p, fov); r.pop("seen"); J.append(r); print(f"| {r['run']} | {r['mode']} | {r['passed']}/{r['entries']} | {r['passed_new']}/{r['new']} | {r['found']}/{r['people']} | {r['first_found']} | {r['mission_s']} | {100 * r['map_cov']:.0f}% | {100 * r['cam_cov']:.0f}% | {r['map_t50']}/{r['map_t90']} | {r['cam_t50']}/{r['cam_t90']} | {r['robots_min_dist']} |")
    if out: Path(out).write_text(json.dumps(J, ensure_ascii=False, indent=1, default=float))
