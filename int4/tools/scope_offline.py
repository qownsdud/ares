#!/usr/bin/env python3
"""시뮬 없이 scope_core 를 시험한다. 녹화된 지도 (mapper.npz) 를 정답으로 두고, 라이다 · 카메라로 조금씩 밝히면서 점 로봇을 걷게 한다.

    source /opt/ros/jazzy/setup.bash; scope_offline.py <mapper.npz> <저장폴더> [--set use_iso=false ...] [--png 10]
실제 로봇보다 이상적이다 (미끄러짐 · 잡음 · DWA 없음) → 계산 시간과 순서를 보는 용도. 걸린 시간은 참고만
"""
import argparse, json, math, os, sys
from pathlib import Path
from types import SimpleNamespace as NS

H = Path(__file__).resolve().parent.parent; sys.path[:0] = [str(H), str(H.parent / "isaacpjt/scripts")]; sys.path.append(os.path.expanduser(os.environ.get("SCOPE_PYLIBS", "~/scope_pylibs")))
import cv2, numpy as np, yaml  # noqa: E402
import go2_global_planner as G, scope_core as S  # noqa: E402
ap = argparse.ArgumentParser(); ap.add_argument("map"); ap.add_argument("out"); ap.add_argument("--set", nargs="*", default=[]); ap.add_argument("--png", type=float, default=10); ap.add_argument("--start", type=float, nargs=3, default=[3.4, 1.25, 180]); ap.add_argument("--max", type=float, default=600); ap.add_argument("--bounds", default="-11.5,9.0,-2.2,9.5"); ap.add_argument("--rays", type=int, default=720); A = ap.parse_args()
c = yaml.safe_load(open(H / "config/scope.yaml")); c.update({k: yaml.safe_load(v) for k, v in (q.split("=") for q in A.set)}); O = Path(A.out); O.mkdir(parents=True, exist_ok=True); B = tuple(map(float, A.bounds.split(",")))
z = np.load(A.map); T = z["g"].astype(np.int8); ox, oy, res = float(z["ox"]), float(z["oy"]), float(z["res"]); h, w = T.shape; org = (ox, oy, res); n, L, st, _ = cv2.connectedComponentsWithStats((T >= 90).astype(np.uint8), connectivity=8); tiny = st[:, 4] < 5; tiny[0] = False; T[tiny[L]] = 0
g = np.full_like(T, -1); eye = np.zeros(T.shape, bool); p = [A.start[0], A.start[1], math.radians(A.start[2])]; walk = []; t = 0.0; dist = 0.0; nextpng = 0
fake = NS(_lethal_clearance_m=.28, _soft_clearance_m=.60, _visited_pts=[tuple(p[:2])], _last_costmap_pub_sim=1e18); astar = G.astar_2d; G.astar_2d = lambda b, s, a, e, max_expansions=400000: astar(b, s, a, e, max_expansions)
def lidar():
    th = np.linspace(0, 2 * np.pi, A.rays, endpoint=False) + p[2]; r = np.arange(0, 12, res)[:, None]; i = ((p[1] + r * np.sin(th) - oy) / res).astype(int).clip(0, h - 1); j = ((p[0] + r * np.cos(th) - ox) / res).astype(int).clip(0, w - 1); v = T[i, j]; stop = (v >= 90) | (v < 0); ok = np.cumsum(stop, 0) - stop == 0; g[i[ok], j[ok]] = T[i[ok], j[ok]]
def layers():
    m = NS(info=NS(width=w, height=h, resolution=res, origin=NS(position=NS(x=ox, y=oy))), data=g.ravel()); a = G.Go2GlobalPlanner._build_cropped_cost_layers(fake, m, p[0], p[1], t); a[1][:max(0, int((B[2] - .4 - a[5]) / res))] = True; return a
log = []; P = S.ScopePlanner(c, lambda s: log.append(f"{t:6.1f} {s}")); ms = []; cov = []; dt = 0.1; state, path = "SCAN", []
while t < A.max and not P.done:
    if round(t / dt) % 5 == 0 or state not in ("ACTIVE", "SCAN"):
        if round(t / dt) % 5 == 0: lidar()
        S.look(eye, g, ox, oy, res, p, c["half_fov"], c["cam_range"])
        if P.goal and P.goal["phase"] != "go":
            state, path = P.turn(t, p)
            if P.goal["phase"] == "seen": P.after_look(t, org); state = "SCAN"
        if not (P.goal and P.goal["phase"] != "go") and round(t / dt) % 5 == 0:
            a = layers(); state, path = P.tick(t, p, (a[0], a[1], a[4], a[5], a[6], B), eye, org, None, lambda x, y, only: G.Go2GlobalPlanner._plan_to(a[1] if only is None else a[1] | ~only, a[2], a[4], a[5], a[6], p[0], p[1], x, y)); ms.append((t, dict(P.ms)))
            if t >= nextpng and P.f: nextpng += A.png; cv2.imwrite(str(O / f"m_{t:05.1f}.png"), S.draw(P.f, P.goal, P.path, p, walk))
    if state == "ACTIVE" and path:
        D = [math.dist(q, p[:2]) for q in path]; k = int(np.argmin(D)); q = next((q for q in path[k:] if math.dist(q, p[:2]) > .6), path[-1]); e = S.wrap(math.atan2(q[1] - p[1], q[0] - p[0]) - p[2]); p[2] = float(S.wrap(p[2] + np.clip(2.5 * e, -.95, .95) * dt)); v = 0.85 * max(0.0, math.cos(e)) * dt; p[0] += v * math.cos(p[2]); p[1] += v * math.sin(p[2]); dist += v
    elif state in ("TURN_L", "TURN_R", "SCAN"): p[2] = float(S.wrap(p[2] + dict(TURN_L=.95, TURN_R=-.95, SCAN=.55)[state] * dt))
    if not walk or math.dist(walk[-1], p[:2]) > .3: walk.append(tuple(p[:2])); fake._visited_pts.append(tuple(p[:2]))
    if P.f is not None and round(t / dt) % 10 == 0: cov.append((t, P.f.left, P.f.area))
    t += dt
cv2.imwrite(str(O / "end.png"), S.draw(P.f, None, (), p, walk)); (O / "log.txt").write_text("\n".join(log)); full = [m for _, m in ms if "skeleton" in m]; q = lambda k: np.array([m.get(k, 0) for m in full])
print(f"{Path(A.map).parent.name}: 끝 {P.done} {t:.0f}초, {dist:.0f} m, 목표 {P.n}번, 안 본 곳 {P.f.left:.1f}/{P.f.area:.0f} m2 | 다시 만드는 틱 {len(full)}번 [ms] " + ", ".join(f"{k} {q(k).mean():.0f}/{np.percentile(q(k), 95):.0f}/{q(k).max():.0f}" for k in ("map", "skeleton", "frontier", "probe", "plan", "astar")) + f" (평균/95%/최대) | 모든 틱 계획 평균 {np.mean([m['plan'] for _, m in ms if 'plan' in m]):.0f}")
from collections import Counter; print("  ", dict(Counter(e[3] if e[2] == "end" else e[7] for e in P.events)))  # noqa: E702
