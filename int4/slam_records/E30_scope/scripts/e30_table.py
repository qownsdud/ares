#!/usr/bin/env python3
"""e30_table.py <run폴더>... [--json out.json] : E30 지표 표. 지도 · 카메라 비율, 찾은 사람은 int4/tools/metrics.py 계산 그대로.
탐색 시간 = 첫 '탐색 재개' → '탐색 끝' (못 끝내면 임무 끝까지). 움직인 시간 = 그중 정찰로봇이 탐색 중이던 시간 (비켜서기 · 쉬는 시간 뺌)
다시 지나간 비율 = 15초 넘게 전에 지나간 0.5 m 칸 (옆 칸 포함) 을 다시 지난 거리 / 전체 거리.  끼임 = 움직이라는 명령이 있는데 10초 동안 0.3 m 안 (tools/summary.py 기준)"""
import csv, json, math, re, sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "tools")); import metrics as M  # noqa: E402


def one(d):
    d = Path(d).expanduser(); ppl = (d / "people.txt").read_text().strip(); m = M.analyse(d, ppl, 0); rows = list(csv.DictReader(open(d / "trace.csv"))); A = {r: np.array([[float(q[k]) for k in ("wall", "t", "x", "y", "cmd_vx", "cmd_vy", "cmd_wz", "falls")] for q in rows if q["robot"] == r]) for r in ("robot1", "robot2")}; T = A["robot1"]; sim = lambda w: float(np.interp(w, T[:, 0], T[:, 1]))  # noqa: E731
    pl = (d / "planner.log").read_text(errors="ignore"); nav = (d / "nav.log").read_text(errors="ignore"); f = lambda p, s: [float(x) for x in re.findall(r"\[(\d+\.\d+)\][^\n]*" + p, s)]  # noqa: E731
    on, off, w1 = f("탐색 재개", pl), f("탐색 멈춤", pl), (f("임무 종료", nav) or [T[-1, 0]])[0]; e = ([x for x in f("탐색 끝", pl) if x <= w1] or [w1])[0]; end = re.search(r"임무 종료 \((\w+)\)", nav); act = sum(sim(min(min([x for x in off if x > s] + [e]), e)) - sim(s) for s in on if s < e)
    X = T[(T[:, 0] >= on[0]) & (T[:, 0] <= e)]; st = np.hypot(np.diff(X[:, 2]), np.diff(X[:, 3])); C = {}; rep = 0.0
    for (t, x, y), s in zip(X[1:, 1:4], st):
        c = (round(x / .5), round(y / .5)); near = [C[q] for i in (-1, 0, 1) for j in (-1, 0, 1) if (q := (c[0] + i, c[1] + j)) in C]; rep += s if near and t - min(near) > 15 else 0; C.setdefault(c, t)
    stuck = 0
    for r, Y in A.items():
        Y = Y[(Y[:, 0] >= on[0]) & (Y[:, 0] <= w1)]; k = 0; hold = False
        for j in range(len(Y)):
            while Y[j, 1] - Y[k, 1] > 10: k += 1
            if Y[j, 1] - Y[0, 1] < 10: continue
            S = Y[k:j + 1:10]; still = np.hypot(S[:, 2] - Y[j, 2], S[:, 3] - Y[j, 3]).max() < .3 and (np.abs(S[:, 4:7]).sum(1) > .1).mean() > .7; stuck += still and not hold; hold = still
    P = [M.body(q) for q in ppl.split(";")]; cand = [(float(a), float(b)) for a, b in re.findall(r"후보 \d+ \((-?[\d.]+), (-?[\d.]+)\)", (d / "bridge.log").read_text(errors="ignore"))]; bad = sum(min(M.dist(g, np.array(q)) for g in P) >= 1.5 for q in cand); found = sum(any(M.dist(g, np.array(q)) < 1.5 for q in cand) for g in P)
    if (d / "scope_ticks.csv").exists(): K = np.array([[float(v) for v in l.split(",")[:3]] for l in open(d / "scope_ticks.csv") if l[0].isdigit()]); ms, al = K[:, 1], K[:, 1] + K[:, 2]; goals = sum(",goal," in l for l in open(d / "scope_goals.csv"))
    else: K = np.array([[float(v) for v in l.split(",")] for l in open(d / "legacy_ticks.csv")]) if (d / "legacy_ticks.csv").exists() else np.zeros((1, 2)); ms = al = K[:, 1]; goals = len(re.findall(r"RECON TARGET #|CORRIDOR PUSH #|\[RECON PATROL\]", pl))
    pf = re.search(r"RTF 평균 ([\d.]+) \(최저 ([\d.]+)\)", (d / "perf.txt").read_text()) if (d / "perf.txt").exists() else None; left = re.search(r"탐색 끝: 카메라로 안 본 곳 ([\d.]+)", pl)
    return dict(run=d.name, end=end[1] if end else "못 끝냄", mission=m["mission_s"], explore=round(sim(e) - sim(on[0])), explored=bool(left), active=round(act), map=m["map_cov"], cam=m["cam_cov"], cam50=m["cam_t50"], cam90=m["cam_t90"], dist=round(float(st.sum()), 1), repeat=round(rep / max(st.sum(), 1e-6), 3), goals=goals, found=found, people=len(P), false=bad, stuck=int(stuck), falls=int(sum(Y[-1, 7] - Y[0, 7] for Y in A.values())), rtf=float(pf[1]) if pf else None, rtf_min=float(pf[2]) if pf else None, tick=round(float(ms.mean()), 1), tick95=round(float(np.percentile(ms, 95)), 1), tick_all=round(float(al.mean()), 1), tick_max=round(float(al.max()), 1), unstick=len(re.findall("정찰로봇이 .*몸 빼기", (d / "bridge.log").read_text(errors="ignore"))), blocked=len(re.findall("막힘 요청|DEAD-END REQ", pl)), curve=m["curve_cam"], path=X[::5, 2:4].round(2).tolist())


if __name__ == "__main__":
    a = sys.argv[1:]; out = a[a.index("--json") + 1] if "--json" in a else None; R = [one(d) for d in a if not d.startswith("--") and d != out]; print("| 주행 | 끝 | 임무 [s] | 탐색 [s] (움직인) | 지도 | 카메라 | 카메라 50/90% [s] | 거리 [m] | 다시 지나감 | 목표 | 찾음 / 틀림 | 끼임 | 넘어짐 | RTF (최저) | 틱 ms 평균/95%/A* 포함 최대 |\n|" + "---|" * 15)
    for r in R: print(f"| {r['run']} | {r['end']} | {r['mission']} | {r['explore']}{'' if r['explored'] else '+'} ({r['active']}) | {r['map']:.0%} | {r['cam']:.0%} | {r['cam50']}/{r['cam90']} | {r['dist']:.0f} | {r['repeat']:.0%} | {r['goals']} | {r['found']}/{r['people']} / {r['false']} | {r['stuck']} | {r['falls']} | {r['rtf']} ({r['rtf_min']}) | {r['tick']}/{r['tick95']}/{r['tick_max']} |")
    if out: Path(out).write_text(json.dumps(R, ensure_ascii=False, default=float))
