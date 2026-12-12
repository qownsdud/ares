#!/usr/bin/env python3
"""전체 시나리오 로그 → 표 한 줄씩. summary.py "사람들(x,y,yaw;...)"=<run폴더> ...   (사람 자리는 정답. 후보가 정답에서 1.2 m 안이면 찾은 것)"""
import csv, math, re, sys
from pathlib import Path
print("| 주행 | 끝난 상태 | 찾은 사람 | 잘못 찾음 | 지원 성공 | 걸린 시간 (시뮬) | 넘어짐 | 끼임 (10초 넘게 못 움직임) | 관제 양보 · 대기 | 프로세스 재시작 | RTF 평균 (최저) |\n|---|---|---|---|---|---|---|---|---|---|---|")
for a in sys.argv[1:]:
    ppl, d = a.split("="); d = Path(d).expanduser(); G = [tuple(map(float, p.split(",")[:2])) for p in ppl.split(";")]; nav = (d / "nav.log").read_text(errors="ignore"); br = (d / "bridge.log").read_text(errors="ignore")
    ev = [l for l in nav.splitlines() if "[mission_fsm]" in l]; C = [(float(x), float(y)) for x, y in re.findall(r"후보 \d+ \((-?[\d.]+), (-?[\d.]+)\) 신뢰도", br)]; hit = {i for i, g in enumerate(G) if any(math.dist(g, c) < 1.2 for c in C)}; bad = sum(all(math.dist(g, c) >= 1.2 for g in G) for c in C)
    t = [float(re.search(r"\[(\d+\.\d+)\]", l)[1]) for l in ev if "임무 시작" in l or "임무 종료" in l]; R = [r for r in csv.DictReader(open(d / "trace.csv"))]; W = [(float(r["wall"]), float(r["t"])) for r in R if r["robot"] == "robot1"]; sim = lambda w: min(W, key=lambda q: abs(q[0] - w))[1]  # noqa: E731
    end = re.search(r"임무 종료 \((\w+)\)", nav); sup = len(set(re.findall(r"요구조자 (\d+) 물자 지원 도착", nav))); dur = sim(t[1]) - sim(t[0]) if len(t) > 1 else 0
    stuck = 0                       # 움직이라는 명령이 있는데 10초 동안 0.3 m 안에 머문 횟수
    for rb in ("robot1", "robot2"):
        T = [r for r in R if r["robot"] == rb]; k = 0; hold = False
        for j, r in enumerate(T):
            while float(r["t"]) - float(T[k]["t"]) > 10: k += 1
            if float(r["t"]) < 12: continue
            S = T[k:j + 1:10]; still = max(math.hypot(float(q["x"]) - float(r["x"]), float(q["y"]) - float(r["y"])) for q in S) < 0.3 and sum(abs(float(q["cmd_vx"])) + abs(float(q["cmd_vy"])) + abs(float(q["cmd_wz"])) > 0.1 for q in S) > 0.7 * len(S)
            stuck += still and not hold; hold = still
    pf = (d / "perf.txt").read_text() if (d / "perf.txt").exists() else ""; rtf = re.search(r"RTF 평균 ([\d.]+) \(최저 ([\d.]+)\)", pf); sl = d.parent / f"{d.name}.sup.log"
    print(f"| {d.name} | {end[1] if end else '못 끝냄'} | {len(hit)}/{len(G)} | {bad} | {sup}/{len(C)} | {dur:.0f} s | {(d / 'sim.log').read_text(errors='ignore').count('[FALL]')} | {stuck} | {sum('충돌 감지' in l for l in ev)} | {sl.read_text().count('꺼짐') if sl.exists() else '-'} | {rtf[1] + ' (' + rtf[2] + ')' if rtf else '-'} |")
