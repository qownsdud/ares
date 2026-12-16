#!/usr/bin/env python3
"""DWA 시험 코스 지표 (E36): dwa_course.py 기록 폴더들 → 한 번마다 한 줄 CSV.

    course_metrics.py <가구.json> <정답지도.npz> <출력.csv> <기록 폴더>...
가구.json: int4/tools/furniture.py 결과 (가구 이름 · 월드 상자). 정답지도: int4/tools/hospital_map.py 결과 (5 cm, 100 = 막힘)
- 정지: 실제 속도 < 0.08 m/s 이고 |회전| < 0.15 rad/s. 제자리 회전: 속도 < 0.08, |회전| ≥ 0.15. 옆걸음: 몸 기준 |vy| > |vx|. 뒤로: 몸 기준 vx < -0.05
- 가구 위: 몸 중심이 의자 · 책상 · 침대 · 카트 등 상자 (위에서 본 모양) 안. 의자 상자는 앉는 판 아래까지 포함 → "의자 밑 · 위로 들어감"
- 장애물 최소 거리: 몸 중심 ~ 정답 지도 막힘 칸 (높이 0.15 ~ 0.6 m 에 걸리는 것)
- 끼임: 컨트롤러의 BREADCRUMB-RETREAT (4.5 초 못 감) 횟수"""
import csv, json, math, re, sys
from pathlib import Path
import cv2, numpy as np

FUR = [f for f in json.load(open(sys.argv[1])) if re.search(r"Chair|Desk|Table|Bed|Cart|Gurney|Stretcher|Bench|Sofa", f["name"]) and not re.search(r"Shelf|Cabinet", f["name"])]
Z = np.load(sys.argv[2]); G = Z["g"]; OX, OY, RES = float(Z["ox"]), float(Z["oy"]), float(Z["res"])
DIST = cv2.distanceTransform((G != 100).astype(np.uint8), cv2.DIST_L2, 5) * RES
OUT = Path(sys.argv[3]); rows = []
for d in map(Path, sys.argv[4:]):
    res = json.loads((d / "result.json").read_text()) if (d / "result.json").exists() else {}
    run = json.loads((d / "run.json").read_text()) if (d / "run.json").exists() else {}
    if "t_start" not in res: rows.append(dict(run=d.name, config=run.get("name"), course=run.get("course"), rep=run.get("rep"), arrived=0, why=res.get("why", "결과 없음"))); continue
    t0, t1 = res["t_start"], res["t_end"]
    T = [r for r in csv.DictReader(open(d.parent / "trace.csv")) if r["robot"] == "robot1" and t0 <= float(r["t"]) <= t1]
    t = np.array([float(r["t"]) for r in T]); x = np.array([float(r["x"]) for r in T]); y = np.array([float(r["y"]) for r in T]); yaw = np.array([float(r["yaw"]) for r in T])
    up = np.array([float(r["up"]) for r in T]); vx = np.array([float(r["vx"]) for r in T]); vy = np.array([float(r["vy"]) for r in T]); wz = np.array([float(r["wz"]) for r in T]); falls = np.array([int(r["falls"]) for r in T])
    dt = np.diff(t, append=t[-1]); dt = np.clip(dt, 0, 0.5); dur = max(1e-6, dt.sum())
    bx, by = vx, vy; sp = np.hypot(vx, vy)          # trace.csv 의 vx, vy 는 몸 기준 (sim_2robots: R.T @ v)
    stop = (sp < 0.08) & (np.abs(wz) < 0.15); spin = (sp < 0.08) & (np.abs(wz) >= 0.15); side = (sp >= 0.08) & (np.abs(by) > np.abs(bx)); back = (sp >= 0.08) & (bx < -0.05)
    on = np.zeros(len(t), bool); names = set()
    for f in FUR:
        m = (x >= f["lo"][0]) & (x <= f["hi"][0]) & (y >= f["lo"][1]) & (y <= f["hi"][1])
        if m.any(): names.add(f["name"]); on |= m
    entries = int(np.sum(on[1:] & ~on[:-1]) + (on[0] if len(on) else 0))
    ii = np.clip(((y - OY) / RES).astype(int), 0, G.shape[0] - 1); jj = np.clip(((x - OX) / RES).astype(int), 0, G.shape[1] - 1); dmin = float(DIST[ii, jj].min())
    ctl = (d / "controller.log").read_text(errors="ignore") if (d / "controller.log").exists() else ""
    ticks = [l.split(",") for l in (d / "dwa_ticks.csv").read_text().splitlines()[1:] if l and l[0].isdigit()] if (d / "dwa_ticks.csv").exists() else []
    ticks = [(float(a), float(b), float(c)) for a, b, c, _ in ticks if t0 <= float(a) <= t1]
    rt = [float(m.group(2)) for m in re.finditer(r"\[SIM\] t=(\d+) RTF=([\d.]+)", (d.parent / "sim.log").read_text(errors="ignore")) if t0 <= float(m.group(1)) <= t1]
    rows.append(dict(run=d.name, config=run.get("name"), course=run.get("course"), rep=run.get("rep"), arrived=int(bool(res.get("arrived"))), why=res.get("why"),
                     time_s=round(res["time"], 1), goals_reached=len(res.get("goals", [])), path_m=round(float(np.sum(np.hypot(np.diff(x), np.diff(y)))), 2),
                     avg_speed=round(float(np.sum(np.hypot(np.diff(x), np.diff(y))) / max(1e-6, t[-1] - t[0])), 3),
                     stop_pct=round(100 * float(dt[stop].sum() / dur), 1), spin_pct=round(100 * float(dt[spin].sum() / dur), 1),
                     side_pct=round(100 * float(dt[side].sum() / dur), 1), back_pct=round(100 * float(dt[back].sum() / dur), 1),
                     furniture_s=round(float(dt[on].sum()), 1), furniture_entries=entries, furniture_names=" ".join(sorted(names)),
                     min_obst_m=round(dmin, 2), tilt_max_deg=round(math.degrees(math.acos(float(np.clip(up.min(), -1, 1)))), 1), falls=int(falls.max() - falls.min()),
                     stuck=ctl.count("BREADCRUMB-RETREAT"), straight_paths=res.get("straight", 0), partial_paths=res.get("partial", 0),
                     dwa_ms_mean=round(float(np.mean([a[1] for a in ticks])), 3) if ticks else None, dwa_ms_max=round(float(max(a[2] for a in ticks)), 2) if ticks else None,
                     rtf_mean=round(float(np.mean(rt)), 2) if rt else None, rtf_min=round(float(min(rt)), 2) if rt else None))
keys = list(dict.fromkeys(k for r in rows for k in r))
with open(OUT, "w", newline="") as f: w = csv.DictWriter(f, keys); w.writeheader(); w.writerows(rows)
print(f"{len(rows)} 줄 → {OUT}")
