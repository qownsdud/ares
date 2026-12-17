#!/usr/bin/env python3
"""Step 3 GUI Hospital Course Benchmark: mixed_74k vs v3_matched on real int4 hospital scene.

Launches the exact int4 simulation & DWA stack in GUI mode (DISPLAY=:1) via int4/stack_cmds.py
(without modifying any int4/ scripts) and compares mixed_74k vs v3_matched on courses C1, C2, C3.

Usage:
  DISPLAY=:1 ROS_DOMAIN_ID=106 python3 rl_locomotion/compare_hospital_gui.py \
      --policies mixed_74k,v3_matched --courses C1,C2,C3 --timeout 120
"""

from __future__ import annotations

import argparse
import csv
import json
import os
import re
import shlex
import subprocess
import sys
import time
from pathlib import Path

PKG_DIR = Path(__file__).resolve().parent
REPO_DIR = PKG_DIR.parent
sys.path.insert(0, str(REPO_DIR / "int4"))
sys.path.insert(0, str(REPO_DIR / "int4" / "tools"))

from course_node import COURSES  # noqa: E402
from stack_cmds import argument_parser, build_commands, stop_processes  # noqa: E402


def build_cmds(log_dir: Path, course: str, policy: str, max_vx: float = 1.0):
    sx, sy, syaw = COURSES[course]["start"]
    sim_extra = f"--policy {policy} --spawns={sx},{sy},{syaw};19.0,30.0,0 --no-people --teleport --view robot1"
    args = argument_parser().parse_args(
        [
            "--log",
            str(log_dir),
            "--area",
            "full",
            "--slam",
            "off",
            "--max-vx",
            str(max_vx),
            "--dwa-half-width",
            "0.25",
            "--dwa-depth-memory",
            "8.0",
            f"--sim={sim_extra}",
        ]
    )
    return build_commands(args, REPO_DIR)


def start_proc(name: str, cmd: str, log_file: Path, procs: dict) -> None:
    log_file.parent.mkdir(parents=True, exist_ok=True)
    with open(log_file, "ab") as f:
        procs[name] = subprocess.Popen(
            ["bash", "-c", cmd],
            stdout=f,
            stderr=subprocess.STDOUT,
            start_new_session=True,
            env=os.environ.copy(),
        )


def parse_sim_log(sim_log: Path) -> dict:
    text = sim_log.read_text(errors="ignore") if sim_log.exists() else ""
    rtfs = [float(m.group(2)) for m in re.finditer(r"\[SIM\] t=(\d+) RTF=([\d.]+)", text)]
    falls = re.findall(r"\[FALL\]\s+(\S+)\s+#(\d+)", text)
    return {
        "rtf_samples": len(rtfs),
        "rtf_mean": round(sum(rtfs) / len(rtfs), 3) if rtfs else None,
        "rtf_min": round(min(rtfs), 3) if rtfs else None,
        "falls_total": len(falls),
        "falls_robot1": sum(1 for ns, _ in falls if ns == "robot1"),
    }


def parse_trace_window(trace_csv: Path, t_start: float, t_end: float) -> dict:
    if not trace_csv.exists():
        return {}
    tilts = []
    up_low = 0
    n = 0
    falls_start = None
    falls_end = 0
    with open(trace_csv, newline="") as f:
        for row in csv.DictReader(f):
            if row.get("robot") != "robot1":
                continue
            t = float(row["t"])
            if t < t_start or t > t_end:
                continue
            up = max(-1.0, min(1.0, float(row["up"])))
            import math
            tilts.append(math.degrees(math.acos(up)))
            if up < 0.97:
                up_low += 1
            n += 1
            fl = int(row["falls"])
            if falls_start is None:
                falls_start = fl
            falls_end = fl
    return {
        "samples": n,
        "max_tilt_deg": round(max(tilts), 2) if tilts else None,
        "p95_tilt_deg": round(sorted(tilts)[int(0.95 * (len(tilts) - 1))], 2) if tilts else None,
        "up_z_lt_097_pct": round(100.0 * up_low / max(1, n), 1) if n else None,
        "falls_in_course": (falls_end - falls_start) if falls_start is not None else 0,
    }


def run_policy_session(policy: str, courses: list[str], timeout_s: float, out_root: Path) -> dict:
    sess_dir = out_root / policy
    sess_dir.mkdir(parents=True, exist_ok=True)
    sim_log = sess_dir / "sim.log"
    trace_csv = sess_dir / "trace.csv"
    for f in (sim_log, trace_csv, sess_dir / "filter.log"):
        f.unlink(missing_ok=True)

    c0 = build_cmds(sess_dir, courses[0], policy)
    sess_procs: dict = {}
    print(f"\n================ [Hospital GUI] Policy: {policy} ================", flush=True)
    start_proc("sim", c0["sim"], sim_log, sess_procs)

    course_results = {}
    try:
        t_boot = time.time()
        while "[READY]" not in (sim_log.read_text(errors="ignore") if sim_log.exists() else ""):
            if sess_procs["sim"].poll() is not None:
                raise RuntimeError(f"sim_2robots.py exited before READY (policy={policy})")
            if time.time() - t_boot > 180:
                raise RuntimeError(f"sim_2robots.py READY timeout (policy={policy})")
            time.sleep(1.0)
        print(f"[{policy}] Sim READY in {time.time() - t_boot:.1f}s", flush=True)

        start_proc("filter", c0["filter"], sess_dir / "filter.log", sess_procs)
        time.sleep(4.0)

        for cname in courses:
            run_dir = sess_dir / cname
            run_dir.mkdir(exist_ok=True)
            for fn in ("result.json", "teleported", "course.log", "mapper.log", "controller.log"):
                (run_dir / fn).unlink(missing_ok=True)

            c = build_cmds(run_dir, cname, policy)
            ros_prefix = c["mapper"].split("exec ")[0]
            procs: dict = {}
            print(f"[{policy}] Starting course {cname} ({COURSES[cname]['name']})", flush=True)

            course_cmd = ros_prefix + "exec " + shlex.join(
                [
                    "python3",
                    str(REPO_DIR / "int4" / "tools" / "course_node.py"),
                    cname,
                    str(run_dir / "result.json"),
                    "--timeout",
                    str(timeout_s),
                    "--ros-args",
                    "-p",
                    "use_sim_time:=true",
                ]
            )
            start_proc("course", course_cmd, run_dir / "course.log", procs)

            t_tp = time.time()
            while not (run_dir / "teleported").exists() and time.time() - t_tp < 90 and procs["course"].poll() is None:
                time.sleep(0.5)
            if not (run_dir / "teleported").exists():
                print(f"[{policy}] {cname}: teleport failed", flush=True)
                stop_processes(procs)
                course_results[cname] = {"arrived": False, "why": "teleport_failed"}
                continue

            start_proc("mapper", c["mapper"], run_dir / "mapper.log", procs)
            ctl = c["controller"].replace("/cmd_vel:=/robot1/cmd_vel_explore", "/cmd_vel:=/robot1/cmd_vel")
            start_proc("controller", ctl, run_dir / "controller.log", procs)

            t_run = time.time()
            while procs["course"].poll() is None and time.time() - t_run < timeout_s * 3 + 60:
                time.sleep(1.0)
                if any(procs[k].poll() is not None for k in ("mapper", "controller")):
                    print(f"[{policy}] {cname}: mapper/controller exited early", flush=True)
                    break
                if sess_procs["sim"].poll() is not None:
                    raise RuntimeError(f"sim_2robots.py crashed during {policy}/{cname}")

            stop_processes(procs)
            if (run_dir / "result.json").exists():
                res = json.loads((run_dir / "result.json").read_text())
            else:
                res = {"arrived": False, "why": "timeout_or_abort"}

            t_s = float(res.get("t_start", 0.0))
            dur = float(res.get("time", timeout_s))
            trace_stats = parse_trace_window(trace_csv, t_s, t_s + dur)
            summary = {
                "arrived": bool(res.get("arrived", False)),
                "why": res.get("why", ""),
                "sim_time_s": round(dur, 2) if "time" in res else None,
                "goals_reached": len(res.get("goals", [])),
                "goals_total": len(COURSES[cname]["goals"]),
                **trace_stats,
            }
            course_results[cname] = summary
            print(f"[{policy}] {cname} DONE: {json.dumps(summary, ensure_ascii=False)}", flush=True)
    finally:
        stop_processes(sess_procs)
        time.sleep(2.0)

    sim_stats = parse_sim_log(sim_log)
    return {"policy": policy, "sim_stats": sim_stats, "courses": course_results}


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--policies", default="mixed_74k,v3_matched")
    ap.add_argument("--courses", default="C1,C2,C3")
    ap.add_argument("--timeout", type=float, default=120.0)
    ap.add_argument("--out", default=str(PKG_DIR / "results" / "hospital_compare_report.json"))
    args = ap.parse_args()

    policies = [p.strip() for p in args.policies.split(",") if p.strip()]
    courses = [c.strip() for c in args.courses.split(",") if c.strip()]
    out_root = PKG_DIR / "results" / "hospital_compare_runs"
    out_root.mkdir(parents=True, exist_ok=True)

    report = {"courses": courses, "timeout_s": args.timeout, "results": {}}
    t0 = time.time()
    for pol in policies:
        report["results"][pol] = run_policy_session(pol, courses, args.timeout, out_root)
    report["total_wall_s"] = round(time.time() - t0, 1)

    out_path = Path(args.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
    print(f"\n[Hospital GUI] Saved report -> {out_path} (total {report['total_wall_s']}s)", flush=True)


if __name__ == "__main__":
    main()
