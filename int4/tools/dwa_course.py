#!/usr/bin/env python3
"""DWA 설정 비교 (E36): 시뮬 하나를 켠 채로 시험 코스를 여러 번 돈다. 한 번마다 매퍼 · 컨트롤러 · 길 안내만 새로 켠다 (지도도 새로).

    dwa_course.py <기록 폴더> <계획.json>
계획.json: {"runs": [{"name": "base", "course": "C1", "rep": 1, "dwa": {...ARES_DWA...}, "max_vx": 1.0}, ...], "timeout": 180}
  계획에 "window": true 면 시뮬 화면을 띄운다 (헤드리스 아님, 화면은 robot1 을 따라감).
  계획에 "rays": true 면 시뮬에 아래로 기울인 광선 라이다 (--step-rays) 를 켠다. 주행마다 "step_src": depth | ray | both 로 안 B 입력을 고른다.
  주행마다 "astar_lethal": A* 막힘 부풀리기 [m], "astar_ceil": true 면 칸 수 올림. DWA 반폭은 "dwa": {"half_width": ...}.
  "step": true 면 매퍼의 딛을 수 있는 칸 판단 (--step-layer) 을 켠다. "step_dwa": true 를 더하면 DWA 도 그 칸을 쓴다 (--step-dwa).
  DWA 는 예전 비교와 같게 반폭 0.33 · 기억 0 · 큰 회전 멈춤 끔으로 돈다. 계획에 "defaults": true 면 run.py 기본값 (version3) 그대로.
  dwa 는 go2_local_controller.py 의 DWA_DEFAULTS 에서 바꿀 값만 ("low_cost" > 0 이면 매퍼도 낮은 칸을 낸다, INT4_STEP_LOW). "record": true 면 그 한 번을 isaac.mp4 로 녹화. 이미 결과가 있는 한 번 (<기록>/<name>_<course>_<rep>/result.json) 은 건너뛴다 → 끊겨도 다시 돌리면 이어 간다.
시뮬: 병원 전체, 화면 없음, 사람 없음, robot2 는 먼 방에 세워 둠, SLAM 끔 (매퍼 지도만), --teleport. 컨트롤러 출력은 관제 다리 없이 바로 /robot1/cmd_vel.
기록: <기록>/sim.log · trace.csv (전체), 한 번마다 폴더에 course.log · mapper.log · controller.log · dwa_ticks.csv · result.json
"""
import json, os, re, shlex, subprocess, sys, time
from pathlib import Path

H = Path(__file__).resolve().parent; ROOT = H.parent.parent; sys.path.insert(0, str(H.parent))
from stack_cmds import argument_parser, build_commands, stop_processes  # noqa: E402
from course_node import COURSES  # noqa: E402

LOG = Path(sys.argv[1]).expanduser().resolve(); PLAN = json.loads(Path(sys.argv[2]).read_text()); LOG.mkdir(parents=True, exist_ok=True)
STOP = LOG / "STOP"          # 이 파일이 생기면 지금 한 번을 끝내고 멈춘다


def commands(log, course, max_vx, step=False, step_dwa=False, window=False, step_src="depth", rays=False, astar_lethal=None, astar_ceil=False, defaults=False):
    sx, sy, syaw = COURSES[course]["start"]
    old = [] if defaults else ["--dwa-half-width", "0.33", "--dwa-depth-memory", "0", "--no-dwa-turn-stop"]          # 예전 비교와 같게. 계획 "defaults": true 면 run.py 기본 DWA 값
    a = argument_parser().parse_args(["--log", str(log), "--area", "full", "--slam", "off", *([] if window else ["--headless"]), "--max-vx", str(max_vx), *old, "--step-layer" if step else "--no-step-layer", "--step-dwa" if step_dwa else "--no-step-dwa", "--step-src", step_src, *(["--astar-lethal", str(astar_lethal)] if astar_lethal is not None else []), *(["--astar-ceil"] if astar_ceil else []),
                                      f"--sim=--spawns={sx},{sy},{syaw};19.0,30.0,0 --no-people --teleport" + (" --view robot1" if window else "") + (" --step-rays" if rays else "")])
    return build_commands(a, ROOT)


def start(name, cmd, log, procs):
    with open(log, "ab") as f: procs[name] = subprocess.Popen(["bash", "-c", cmd], stdout=f, stderr=subprocess.STDOUT, start_new_session=True)


def rtf(after_t=0.0):
    v = [(float(m.group(1)), float(m.group(2))) for m in re.finditer(r"\[SIM\] t=(\d+) RTF=([\d.]+)", (LOG / "sim.log").read_text(errors="ignore"))]
    return [r for t, r in v if t >= after_t]


def main():
    runs = PLAN["runs"]; timeout = float(PLAN.get("timeout", 180)); first = runs[0]
    sess = {}; c0 = commands(LOG, first["course"], first.get("max_vx", 1.0), window=PLAN.get("window", False), rays=PLAN.get("rays", False))
    for f in ("trace.csv", "sim.log"):           # 이어 돌릴 때 앞 세션 기록을 덮어쓰지 않는다 (12/16: 덮어써서 7번을 다시 돌림)
        if (LOG / f).exists(): (LOG / f).rename(LOG / f"{Path(f).stem}_{time.strftime('%H%M%S')}{Path(f).suffix}")
    start("sim", c0["sim"], LOG / "sim.log", sess)
    try:
        while "[READY]" not in (LOG / "sim.log").read_text(errors="ignore"):
            if sess["sim"].poll() is not None: raise SystemExit("시뮬이 READY 전에 끝남")
            time.sleep(1)
        start("filter", c0["filter"], LOG / "filter.log", sess)
        t_ready = time.time()
        while time.time() - t_ready < 14: time.sleep(1)
        r = rtf(); print(time.strftime("%H:%M:%S"), "RTF 점검", r[-3:], flush=True)
        (LOG / "rtf_check.txt").write_text(json.dumps(r[-3:]))
        if r and min(r[-2:]) < 0.75: print("RTF 0.75 미만: 그래도 진행 (기록에 남김)", flush=True)
        for run in runs:
            if STOP.exists(): print("STOP 파일 → 멈춤", flush=True); break
            d = LOG / f"{run['name']}_{run['course']}_{run['rep']}"
            if (d / "result.json").exists(): continue
            d.mkdir(exist_ok=True); (d / "teleported").unlink(missing_ok=True); (d / "run.json").write_text(json.dumps(run, ensure_ascii=False))
            c = commands(d, run["course"], run.get("max_vx", 1.0), run.get("step", False), run.get("step_dwa", False), step_src=run.get("step_src", "depth"), astar_lethal=run.get("astar_lethal"), astar_ceil=run.get("astar_ceil", False), defaults=PLAN.get("defaults", False)); ros = c["mapper"].split("exec ")[0]
            procs = {}
            start("course", ros + "exec " + shlex.join(["python3", str(H / "course_node.py"), run["course"], str(d / "result.json"), "--timeout", str(timeout),
                                                          "--ros-args", "-p", "use_sim_time:=true"]), d / "course.log", procs)
            t0 = time.time()
            while not (d / "teleported").exists() and time.time() - t0 < 90 and procs["course"].poll() is None: time.sleep(0.5)
            if not (d / "teleported").exists():
                print(time.strftime("%H:%M:%S"), d.name, "출발점에 못 섬", flush=True); stop_processes(procs); (d / "result.json").write_text(json.dumps(dict(arrived=False, why="teleport 실패"))); continue
            if run.get("record"): (LOG / "rec.ctl").write_text(str(d / "isaac.mp4"))          # 시뮬 화면 녹화 (robot1 을 따라감)
            start("mapper", c["mapper"].replace(" && exec ", " INT4_GRID_DUMP=1" + (" INT4_STEP_DUMP=1" if run.get("step_dump") else "") + (" INT4_STEP_LOW=1" if (run.get("dwa") or {}).get("low_cost", 0) > 0 else "") + " && exec ", 1), d / "mapper.log", procs)          # 65 · 100 을 가르는 격자도 저장
            ctl = c["controller"].replace("/cmd_vel:=/robot1/cmd_vel_explore", "/cmd_vel:=/robot1/cmd_vel")
            if run.get("dwa"): ctl = ctl.replace(" && exec ", f" ARES_DWA={shlex.quote(json.dumps(run['dwa']))} && exec ", 1)
            start("controller", ctl, d / "controller.log", procs)
            t0 = time.time()
            while procs["course"].poll() is None and time.time() - t0 < timeout * 3 + 120 and not STOP.exists():
                time.sleep(1)
                if any(procs[k].poll() is not None for k in ("mapper", "controller")): print(d.name, "매퍼 · 컨트롤러가 꺼짐", flush=True); break
                if sess["sim"].poll() is not None: raise SystemExit("시뮬이 꺼짐")
            (LOG / "rec.ctl").unlink(missing_ok=True)
            stop_processes(procs)
            if not (d / "result.json").exists(): (d / "result.json").write_text(json.dumps(dict(arrived=False, why="중단 (벽시계 시간 초과 · 노드 꺼짐)")))
            res = json.loads((d / "result.json").read_text()); print(time.strftime("%H:%M:%S"), d.name, res.get("why"), round(res.get("time", -1), 1), flush=True)
    finally:
        stop_processes(sess)


if __name__ == "__main__":
    main()
