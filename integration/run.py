#!/usr/bin/env python3
"""ARES version2: 로봇 2대 + 탐색 + 관제 + 웹을 모두 띄우고 지켜본다 (tmux 안에서 실행, Ctrl+C 로 모두 끔).

    python3 integration/run.py                     기본값으로 실행 (아래)
    python3 integration/run.py --print-commands    띄울 명령만 보여 준다 (아무것도 만들거나 켜지 않음)

기본값: 탐색 중 걷기는 Nav2 적용 전 방식 (--drive dwa: SCOPE 원본 A* 길 + 예전 DWA 컨트롤러, 끼면 관제 다리가 몸 빼기),
기지 복귀 · 비켜서기 · 보급로봇은 Nav2. --drive nav2 = 탐색도 Nav2 (길 ComputePathToPose, 걷기 FollowPath, 막힘 BackUp/Spin/Wait). 탐색기 SCOPE,
SLAM on (slam_toolbox 지도 · 위치), 병원 전체 구역, 시간 제한 없음, 불 맵, YOLO recall (640),
ROS_DOMAIN_ID 102 (환경변수로 덮어씀), 로그 ~/ares_logs/version2_<날짜_시간>.
화면: Isaac Sim 창 (정찰로봇을 따라감, --sim "--view robot2|both|split|auto" 로 바꿈) + RViz (integration/config/version2.rviz) + 웹 (브라우저로 연다). 화면 없이 돌리려면 --headless.
예전 방식: --explorer legacy, --slam shadow|off, --area part, --time-limit 초, --yolo base --imgsz 416,
불 효과 끄기 --sim "--no-fire".
환경변수: ROS_DOMAIN_ID, ISAACSIM_DIR, YOLO_PY, YOLO_WEIGHTS, THERMAL_FIRE_WEIGHTS,
THERMAL_PERSON_WEIGHTS, THERMAL_CAPTURE_DIR, ROSBRIDGE_PORT, WEB_PORT,
SCOPE_PYLIBS.
중요 프로세스 (CRITICAL) 가 죽으면 스택 전체를 멈춘다: 액션 클라이언트를 그냥 다시 띄우면
Nav2 에 이미 받아들여진 이동 목표의 주인이 사라질 수 있다.
"""
from __future__ import annotations

import os
from pathlib import Path
import signal
import subprocess
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parent))
import stack_cmds  # noqa: E402
from stack_cmds import CRITICAL, build_commands, gui_commands, select, stop_processes, yolo_weights  # noqa: E402,F401  (명령은 stack_cmds.py 에만)


def argument_parser():
    return stack_cmds.argument_parser(__doc__)


def main(argv=None):
    args = argument_parser().parse_args(argv)
    if not 0 < args.max_vx <= 1.5:
        raise SystemExit("--max-vx must be in (0, 1.5] m/s")
    if args.time_limit < 0:
        raise SystemExit("--time-limit must be >= 0 (0 = no limit)")
    if args.rqt_cameras and not args.thermal_camera:
        raise SystemExit("--rqt-cameras requires --thermal-camera")
    if args.thermal_capture_dir and not args.thermal_camera:
        raise SystemExit("--thermal-capture-dir requires --thermal-camera")
    if args.thermal_camera and (not args.thermal_weights or not args.thermal_person_weights):
        raise SystemExit("--thermal-camera needs fire --thermal-weights and "
                         "person --thermal-person-weights (or both THERMAL_*_WEIGHTS)")
    if args.thermal_camera and not args.print_commands:
        for label, configured_path in (("Fire", args.thermal_weights), ("Person", args.thermal_person_weights)):
            if not Path(configured_path).expanduser().is_file():
                raise SystemExit(f"{label} segmentation weights not found: {Path(configured_path).expanduser()}")
    root = Path(__file__).resolve().parent.parent
    commands = select(build_commands(args, root), args)          # --pc / --only: 이 PC 몫만 (기본은 전부)
    if args.print_commands:
        print("\n".join(f"{name}: {cmd}" for name, cmd in {**commands, **gui_commands(args, root)}.items()))
        return 0
    logs = Path(args.log).expanduser().resolve()
    logs.mkdir(parents=True, exist_ok=True)
    note = Path(args.note).expanduser() if args.note else logs/"NIGHT_LOG.md"
    processes, starts, screens = {}, {}, {}
    stopping = False
    def signal_stop(_signum, _frame):
        nonlocal stopping
        stopping = True
    def start(name):
        with open(logs/f"{name}.log", "ab") as stream:
            processes[name] = subprocess.Popen(["bash", "-c", commands[name]], stdout=stream,
                    stderr=subprocess.STDOUT, start_new_session=True)
        starts.setdefault(name, []).append(time.monotonic())
        print(time.strftime("%H:%M:%S"), "시작", name, processes[name].pid, flush=True)
    signal.signal(signal.SIGINT, signal_stop)
    signal.signal(signal.SIGTERM, signal_stop)
    (logs/("cmd.txt" if args.pc == "all" and not args.only else f"cmd_{args.pc}_{'_'.join(commands)}.txt")).write_text("\n".join(f"{k}: {v}" for k, v in commands.items())+"\n")
    (logs/"up").unlink(missing_ok=True)
    try:
        if "sim" in commands:          # 없으면 (--pc pc_b, --only) 다른 PC 의 시뮬레이터를 쓴다: 노드들은 /clock 이 올 때까지 기다린다
            (logs/"sim.log").unlink(missing_ok=True)
            start("sim")
        while not stopping and "sim" in commands:
            if processes["sim"].poll() is not None:
                raise RuntimeError("simulator exited before READY")
            if "[READY]" in (logs/"sim.log").read_text(errors="ignore"):
                break
            time.sleep(1)
        if stopping:
            return 0
        for name in commands:
            if name != "sim":
                start(name)
        (logs/"up").write_text(str(time.time()))  # spawned, not Nav2 lifecycle-ready
        for name, command in gui_commands(args, root).items():          # 감시하지 않는다: 창을 닫아도 스택은 그대로
            with open(logs/f"{name}.log", "ab") as stream:
                screens[name] = subprocess.Popen(["bash", "-c", command], stdout=stream, stderr=subprocess.STDOUT,
                                                 start_new_session=True)
            print(time.strftime("%H:%M:%S"), "화면", name, flush=True)
        while not stopping:
            time.sleep(0.5)
            for name, process in list(processes.items()):
                if process.poll() is None:
                    continue
                message = f"- {time.strftime('%m-%d %H:%M:%S')} {logs.name}: {name} exited ({process.returncode})"
                if name in CRITICAL:
                    with note.open("a") as stream:
                        stream.write(message+"; stop entire stack (Nav2 ownership safety)\n")
                    raise RuntimeError(message)
                recent = [t for t in starts[name] if time.monotonic()-t < 600]
                if len(recent) >= 4:
                    processes.pop(name)
                    message += "; retry limit reached"
                else:
                    start(name)
                    message += "; restarted"
                with note.open("a") as stream:
                    stream.write(message+"\n")
                print(message, flush=True)
    except RuntimeError as exc:
        print(str(exc), file=sys.stderr)
        return 1
    finally:
        (logs/"up").unlink(missing_ok=True)
        (logs/"rec.ctl").unlink(missing_ok=True)
        stop_processes(processes)
        stop_processes({k: v for k, v in screens.items() if k != "browser"})          # 브라우저 탭은 사용자 것이라 닫지 않는다
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
