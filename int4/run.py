#!/usr/bin/env python3
"""ARES version2: 로봇 2대 + 탐색 + 관제 + 웹을 모두 띄우고 지켜본다 (tmux 안에서 실행, Ctrl+C 로 모두 끔).

    python3 int4/run.py                     기본값으로 실행 (아래)
    python3 int4/run.py --print-commands    띄울 명령만 보여 준다 (아무것도 만들거나 켜지 않음)

기본값: 탐색 중 걷기는 Nav2 적용 전 방식 (--drive dwa: SCOPE 원본 A* 길 + 예전 DWA 컨트롤러, 끼면 관제 다리가 몸 빼기),
기지 복귀 · 비켜서기 · 보급로봇은 Nav2. --drive nav2 = 탐색도 Nav2 (길 ComputePathToPose, 걷기 FollowPath, 막힘 BackUp/Spin/Wait). 탐색기 SCOPE,
SLAM on (slam_toolbox 지도 · 위치), 병원 전체 구역, 시간 제한 없음, 불 맵, YOLO recall (640),
ROS_DOMAIN_ID 102 (환경변수로 덮어씀), 로그 ~/ares_logs/version2_<날짜_시간>.
화면: Isaac Sim 창 (정찰로봇을 따라감, --sim "--view robot2|both|split|auto" 로 바꿈) + RViz (int4/config/version2.rviz) + 웹 (브라우저로 연다). 화면 없이 돌리려면 --headless.
예전 방식: --explorer legacy, --slam shadow|off, --area part, --time-limit 초, --yolo base --imgsz 416,
불 효과 끄기 --sim "--no-fire".
환경변수: ROS_DOMAIN_ID, ISAACSIM_DIR, YOLO_PY, YOLO_WEIGHTS, WEB_PORT, SCOPE_PYLIBS.
중요 프로세스 (CRITICAL) 가 죽으면 스택 전체를 멈춘다: 액션 클라이언트를 그냥 다시 띄우면
Nav2 에 이미 받아들여진 이동 목표의 주인이 사라질 수 있다.
"""
from __future__ import annotations

import argparse
import os
from pathlib import Path
import shlex
import signal
import subprocess
import sys
import time

CRITICAL = {"sim", "filter", "mapper", "planner", "controller", "inputs", "bridge", "nav"}


def argument_parser():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--log", default=str(Path.home()/"ares_logs"/time.strftime("version2_%Y%m%d_%H%M%S")),
                   help="기록 폴더 (기본 ~/ares_logs/version2_<날짜_시간>)")
    p.add_argument("--stack", default="full", choices=("sim", "explore", "nav", "full"))
    p.add_argument("--sim", default="", help="sim_2robots.py arguments (예: \"--view robot1 --no-fire\")")
    p.add_argument("--headless", action="store_true",
                   help="화면 없이: Isaac Sim 창 · RViz · 브라우저를 띄우지 않는다 (기본은 셋 다 띄움)")
    p.add_argument("--slam", default="on", choices=("off", "shadow", "on"),
                   help="slam_toolbox: shadow = 옆에서 지도만 만들어 비교, on = SLAM 지도와 위치로 실제 주행")
    p.add_argument("--explorer", default="scope", choices=("legacy", "scope"),
                   help="정찰로봇이 갈 곳을 고르는 방식: legacy = version1 탐색기, scope = SCOPE. 길 · 걷기는 --drive 가 정한다")
    p.add_argument("--drive", default="dwa", choices=("dwa", "nav2"),
                   help="정찰로봇이 탐색할 때 걷는 방식: dwa = Nav2 적용 전 (main 135d138) 원본 길 + DWA 컨트롤러, nav2 = Nav2 FollowPath · Spin")
    p.add_argument("--area", default="full", choices=("part", "full"),
                   help="part = 로비 둘레 (version1 과 같음), full = 병원 전체 (약 76 x 42 m)")
    p.add_argument("--yolo", default="recall", choices=("recall", "base"),
                   help="recall = 팀원이 12/14 에 다시 학습한 가중치 (origin/test1, 640 으로 학습), base = 학습 전 yolo11n")
    p.add_argument("--imgsz", type=int, default=640, help="YOLO 에 넣는 그림 크기 (원본 고정값 416, recall 은 640 으로 학습)")
    p.add_argument("--max-vx", type=float, default=1.0)
    p.add_argument("--wall-side", choices=("left", "right"), default="left")
    p.add_argument("--time-limit", type=float, default=0.0, help="임무 제한 시간 [s, 시뮬 시간]. 0 = 제한 없음")
    p.add_argument("--note", default=None)
    p.add_argument("--print-commands", action="store_true")
    return p


RECALL = "go2_person_yolo11n_recall.pt"


def yolo_weights(kind, root: Path, home: Path = Path.home(), dry_run=False):
    """가중치 파일 자리. base = 저장소의 yolo11n.pt. recall = 팀원이 12/14 에 다시 학습한 사람 찾기 가중치:
    저장소에 또 넣지 않고 origin/test1 에서 꺼내 ~/ares_models 에 둔다 (--print-commands 일 때는 꺼내지 않는다)"""
    if kind == "base":
        return root/"yolo11n.pt"
    f = home/"ares_models"/RECALL
    if not f.exists() and not dry_run:
        b = subprocess.run(["git", "-C", str(root), "show", "origin/test1:isaacpjt/models/"+RECALL], capture_output=True)
        if b.returncode:
            raise SystemExit(f"{f} 가 없고 origin/test1 에서도 꺼내지 못함 (git fetch origin 뒤 다시, 또는 --yolo base): "
                             f"{b.stderr.decode()[:200]}")
        f.parent.mkdir(exist_ok=True)
        f.write_bytes(b.stdout)
    return f


def build_commands(args, root: Path, env=None):
    env = os.environ if env is None else env
    home, logs = root/"int4", Path(args.log).expanduser().resolve()
    q = lambda value: shlex.quote(str(value))
    join = lambda *values: shlex.join([str(value) for value in values])
    domain = env.get("ROS_DOMAIN_ID", "102")
    isaac = env.get("ISAACSIM_DIR", str(Path.home()/"isaacsim"))
    yolo = env.get("YOLO_PY", str(Path.home()/"yolo_venv/bin/python"))
    weights = env.get("YOLO_WEIGHTS") or str(yolo_weights(args.yolo, root, dry_run=args.print_commands))
    web = env.get("WEB_PORT", "5175")
    sim_args = shlex.split(args.sim)
    if args.headless and "--headless" not in sim_args:
        sim_args = ["--headless", *sim_args]
    if not any(a == "--view" or a.startswith("--view=") for a in sim_args):
        sim_args += ["--view", "robot1"]          # 화면 · 녹화 카메라는 정찰로봇을 따라간다 (auto 는 보급로봇이 움직이면 그쪽으로 간다)
    area = ""
    if args.area == "full":
        # RTX 라이다는 되돌아오지 않은 빛을 빈칸으로 봐서 벽 너머까지 빈 땅으로 찍는다 → 광선 라이다
        for option in ("--lidar1", "--lidar2"):
            if not any(a == option or a.startswith(option+"=") for a in sim_args):
                sim_args += [option, "ray"]
        sim_args += ["--area", "full"]
        # 탐색 범위, 지도 범위 (x최소,x최대,y최소,y최대). 탐색기 · Nav2 금지 구역 · 관제 다리가 같은 값을 읽는다
        area = " INT4_BOUNDS=-48.2,26.8,-4.2,36.8 INT4_MAP=-52,30,-8,40"
    ros = (f"source /opt/ros/jazzy/setup.bash && source {q(root/'install/setup.bash')} && "
           f"export ROS_DOMAIN_ID={q(domain)} INT4_OUT={q(logs)} "
           f"OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=2{area} && exec ")
    sim_env = ("unset AMENT_PREFIX_PATH PYTHONPATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH LD_LIBRARY_PATH; "
               "export ROS_DISTRO=jazzy RMW_IMPLEMENTATION=rmw_fastrtps_cpp "
               f"LD_LIBRARY_PATH={q(Path(isaac)/'exts/isaacsim.ros2.bridge/jazzy/lib')} "
               f"ROS_DOMAIN_ID={q(domain)} ARES_REC_CTL={q(logs/'rec.ctl')}; exec ")
    commands = {"sim": sim_env + join(Path(isaac)/"python.sh", home/"sim_2robots.py",
                    "--trace", logs/"trace.csv", *sim_args, *(["--slam-scan"] if args.slam != "off" else []))}
    sim_time = ["--ros-args", "-p", "use_sim_time:=true"]
    configured = sim_time + ["--params-file", str(home/"config/nav2_migration.yaml")]
    # on: 탐색기 · 관제 다리 (→ Nav2 /map_web, 웹) 는 SLAM 지도 + 깊이 장애물을 합친 /map_fused 를 쓴다
    fused = ["-r", "/map:=/map_fused"] if args.slam == "on" else []
    def py(script, *argv, configured_node=False, remap=()):
        return ros + join("python3", home/script, *argv, *(configured if configured_node else sim_time), *remap)
    if args.stack != "sim":
        flat = []
        for robot in ("robot1", "robot2"):
            option = "--lidar"+robot[-1]
            is_ray = option+"=ray" in sim_args or any(
                sim_args[i] == option and sim_args[i+1] == "ray" for i in range(len(sim_args)-1))
            if is_ray:
                flat.append(robot)
        commands["filter"] = py("robot_filter.py", *(["--flat", *flat] if flat else []),
                                *(["--slam"] if args.slam != "off" else []))
        commands["mapper"] = py("t1_nodes.py", "mapper", *(["--slam-on"] if args.slam == "on" else []), "--depth-topic", "/robot1/depth_map",
                "--camera-info-topic", "/robot1/camera/camera_info", "--scan-topic", "/robot1/scan_map",
                "--odom-frame", "robot1/odom", "--base-frame", "robot1/base", "--min-obstacle-z", "0.12",
                "--max-obstacle-z", "1.65", "--depth-max-range", "2.8", "--lidar-max-range", "12.0",
                "--autosave-interval", "20.0")
        commands["inputs"] = py("nav2_inputs.py", configured_node=True)
        commands["nav"] = ros + join("ros2", "launch", home/"nav.launch.py",
                f"mission:={'true' if args.stack == 'full' else 'false'}",
                f"rosbridge:={'true' if args.stack == 'full' else 'false'}",
                f"time_limit:={args.time_limit}", f"max_vx:={args.max_vx}")
        if args.drive == "dwa":          # Nav2 적용 전 그대로: 탐색기가 원본 A* 로 길을 내고 DWA 컨트롤러가 /robot1/cmd_vel_explore 로 걷는다
            commands["planner"] = py("dwa_nodes.py", "planner", "--base-frame", "robot1/base",
                    "--goal-timeout", "35.0", "--replan-period", "1.2", "--wall-side", args.wall_side, remap=fused)
            if args.explorer == "scope":
                commands["planner"] = py("scope_explorer_dwa.py", "--base-frame", "robot1/base", remap=fused)
            commands["controller"] = py("dwa_nodes.py", "controller", "--depth-topic", "/robot1/camera/depth/image_raw",
                    "--camera-info-topic", "/robot1/camera/camera_info", "--base-frame", "robot1/base",
                    "--scan-topic", "/robot1/scan", "--max-vx", args.max_vx, "--wall-side", args.wall_side,
                    remap=("-r", "/cmd_vel:=/robot1/cmd_vel_explore"))
        else:
            commands["planner"] = py("t1_nodes.py", "planner", "--base-frame", "robot1/base",
                    "--goal-timeout", "35.0", "--replan-period", "1.2", "--wall-side", args.wall_side,
                    configured_node=True, remap=fused)
            if args.explorer == "scope":          # 목표만 SCOPE 가 고르고, 길은 Nav2 ComputePathToPose, 이동은 nav2_path_follower (FollowPath)
                commands["planner"] = py("scope_explorer.py", "--base-frame", "robot1/base", configured_node=True, remap=fused)
            commands["controller"] = py("nav2_path_follower.py", configured_node=True)
        commands["people"] = ros + join("nice", "-n", "5", yolo, home/"t1_nodes.py", "people",
                "--weights", weights, "--imgsz", args.imgsz, "--confidence", "0.35", "--rgb-topic", "/robot1/camera/image_raw",
                "--depth-topic", "/robot1/camera/depth/image_raw", "--camera-info-topic",
                "/robot1/camera/camera_info", *sim_time)
        commands["bridge"] = py("mission_bridge.py", *(["--slam-on"] if args.slam == "on" else []), "--explore-drive", args.drive,
                                configured_node=True, remap=fused)
    if args.stack != "sim" and args.slam != "off":   # --stack sim = 시뮬레이터만 (두 PC 실행 때 PC2 의 SLAM 과 겹치지 않게)
        commands["slam"] = ros + join("ros2", "launch", home/"slam.launch.py", f"mode:={args.slam}")
    if args.stack == "full":
        commands["web"] = f"cd {q(root/'ui_web')} && exec " + join("npx", "vite", "preview", "--port", web, "--strictPort")
    return commands


def gui_commands(args, root: Path, env=None):
    """화면 (기본): RViz 와 웹 브라우저. 스택 감시 대상이 아니다 (창을 닫아도 스택은 계속 돈다).
    --headless, 화면 (DISPLAY) 이 없을 때, --stack sim 이면 띄우지 않는다. 시뮬레이터 창은 sim 명령이 띄운다"""
    env = os.environ if env is None else env
    if args.headless or args.stack == "sim" or "--headless" in shlex.split(args.sim) or not env.get("DISPLAY"):
        return {}
    domain = env.get("ROS_DOMAIN_ID", "102")
    out = {"rviz": f"source /opt/ros/jazzy/setup.bash && export ROS_DOMAIN_ID={shlex.quote(domain)} && exec "
                   + shlex.join(["rviz2", "-d", str(root/"int4/config/version2.rviz"), "--ros-args", "-p", "use_sim_time:=true"])}
    if args.stack == "full":
        out["browser"] = shlex.join(["xdg-open", f"http://localhost:{env.get('WEB_PORT', '5175')}/"])
    return out


def stop_processes(processes):
    for sig, wait in ((signal.SIGINT, 12), (signal.SIGTERM, 4), (signal.SIGKILL, 2)):
        for process in processes.values():
            try:
                os.killpg(process.pid, sig)
            except ProcessLookupError:
                pass
        deadline = time.monotonic()+wait
        while time.monotonic() < deadline:
            alive = False
            for process in processes.values():
                process.poll()
                try:
                    os.killpg(process.pid, 0)
                    alive = True
                except ProcessLookupError:
                    pass
            if not alive:
                return
            time.sleep(0.1)


def main(argv=None):
    args = argument_parser().parse_args(argv)
    if not 0 < args.max_vx <= 1.5:
        raise SystemExit("--max-vx must be in (0, 1.5] m/s")
    if args.time_limit < 0:
        raise SystemExit("--time-limit must be >= 0 (0 = no limit)")
    root = Path(__file__).resolve().parent.parent
    commands = build_commands(args, root)
    if args.print_commands:
        print("\n".join(f"{name}: {cmd}" for name, cmd in {**commands, **gui_commands(args, root)}.items()))
        return 0
    logs = Path(args.log).expanduser().resolve()
    logs.mkdir(parents=True, exist_ok=True)
    note = Path(args.note).expanduser() if args.note else root/"NIGHT_LOG.md"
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
    (logs/"cmd.txt").write_text("\n".join(f"{k}: {v}" for k, v in commands.items())+"\n")
    (logs/"up").unlink(missing_ok=True)
    (logs/"sim.log").unlink(missing_ok=True)
    try:
        start("sim")
        while not stopping:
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
