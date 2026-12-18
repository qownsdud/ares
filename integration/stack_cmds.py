#!/usr/bin/env python3
"""ARES version2 노드별 실행 명령을 한곳에. run.py (한 PC), src/ares_bringup 의 launch (pc_a / pc_b / full_mission),
ros2 run ares_bringup ares_<이름> 이 모두 여기서 명령을 받는다 (명령이 서로 어긋나지 않게).

    args = argument_parser().parse_args([...]);  build_commands(args, 저장소) → {이름: bash 명령}
PC 두 대 (MULTI_PC.md): PC_A = 시뮬레이터 · 카메라 · 깊이 · 지도를 쓰는 노드와 robot1 속도 관문, PC_B = SLAM · Nav2 · 관제 · 웹.
"""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import shlex
import signal
import subprocess
import sys
import time

CRITICAL = {"sim", "filter", "mapper", "planner", "controller", "inputs", "bridge", "nav", "heartbeat"}
# 노트북 두 대로 나눌 때. 큰 데이터 (카메라 · 깊이 · 1.6 MB 지도 /map_fused) 는 A 안에서 쓰고, PC 사이에는 1.8 MB/s 만 (MULTI_PC.md)
PC_A = ("sim", "filter", "mapper", "people", "inputs", "controller", "planner", "bridge", "thermal", "camera_views")
PC_B = ("slam", "nav", "web")
GROUPS = {"pc_a": PC_A, "pc_b": PC_B}
NAMES = PC_A + PC_B


class StackParser(argparse.ArgumentParser):
    """--sim · --people 다음 값은 '-' 로 시작해도 값으로 받는다: --sim "--no-fire", --people "-42.4,20.1,94" 를 argparse 가 옵션으로 오해하지 않게"""
    DASH_VALUE = ("--sim", "--people")
    def parse_known_args(self, args=None, namespace=None):
        import sys
        argv = list(sys.argv[1:] if args is None else args)
        out, i = [], 0
        while i < len(argv):
            if argv[i] in self.DASH_VALUE and i+1 < len(argv):
                out.append(argv[i]+"="+argv[i+1])
                i += 2
            else:
                out.append(argv[i])
                i += 1
        return super().parse_known_args(out, namespace)


def argument_parser(description=None):
    p = StackParser(description=description, formatter_class=argparse.RawDescriptionHelpFormatter)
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
    p.add_argument("--yolo-conf", type=float, default=0.35,
                   help="YOLO 박스 confidence 기준 (E37: F2 최고 0.20, 재현율 쪽 0.10). 관제 후보 조건 (mission_bridge --min-conf 0.6 등) 은 따로")
    p.add_argument("--max-vx", type=float, default=1.0)
    p.add_argument("--dwa-config", default="", help="--drive dwa: 바꿀 DWA 값 JSON 파일 (예: integration/config/dwa_depth_memory.json). 비우면 지금 값 그대로")
    p.add_argument("--step-layer", action=argparse.BooleanOptionalAction, default=True, help="매퍼: 딛을 수 있는 칸 판단 (E39 안 B). 자기 칸이 0.15 m 안 낮은 곳보다 0.12 m 넘게 높으면 100. version3 기본 켬, 끄기 --no-step-layer")
    p.add_argument("--step-dwa", action=argparse.BooleanOptionalAction, default=True, help="--step-layer 와 함께: 매퍼가 로봇 둘레 3 m 의 딛을 수 없는 칸을 /robot1/step_cells (5 Hz) 로 내고 DWA 가 장애물 점으로 쓴다. version3 기본 켬, 끄기 --no-step-dwa")
    p.add_argument("--astar-lethal", type=float, default=None, help="A* 막힘 부풀리기 [m] (기본: 원래 값 0.28, 버림이라 5칸 = 0.25 m 로 동작). 플래너 · 코스 노드 환경변수 INTEGRATION_ASTAR_LETHAL")
    p.add_argument("--astar-ceil", action="store_true", help="A* 막힘 부풀리기 칸 수를 올림 (0.28 m → 6칸 = 0.30 m). 기본 버림 (원래 그대로)")
    p.add_argument("--dwa-half-width", type=float, default=0.25, help="DWA 몸 폭 띠 반폭 [m]. version3 기본 0.25 (E40: A* 막힘 부풀리기 0.25 m 와 맞춤, 컨트롤러 안 기본은 0.33)")
    p.add_argument("--dwa-depth-memory", type=float, default=8.0, help="DWA 깊이 기억 [s]: 그 초 안에 본 깊이 장애물 칸도 채점 (E36). version3 기본 8, 0 = 끔")
    p.add_argument("--dwa-low-cost", type=float, default=0.0, help="--step-layer --step-dwa 와 함께: 낮은 칸 (주변보다 0.05~0.12 m 높음) 위를 지나는 궤적의 점수를 이 무게 × 지나는 길이 [m] 만큼 깎는다. 작게 3, 크게 6. 0 = 끔 (기본)")
    p.add_argument("--dwa-turn-stop", action=argparse.BooleanOptionalAction, default=True, help="DWA: 고른 방향이 60° 넘게 틀어지고 몸 앞 0.45 m 안에 장애물 점 (깊이 기억 · step_cells 포함) 이 있으면 전진 0, 회전만 (E44). version3 기본 켬, 끄기 --no-dwa-turn-stop")
    p.add_argument("--step-src", choices=("depth", "ray", "both"), default="depth", help="--step-layer 의 높이 지도 입력: depth (깊이 카메라) | ray (시뮬의 아래로 기울인 광선 라이다, --step-rays) | both")
    p.add_argument("--wall-side", choices=("left", "right"), default="left")
    p.add_argument("--time-limit", type=float, default=0.0, help="임무 제한 시간 [s, 시뮬 시간]. 0 = 제한 없음")
    p.add_argument("--people", default="", help="생존자 x,y,방향(도)[,stand|side|prone] 을 ; 로 잇는다 (= --sim \"--people=...\")")
    p.add_argument("--pc", default="all", choices=("all", "pc_a", "pc_b"),
                   help="all = 한 PC 에 전부 (기본). pc_a / pc_b = 노트북 두 대로 나눌 때 그 PC 몫 + heartbeat (MULTI_PC.md)")
    p.add_argument("--only", default="", help="이 이름들만 띄운다 (쉼표로). 예: sim,filter  이름: " + " ".join(NAMES))
    p.add_argument("--peer-timeout", type=float, default=1.5, help="--pc pc_a: pc_b heartbeat 가 이 초 (벽시계) 동안 없으면 robot1 을 세운다")
    p.add_argument("--thermal-source", type=Path, help="test1 scripts folder for the Depth thermal mission")
    p.add_argument("--thermal-camera", action="store_true", help="RGB 에서 사람·화염을 분할해 합성 열화상 토픽을 발행")
    p.add_argument("--thermal-weights", default=os.environ.get("THERMAL_FIRE_WEIGHTS", ""),
                   help="화염 segmentation best.pt (또는 THERMAL_FIRE_WEIGHTS)")
    p.add_argument("--thermal-person-weights", default=os.environ.get("THERMAL_PERSON_WEIGHTS", ""),
                   help="사람 segmentation checkpoint (또는 THERMAL_PERSON_WEIGHTS)")
    p.add_argument("--thermal-capture-dir", default=os.environ.get("THERMAL_CAPTURE_DIR", ""),
                   help="허용된 화염 검출 프레임의 RGB·열화상 PNG 저장 폴더")
    p.add_argument("--rqt-cameras", action="store_true", help="RGB 및 합성 열화상 rqt 창을 함께 실행")
    p.add_argument("--thermal-gate", action=argparse.BooleanOptionalAction, default=True, help="YOLO 사람 후보 중 열화상 (--thermal-source, 없으면 rl_locomotion/thermal_bridge) 에서 사람 체온 화소가 있는 것만 사람으로 (기본 켬, 끄기 --no-thermal-gate). 열화상 자세 가중치가 없으면 저절로 끈다")
    p.add_argument("--thermal-min", type=float, default=29.0, help="--thermal-gate 사람 온도 아래 끝 [도] (팀 열화상: 사람 29.9 ~ 34, 배경 40)")
    p.add_argument("--thermal-max", type=float, default=36.0, help="--thermal-gate 사람 온도 위 끝 [도]")
    p.add_argument("--thermal-ratio", type=float, default=0.10, help="--thermal-gate 박스 안쪽에서 사람 온도 화소가 이 비율 이상이면 사람")
    p.add_argument("--note", default=None)
    p.add_argument("--print-commands", action="store_true")
    p.add_argument("--no-auto-browser", action="store_true", help=argparse.SUPPRESS)
    return p


RECALL = "go2_person_yolo11n_recall.pt"


def yolo_weights(kind, root: Path, home: Path = Path.home(), dry_run=False):
    """가중치 파일 자리. base = 저장소의 isaac_sim/models/yolo11n.pt. recall = 팀원이 12/14 에 다시 학습한 사람 찾기 가중치:
    저장소에 또 넣지 않고 origin/test1 에서 꺼내 ~/ares_models 에 둔다 (--print-commands 일 때는 꺼내지 않는다)"""
    if kind == "base":
        return root/"isaac_sim/models/yolo11n.pt"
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
    home, logs = root/"integration", Path(args.log).expanduser().resolve()
    q = lambda value: shlex.quote(str(value))
    join = lambda *values: shlex.join([str(value) for value in values])
    domain = env.get("ROS_DOMAIN_ID", "102")
    isaac = env.get("ISAACSIM_DIR", str(Path.home()/"isaacsim"))
    yolo = env.get("YOLO_PY", str(Path.home()/"yolo_venv/bin/python"))
    people_here = (getattr(args, "pc", "all") != "pc_b" and getattr(args, "node", "people") == "people"
                   and (not getattr(args, "only", "") or "people" in args.only.split(",")))
    # 가중치를 꺼내는 것은 YOLO 를 이 PC 에서 띄울 때만 (PC B 에는 가중치 · origin/test1 이 없어도 된다)
    weights = env.get("YOLO_WEIGHTS") or str(yolo_weights(args.yolo, root, dry_run=args.print_commands or not people_here))
    rosbridge_port = env.get("ROSBRIDGE_PORT", "9090")
    web = env.get("WEB_PORT", "5175")
    sim_args = shlex.split(args.sim)
    thermal_source = getattr(args, "thermal_source", None)
    if getattr(args, "thermal_gate", False):     # 기본 켬. 열화상을 못 띄우는 경우는 끄고 알린다 (YOLO 만으로 판정)
        pose = root/"isaac_sim/runs/person_thermal/yolo11n-pose.pt"   # go2_thermal_ros.py (isaac_sim/scripts) 가 쓰는 사람 자세 가중치
        why = ("--thermal-camera 는 섭씨 배열이 없다" if getattr(args, "thermal_camera", False) or getattr(args, "rqt_cameras", False)
               else f"열화상 사람 자세 가중치 없음 ({pose.resolve()})" if not pose.exists() else "")
        if why:
            print(f"[thermal-gate] 끔: {why}. 사람 판정은 YOLO 만", file=sys.stderr); args.thermal_gate = False
        else:
            thermal_source = thermal_source or root/"rl_locomotion/thermal_bridge"
    if thermal_source:
        if getattr(args, "thermal_camera", False) or getattr(args, "rqt_cameras", False):
            raise SystemExit("Choose a single thermal publisher")
        sim_args += ["--thermal-source", str(Path(thermal_source).resolve())]
    if getattr(args, "people", "") and not any(a.startswith("--people") for a in sim_args):
        sim_args += ["--people="+args.people]
    if args.headless and "--headless" not in sim_args:
        sim_args = ["--headless", *sim_args]
    if not any(a == "--view" or a.startswith("--view=") for a in sim_args):
        sim_args += ["--view", "robot1"]          # 화면 · 녹화 카메라는 정찰로봇을 따라간다 (auto 는 보급로봇이 움직이면 그쪽으로 간다)
    if getattr(args, "step_layer", False) and getattr(args, "step_src", "depth") != "depth" and "--step-rays" not in sim_args:
        sim_args += ["--step-rays"]                 # E39: 아래로 기울인 광선 라이다 (안 B 높이 지도 입력)
    area = ""
    if args.area == "full":
        # RTX 라이다는 되돌아오지 않은 빛을 빈칸으로 봐서 벽 너머까지 빈 땅으로 찍는다 → 광선 라이다
        for option in ("--lidar1", "--lidar2"):
            if not any(a == option or a.startswith(option+"=") for a in sim_args):
                sim_args += [option, "ray"]
        sim_args += ["--area", "full"]
        # 탐색 범위, 지도 범위 (x최소,x최대,y최소,y최대). 탐색기 · Nav2 금지 구역 · 관제 다리가 같은 값을 읽는다
        area = " INTEGRATION_BOUNDS=-48.2,26.8,-4.2,36.8 INTEGRATION_MAP=-52,30,-8,40"
    astar = ((f" INTEGRATION_ASTAR_LETHAL={getattr(args, 'astar_lethal')}" if getattr(args, "astar_lethal", None) is not None else "")
             + (" INTEGRATION_ASTAR_CEIL=1" if getattr(args, "astar_ceil", False) else ""))
    ros = (f"source /opt/ros/jazzy/setup.bash && source {q(root/'install/setup.bash')} && "
           f"export ROS_DOMAIN_ID={q(domain)} INTEGRATION_OUT={q(logs)} "
           f"OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=2{area}{astar} && exec ")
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
        if getattr(args, "step_layer", False):          # E39: 매퍼 환경변수 INTEGRATION_STEP=1
            src = getattr(args, "step_src", "depth")
            commands["mapper"] = commands["mapper"].replace(" && exec ", " INTEGRATION_STEP=1" + (" INTEGRATION_STEP_PUB=1" if getattr(args, "step_dwa", False) else "")
                                                            + (" INTEGRATION_STEP_LOW=1" if getattr(args, "step_dwa", False) and getattr(args, "dwa_low_cost", 0.0) > 0 else "")
                                                            + (f" INTEGRATION_STEP_SRC={src}" if src != "depth" else "") + " && exec ", 1)
        commands["inputs"] = py("nav2_inputs.py", configured_node=True)
        commands["nav"] = ros + join("ros2", "launch", home/"nav.launch.py",
                f"mission:={'true' if args.stack == 'full' else 'false'}",
                f"rosbridge:={'true' if args.stack == 'full' else 'false'}",
                *([f"port:={rosbridge_port}"] if rosbridge_port != "9090" else []),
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
            if getattr(args, "step_dwa", False) and getattr(args, "step_layer", False):          # E39 ③: DWA 가 /robot1/step_cells 를 받는다
                commands["controller"] = commands["controller"].replace(" && exec ", " INTEGRATION_STEP_DWA=1 && exec ", 1)
            dwa = {}                                    # 바꿀 DWA 값 → 컨트롤러 환경변수 ARES_DWA. version3 기본: 반폭 0.25, 깊이 기억 8 s
            if getattr(args, "dwa_half_width", None) not in (None, 0.33): dwa["half_width"] = args.dwa_half_width     # 0.33 = 컨트롤러 안 기본 (version2)
            if getattr(args, "dwa_depth_memory", 0.0): dwa["depth_memory"] = args.dwa_depth_memory
            if getattr(args, "dwa_low_cost", 0.0) > 0 and getattr(args, "step_dwa", False) and getattr(args, "step_layer", False):
                dwa["low_cost"] = args.dwa_low_cost         # 매퍼 INTEGRATION_STEP_LOW=1 과 짝
            if getattr(args, "dwa_turn_stop", False): dwa["turn_stop"] = True
            if getattr(args, "dwa_config", ""):         # E36: JSON 파일 값이 위 기본보다 앞선다
                dwa.update(json.loads(Path(args.dwa_config).expanduser().read_text()))
            if dwa:
                dwa = json.dumps(dwa)
                commands["controller"] = commands["controller"].replace(" && exec ", f" ARES_DWA={shlex.quote(dwa)} && exec ", 1)
        else:
            commands["planner"] = py("t1_nodes.py", "planner", "--base-frame", "robot1/base",
                    "--goal-timeout", "35.0", "--replan-period", "1.2", "--wall-side", args.wall_side,
                    configured_node=True, remap=fused)
            if args.explorer == "scope":          # 목표만 SCOPE 가 고르고, 길은 Nav2 ComputePathToPose, 이동은 nav2_path_follower (FollowPath)
                commands["planner"] = py("scope_explorer.py", "--base-frame", "robot1/base", configured_node=True, remap=fused)
            commands["controller"] = py("nav2_path_follower.py", configured_node=True)
        commands["people"] = ros + join("nice", "-n", "5", yolo, home/"t1_nodes.py", "people",
                "--weights", weights, "--imgsz", args.imgsz, "--confidence", args.yolo_conf, "--rgb-topic", "/robot1/camera/image_raw",
                "--depth-topic", "/robot1/camera/depth/image_raw", "--camera-info-topic",
                "/robot1/camera/camera_info", *sim_time)
        commands["bridge"] = py("mission_bridge.py", *(["--slam-on"] if args.slam == "on" else []), "--explore-drive", args.drive,
                                configured_node=True, remap=fused)
    pc = getattr(args, "pc", "all")
    if pc != "all":          # 노트북 두 대: PC 마다 heartbeat. robot1 속도 관문 (bridge, PC A) 은 PC B 가 살아 있을 때만 연다
        commands["heartbeat"] = py("heartbeat.py", "--name", pc, "--peer", "pc_b" if pc == "pc_a" else "pc_a",
                                   "--peer-timeout", args.peer_timeout)
        if "bridge" in commands:
            commands["bridge"] = commands["bridge"].replace(" --explore-drive ", f" --peer pc_b --peer-timeout {q(args.peer_timeout)} --explore-drive ", 1)
    if args.stack != "sim" and args.slam != "off":   # --stack sim = 시뮬레이터만 (두 PC 실행 때 PC2 의 SLAM 과 겹치지 않게)
        commands["slam"] = ros + join("ros2", "launch", home/"slam.launch.py", f"mode:={args.slam}")
    if thermal_source:                 # test1 의 Depth 열화상 (go2_thermal_ros.py) + rqt 비교 창
        commands["thermal"] = ros + join("env", "OMP_WAIT_POLICY=PASSIVE", yolo,
            Path(thermal_source).resolve()/"go2_thermal_ros.py", "--flow", "--camera", "/robot1/camera", *sim_time)
        commands["camera_views"] = ros + join("ros2", "run", "rqt_image_view", "rqt_image_view",
            "/robot1/camera/thermal/pair")
    if getattr(args, "thermal_camera", False):   # RGB 분할 열화상 (thermal_camera.py)
        if not args.thermal_weights or not args.thermal_person_weights:
            raise SystemExit("--thermal-camera needs fire --thermal-weights and "
                             "person --thermal-person-weights (or both THERMAL_*_WEIGHTS)")
        commands["thermal"] = ros + join(
            "nice", "-n", "5", yolo, home/"thermal_camera.py",
            "--weights", Path(args.thermal_weights).expanduser(),
            "--person-weights", Path(args.thermal_person_weights).expanduser(),
            "--rgb-topic", "/robot1/camera/image_raw",
            "--thermal-topic", "/robot1/camera/thermal/image_raw",
            *(["--capture-dir", Path(args.thermal_capture_dir).expanduser()] if args.thermal_capture_dir else []),
            *sim_time)
    if getattr(args, "thermal_gate", False) and "people" in commands:     # 팀 열화상의 섭씨 배열로 YOLO 박스를 거른다
        commands["people"] = commands["people"].replace(" --imgsz ", f" --thermal-gate {q(args.thermal_min)} {q(args.thermal_max)} {q(args.thermal_ratio)} --imgsz ", 1)
    if getattr(args, "rqt_cameras", False):
        if not getattr(args, "thermal_camera", False):
            raise SystemExit("--rqt-cameras requires --thermal-camera")
        commands["camera_views"] = ros + join("bash", home/"view_cameras.sh")
    if args.stack == "full":
        commands["web"] = f"cd {q(root/'frontend')} && exec " + join("npx", "vite", "preview", "--port", web, "--strictPort")
    return commands


def select(commands, args):
    """--pc 와 --only 로 이 PC 에서 띄울 것만 남긴다 (heartbeat 는 --pc 를 주면 늘 남는다)"""
    pc = getattr(args, "pc", "all")
    keep = set(commands) if pc == "all" else set(GROUPS[pc]) | {"heartbeat"}
    if getattr(args, "only", ""):
        want = {n.strip() for n in args.only.split(",") if n.strip()}
        bad = sorted(want - set(commands))
        if bad:
            raise SystemExit(f"--only 에 모르는 이름: {bad}. 지금 설정에서 쓸 수 있는 이름: {sorted(commands)}")
        keep &= want | ({"heartbeat"} if pc != "all" else set())
    return {name: command for name, command in commands.items() if name in keep}


def gui_commands(args, root: Path, env=None):
    """화면 (기본): RViz 와 웹 브라우저. 스택 감시 대상이 아니다 (창을 닫아도 스택은 계속 돈다).
    --headless, 화면 (DISPLAY) 이 없을 때, --stack sim 이면 띄우지 않는다. 시뮬레이터 창은 sim 명령이 띄운다"""
    env = os.environ if env is None else env
    if (args.headless or args.stack == "sim" or "--headless" in shlex.split(args.sim) or not env.get("DISPLAY")
            or getattr(args, "pc", "all") == "pc_a"):          # PC A 는 Isaac 창만. RViz · 브라우저는 관제 PC (B) 에
        return {}
    domain = env.get("ROS_DOMAIN_ID", "102")
    out = {"rviz": f"source /opt/ros/jazzy/setup.bash && export ROS_DOMAIN_ID={shlex.quote(domain)} && exec "
                   + shlex.join(["rviz2", "-d", str(root/"integration/config/version2.rviz"), "--ros-args", "-p", "use_sim_time:=true"])}
    if args.stack == "full" and not getattr(args, "no_auto_browser", False):
        bridge = env.get("ROSBRIDGE_PORT", "9090")   # 기본 9090 이 아니면 웹에 rosbridge 주소를 알려 준다
        out["browser"] = shlex.join(["xdg-open", f"http://localhost:{env.get('WEB_PORT', '5175')}/"
                                                 + (f"?ws=ws://localhost:{bridge}" if bridge != "9090" else "")])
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
