"""ares_bringup 의 launch 셋 (pc_a / pc_b / full_mission) 과 ros2 run 진입점이 함께 쓰는 본체.
명령은 저장소의 integration/stack_cmds.py 에서만 만든다 (run.py 와 같은 명령)."""
import os
from pathlib import Path
import sys
import time


def find_root():
    """저장소 맨 위 폴더: ARES_ROOT, 아니면 이 파일 · 지금 폴더에서 위로 올라가며 integration/stack_cmds.py 가 있는 곳"""
    starts = [Path(os.environ["ARES_ROOT"])] if os.environ.get("ARES_ROOT") else []
    starts += [Path(__file__).resolve(), Path.cwd().resolve()]
    for start in starts:
        for p in [start, *start.parents]:
            if (p/"integration"/"stack_cmds.py").is_file():
                return p
    raise RuntimeError("저장소를 찾지 못했다: 저장소 안에서 colcon build 하거나 ARES_ROOT=<저장소> 로 알려 준다")


ROOT = find_root()
sys.path.insert(0, str(ROOT/"integration"))
import stack_cmds  # noqa: E402

# launch 인자 → stack_cmds 옵션 (이름 · 기본값은 run.py 와 같다)
ARGS = [("area", "full"), ("slam", "on"), ("explorer", "scope"), ("drive", "dwa"), ("yolo", "recall"), ("imgsz", "640"), ("yolo_conf", "0.35"),
        ("time_limit", "0.0"), ("max_vx", "1.0"), ("wall_side", "left"), ("people", ""), ("sim", ""), ("headless", "false"),
        ("log_dir", ""), ("peer_timeout", "1.5"), ("dwa_config", ""), ("dwa_half_width", "0.25"), ("dwa_depth_memory", "8.0"),
        ("thermal_source", "")]


def argv_from(values, pc):
    """launch 인자 값 dict → run.py 와 같은 인자 목록"""
    v = dict(ARGS); v.update({k: x for k, x in values.items() if x is not None})
    log = v["log_dir"] or str(Path.home()/"ares_logs"/time.strftime(f"version2_%Y%m%d_%H%M%S_{pc}"))
    argv = ["--log", log, "--pc", pc]
    for k in ("area", "slam", "explorer", "drive", "yolo", "imgsz", "yolo_conf", "time_limit", "max_vx", "wall_side", "peer_timeout"):
        argv += ["--"+k.replace("_", "-"), str(v[k])]
    if v["people"]:
        argv += ["--people", v["people"]]
    argv += ["--dwa-half-width", v["dwa_half_width"], "--dwa-depth-memory", v["dwa_depth_memory"]]
    if v["dwa_config"]:
        argv += ["--dwa-config", v["dwa_config"]]
    if v["thermal_source"]:
        argv += ["--thermal-source", v["thermal_source"]]
    if v["sim"]:
        argv += ["--sim", v["sim"]]
    if str(v["headless"]).lower() in ("true", "1", "yes"):
        argv += ["--headless"]
    return argv


def commands_for(argv, env=None):
    args = stack_cmds.argument_parser().parse_args(argv)
    return args, stack_cmds.select(stack_cmds.build_commands(args, ROOT, env), args), stack_cmds.gui_commands(args, ROOT, env)


def description(pc):
    from launch import LaunchDescription
    from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, LogInfo, OpaqueFunction,
                                RegisterEventHandler)
    from launch.event_handlers import OnProcessExit
    from launch.events import Shutdown
    from launch.substitutions import LaunchConfiguration

    def setup(ctx):
        values = {k: LaunchConfiguration(k).perform(ctx) for k, _ in ARGS}
        args, cmds, gui = commands_for(argv_from(values, pc))
        log = Path(args.log).expanduser().resolve(); log.mkdir(parents=True, exist_ok=True)
        (log/f"cmd_{pc}.txt").write_text("\n".join(f"{k}: {c}" for k, c in {**cmds, **gui}.items())+"\n")
        if "sim" in cmds:
            (log/"sim.log").unlink(missing_ok=True)
        wait_for = lambda name: "-" if name == "sim" else (f"ready:{log/'sim.log'}" if "sim" in cmds else "clock")  # noqa: E731
        proc = [sys.executable, str(ROOT/"integration"/"stack_proc.py")]
        out = [LogInfo(msg=f"[ares] {pc}: 기록 {log}"), LogInfo(msg=f"[ares] 띄우는 것: {', '.join([*cmds, *gui])}")]
        for name, cmd in cmds.items():
            critical = name in stack_cmds.CRITICAL
            p = ExecuteProcess(name=name, cmd=[*proc, str(log/f"{name}.log"), wait_for(name), cmd], output="screen",
                               sigterm_timeout="22", sigkill_timeout="6",
                               respawn=not critical, respawn_delay=2.0, respawn_max_retries=4)
            out.append(p)
            if critical:          # run.py 와 같다: 중요 노드가 죽으면 이 PC 의 묶음 전체를 끈다 (Nav2 목표 주인이 사라지지 않게)
                out.append(RegisterEventHandler(OnProcessExit(target_action=p, on_exit=[
                    LogInfo(msg=f"[ares] {name} 끝남 → {pc} 전체를 끈다"), EmitEvent(event=Shutdown(reason=f"{name} exited"))])))
        for name, cmd in gui.items():          # 화면: 감시하지 않는다 (창을 닫아도 계속)
            if name == "browser":
                cmd = "sleep 8 && " + cmd          # 웹 (vite) 이 뜬 뒤에 연다
            out.append(ExecuteProcess(name=name, cmd=[*proc, str(log/f"{name}.log"), wait_for(name), cmd], output="screen"))
        return out

    env = os.environ
    info = [f"ROS_DOMAIN_ID={env.get('ROS_DOMAIN_ID') or '(없음 → 102)'}",
            f"RMW_IMPLEMENTATION={env.get('RMW_IMPLEMENTATION') or '(없음, Isaac 은 rmw_fastrtps_cpp)'}"]
    if env.get("ROS_LOCALHOST_ONLY", "0") not in ("", "0"):
        info.append("[경고] ROS_LOCALHOST_ONLY 가 켜져 있어 다른 PC 와 통신하지 못한다")
    if env.get("ROS_AUTOMATIC_DISCOVERY_RANGE", "").upper() in ("LOCALHOST", "OFF"):
        info.append("[경고] ROS_AUTOMATIC_DISCOVERY_RANGE 때문에 다른 PC 를 찾지 못한다")
    return LaunchDescription([*(DeclareLaunchArgument(k, default_value=d) for k, d in ARGS),
                              *(LogInfo(msg="[ares] "+m) for m in info), OpaqueFunction(function=setup)])
