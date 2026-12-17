"""ros2 run ares_bringup ares_<이름> [run.py 와 같은 인자]: 노드 하나만 띄운다 (점검용). 명령은 integration/stack_cmds.py 것 그대로.
예: ros2 run ares_bringup ares_planner --area full --slam on      ros2 run ares_bringup ares_heartbeat --pc pc_b
로그는 화면에 나온다. Isaac 은 ISAACSIM_DIR (기본 ~/isaacsim) 의 python.sh 로 띄운다."""
import os
import sys

from ares_bringup.stack import stack_cmds, ROOT


def run(name):
    parser = stack_cmds.argument_parser(f"ros2 run ares_bringup ares_{name}: {name} 만 띄운다. 인자는 run.py 와 같다")
    args = parser.parse_args(sys.argv[1:])
    args.node = name
    if name == "heartbeat" and args.pc == "all":
        raise SystemExit("ares_heartbeat 는 --pc pc_a 또는 --pc pc_b 가 필요하다")
    cmds = stack_cmds.build_commands(args, ROOT)
    if name not in cmds:
        raise SystemExit(f"지금 인자로는 {name} 이 없다 (예: --slam off 면 slam 없음). 있는 것: {', '.join(cmds)}")
    os.makedirs(os.path.expanduser(args.log), exist_ok=True)
    print(f"[ares_{name}] {cmds[name]}", flush=True)
    os.execvp("bash", ["bash", "-c", cmds[name]])


def _entry(name):
    return lambda: run(name)


for _n in ("sim", "filter", "mapper", "people", "inputs", "controller", "planner", "bridge", "slam", "nav", "web", "heartbeat"):
    globals()[_n] = _entry(_n)
