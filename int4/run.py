#!/usr/bin/env python3
"""int4 전체를 띄우고 지켜본다. 하나가 죽으면 다시 띄우고 NIGHT_LOG.md 에 적는다 (tmux 안에서 실행). Ctrl+C 로 모두 끈다.

    int4/run.py --log ~/ares_media/int4/logs/run1 [--stack sim|walk|explore|nav|full] [--people "x,y,yaw;..."] [--lidar2 ray] ...
환경변수: ROS_DOMAIN_ID, ISAACSIM_DIR, YOLO_PY (ultralytics 있는 python), YOLO_WEIGHTS, WEB_PORT
"""
import argparse, os, shlex, signal, subprocess, sys, time
from pathlib import Path

H = Path(__file__).resolve().parent; R = H.parent; E = os.environ
ap = argparse.ArgumentParser(); ap.add_argument("--log", required=True); ap.add_argument("--stack", default="full", choices=("sim", "explore", "nav", "full")); ap.add_argument("--sim", default="--headless", help="sim_2robots.py 인자")
ap.add_argument("--slam", default="off", choices=("off", "shadow"), help="slam_toolbox: shadow = 옆에서 지도만 만들고 비교 (기존 지도 · TF 에 영향 없음)"); ap.add_argument("--max-vx", default="1.0"); ap.add_argument("--wall-side", default="left"); ap.add_argument("--time-limit", default="600.0"); ap.add_argument("--note", default=str(R / "NIGHT_LOG.md")); A = ap.parse_args()
D = Path(A.log).expanduser(); D.mkdir(parents=True, exist_ok=True); DOM = E.get("ROS_DOMAIN_ID", "77"); ISAAC = E.get("ISAACSIM_DIR", str(Path.home() / "isaacsim"))
YPY = E.get("YOLO_PY", str(Path.home() / "yolo_venv/bin/python")); YW = E.get("YOLO_WEIGHTS", str(R / "yolo11n.pt")); WEB = E.get("WEB_PORT", "5175")
ros = f"source /opt/ros/jazzy/setup.bash; source {R}/install/setup.bash; export ROS_DOMAIN_ID={DOM} INT4_OUT={D} OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=2; exec "
isaac = (f"unset AMENT_PREFIX_PATH PYTHONPATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH LD_LIBRARY_PATH; export ROS_DISTRO=jazzy RMW_IMPLEMENTATION=rmw_fastrtps_cpp LD_LIBRARY_PATH={ISAAC}/exts/isaacsim.ros2.bridge/jazzy/lib "
         f"ROS_DOMAIN_ID={DOM} ARES_REC_CTL={D}/rec.ctl; exec {ISAAC}/python.sh ")
st = " --ros-args -p use_sim_time:=true"; t1 = f"python3 {H}/t1_nodes.py "; cam = "--depth-topic {d} --camera-info-topic /robot1/camera/camera_info"
C = {"sim": isaac + f"{H}/sim_2robots.py --trace {D}/trace.csv {shlex.join(shlex.split(A.sim))}" + (" --slam-scan" if A.slam != "off" else "")}
if A.stack in ("explore", "full"):
    C |= {"filter": ros + f"python3 {H}/robot_filter.py" + (" --flat" + " robot1" * ("--lidar1 ray" in A.sim) + " robot2" * ("--lidar2 ray" in A.sim) if "ray" in A.sim else "") + (" --slam" if A.slam != "off" else "") + st,
          "mapper": ros + t1 + "mapper " + cam.format(d="/robot1/depth_map") + " --scan-topic /robot1/scan_map --odom-frame robot1/odom --base-frame robot1/base --min-obstacle-z 0.12 --max-obstacle-z 1.65 --depth-max-range 2.8 --lidar-max-range 12.0 --autosave-interval 20.0" + st,
          "planner": ros + t1 + f"planner --base-frame robot1/base --goal-timeout 35.0 --replan-period 1.2 --wall-side {A.wall_side}" + st,
          "controller": ros + t1 + "controller " + cam.format(d="/robot1/camera/depth/image_raw") + f" --base-frame robot1/base --scan-topic /robot1/scan --max-vx {A.max_vx} --wall-side {A.wall_side}" + st + " -r /cmd_vel:=/robot1/cmd_vel_explore",
          "people": ros.replace("exec ", "exec nice -n 5 ") + f"{YPY} {H}/t1_nodes.py people --weights {YW} --confidence 0.35 --rgb-topic /robot1/camera/image_raw " + cam.format(d="/robot1/camera/depth/image_raw") + st,
          "bridge": ros + f"python3 {H}/mission_bridge.py" + st}
if A.slam != "off": C |= {"slam": ros + f"ros2 launch {H}/slam.launch.py mode:={A.slam}"}
if A.stack == "full":
    C |= {"nav": ros + f"ros2 launch {H}/nav.launch.py time_limit:={A.time_limit}", "web": f"cd {R}/frontend; exec npx vite preview --port {WEB} --strictPort"}
P, tries = {}, {}


def start(n):
    f = open(D / f"{n}.log", "ab"); P[n] = subprocess.Popen(["bash", "-c", C[n]], stdout=f, stderr=subprocess.STDOUT, start_new_session=True); tries.setdefault(n, []).append(time.time()); print(time.strftime("%H:%M:%S"), "시작", n, P[n].pid, flush=True)


def stop(_s=None, _f=None):
    print("모두 끄는 중", flush=True); (D / "rec.ctl").unlink(missing_ok=True)
    for sig, wait in ((signal.SIGINT, 12), (signal.SIGTERM, 4), (signal.SIGKILL, 2)):
        for p in P.values():
            try: os.killpg(p.pid, sig)
            except ProcessLookupError: pass
        t = time.time()
        while time.time() - t < wait:
            [p.poll() for p in P.values()]; alive = False
            for p in P.values():
                try: os.killpg(p.pid, 0); alive = True
                except ProcessLookupError: pass
            if not alive: break
            time.sleep(0.3)
    print("끝", flush=True); os._exit(0)


signal.signal(signal.SIGINT, stop); signal.signal(signal.SIGTERM, stop); (D / "cmd.txt").write_text("\n".join(f"{k}: {v}" for k, v in C.items()) + "\n"); (D / "sim.log").unlink(missing_ok=True); start("sim")
while "[READY]" not in (D / "sim.log").read_text(errors="ignore") and P["sim"].poll() is None: time.sleep(1)
for n in C:
    if n != "sim": start(n)
(D / "up").write_text(str(time.time()))
while True:
    time.sleep(1)
    for n, p in list(P.items()):
        if p.poll() is None: continue
        recent = [t for t in tries[n] if time.time() - t < 600]; msg = f"- {time.strftime('%m-%d %H:%M:%S')} `{D.name}` 의 **{n}** 이(가) 꺼짐 (코드 {p.returncode}) → "
        if len(recent) >= 4: msg += "10분 안에 4번째라 더 띄우지 않음"; P.pop(n)
        else: msg += "다시 띄움"; start(n)
        print(msg, flush=True)
        with open(A.note, "a") as f: f.write(msg + "\n")
