#!/usr/bin/env python3
"""launch 용: 명령 하나를 프로세스 묶음으로 돌리고 로그 파일에 남긴다. 끌 때 묶음 전체를 끈다
(launch 는 자기가 띄운 프로세스 하나에만 신호를 보낸다 → Isaac (python.sh 안의 파이썬) 이나 nav (launch 안의 launch) 속이 남지 않게).

    stack_proc.py <로그 파일> <기다릴 것> <bash 명령>
기다릴 것: -  = 바로,  ready:<sim.log> = 시뮬레이터가 [READY] 를 낸 뒤,  clock = /clock 이 한 번 온 뒤 (시뮬레이터가 다른 PC 에 있을 때)
"""
import os, signal, subprocess, sys, time
from pathlib import Path

log, wait, cmd = sys.argv[1:4]; P = []; parent = os.getppid()


def stop_all(*_):
    for s in (signal.SIGINT, signal.SIGTERM):
        signal.signal(s, signal.SIG_IGN)
    for sig, t in ((signal.SIGINT, 12), (signal.SIGTERM, 4), (signal.SIGKILL, 2)):
        for p in P:
            try: os.killpg(p.pid, sig)
            except ProcessLookupError: pass
        end = time.time()+t
        while time.time() < end and any(p.poll() is None for p in P):
            time.sleep(0.2)
    os._exit(0)


for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
    signal.signal(s, stop_all)
if wait.startswith("ready:"):
    f = Path(wait[6:])
    while not (f.exists() and "[READY]" in f.read_text(errors="ignore")):
        if os.getppid() != parent: stop_all()
        time.sleep(1)
elif wait == "clock":
    import rclpy
    from rosgraph_msgs.msg import Clock
    from rclpy.qos import qos_profile_sensor_data
    rclpy.init(); n = rclpy.create_node("wait_clock_" + Path(log).stem); got = []
    n.create_subscription(Clock, "/clock", lambda m: got.append(1), qos_profile_sensor_data)
    print(f"[{Path(log).stem}] /clock 을 기다린다 (PC A 의 시뮬레이터)", flush=True)
    while not got:
        if os.getppid() != parent: stop_all()
        rclpy.spin_once(n, timeout_sec=0.5)
    n.destroy_node(); rclpy.shutdown()
print(f"[{Path(log).stem}] 시작 → {log}", flush=True)
P.append(subprocess.Popen(["bash", "-c", cmd], stdout=open(log, "ab"), stderr=subprocess.STDOUT, start_new_session=True))
while P[0].poll() is None:
    if os.getppid() != parent: stop_all()          # launch 가 강제로 죽었으면 함께 끈다
    time.sleep(0.5)
code = P[0].returncode
try: os.killpg(P[0].pid, signal.SIGTERM)          # 묶음에 남은 자식 (launch 안의 노드 등) 도 끈다
except ProcessLookupError: pass
print(f"[{Path(log).stem}] 끝남 (코드 {code})", flush=True)
sys.exit(code if code >= 0 else 1)
