#!/usr/bin/env python3
"""성능 기록: /clock 으로 RTF, nvidia-smi (GPU 메모리·사용률·온도), CPU. perf_log.py --out x.csv [--sec 300]
끝나면 요약 한 줄을 출력한다. GPU 온도가 --hot (기본 90) 이상이면 <out>.hot 파일을 만든다 (실행 스크립트가 보고 멈춘다)."""
import argparse, csv, os, subprocess, time
import psutil, rclpy
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock

a = argparse.ArgumentParser(); a.add_argument("--out", required=True); a.add_argument("--sec", type=float, default=0); a.add_argument("--hot", type=float, default=90)
a = a.parse_args(); rclpy.init(); n = rclpy.create_node("perf_log_" + str(os.getpid())); now = [None]
n.create_subscription(Clock, "/clock", lambda m: now.__setitem__(0, m.clock.sec + m.clock.nanosec * 1e-9), qos_profile_sensor_data)
f = open(a.out, "w", newline=""); w = csv.writer(f); w.writerow("wall sim rtf gpu_mem_mb gpu_util gpu_temp cpu_pct ram_gb".split())
rows = []; t0 = None; last = None; psutil.cpu_percent()
try:
    while a.sec <= 0 or t0 is None or time.time() - t0 < a.sec:
        rclpy.spin_once(n, timeout_sec=0.2)
        t = time.time()
        if now[0] is None: continue
        if t0 is None: t0 = t; last = (t, now[0]); continue
        if t - last[0] < 2.0: continue
        g = subprocess.run(["nvidia-smi", "--query-gpu=memory.used,utilization.gpu,temperature.gpu", "--format=csv,noheader,nounits"], capture_output=True, text=True).stdout.split(",")
        for _ in range(50): rclpy.spin_once(n, timeout_sec=0)
        t = time.time(); r = [round(t, 2), round(now[0], 3), round((now[0] - last[1]) / (t - last[0]), 3), *map(float, g), psutil.cpu_percent(), round(psutil.virtual_memory().used / 2**30, 1)]
        last = (t, now[0]); w.writerow(r); f.flush(); rows.append(r)
        if r[5] >= a.hot: open(a.out + ".hot", "w").write(str(r))
except KeyboardInterrupt: pass
if rows:
    m = lambda i: sum(r[i] for r in rows) / len(rows)
    print(f"{os.path.basename(a.out)}: {rows[-1][0]-rows[0][0]:.0f}s RTF 평균 {m(2):.2f} (최저 {min(r[2] for r in rows):.2f}) | GPU {m(3)/1024:.1f} GB, {m(4):.0f}%, 최고 {max(r[5] for r in rows):.0f}C | CPU {m(6):.0f}% | RAM {m(7):.0f} GB")
