#!/usr/bin/env python3
"""Go2 브리지 성능 · 명령 분리 측정 (시스템 ROS 2 Jazzy, Python 3.12).

정해진 로봇에만 cmd_vel 을 보내면서, 모든 로봇의 odom 을 받아 숫자로 남긴다.

  # 한 대: robot1 에 0.3 m/s 30 초
  python3 src/ares_planning/tools/bench_cmd_vel.py --robots robot1 --cmd robot1=0.3 --duration 30
  # 두 대 중 robot1 만 (robot2 는 명령 없음 → 제자리여야 한다)
  python3 src/ares_planning/tools/bench_cmd_vel.py --robots robot1,robot2 --cmd robot1=0.3 --duration 30
  # 두 대 정지 60 초 (명령 없이 관찰만)
  python3 src/ares_planning/tools/bench_cmd_vel.py --robots robot1,robot2 --duration 60

측정 항목 (로봇별)
  odom Hz, 최대 수신 간격, 시작 · 끝 위치, 이동 거리, 평균 전진 속도, 최저 높이 z,
  순간 이동 (한 번에 0.5 m 넘게 튄 횟수 = 넘어짐 reset 으로 시작 위치로 돌아간 횟수)
  odom 은 시뮬레이션 정책 스텝마다 (실시간이면 50 Hz) 나오므로 odom Hz / 50 ≈ 실시간 비율 (RTF)
전체
  GPU 사용률 · VRAM (nvidia-smi 1 s 마다), CPU 전체 사용률, --pid 를 주면 그 프로세스 (Isaac) CPU%

결과는 화면에 표로 찍고, --json 을 주면 파일로 저장한다.
"""
import argparse
import json
import math
import subprocess
import threading
import time

import psutil
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data

POLICY_HZ = 50.0
JUMP_M = 0.5


def parse_cmd(items):
    """['robot1=0.3', 'robot2=0.3,0,0.2'] → {'robot1': (0.3, 0, 0), ...} (vx[,vy,wz])."""
    out = {}
    for it in items or []:
        name, _, val = it.partition("=")
        vals = [float(v) for v in val.split(",")] if val else [0.0]
        vals += [0.0] * (3 - len(vals))
        out[name.strip()] = tuple(vals[:3])
    return out


class RobotStat:
    def __init__(self, name):
        self.name = name
        self.n = 0
        self.t_first = self.t_last = None
        self.max_gap = 0.0
        self.p0 = self.p_last = None
        self.min_z = math.inf
        self.jumps = 0
        self.path_len = 0.0
        self.vx_sum = 0.0

    def on_odom(self, msg, now):
        p = msg.pose.pose.position
        xyz = (p.x, p.y, p.z)
        if self.t_last is not None:
            self.max_gap = max(self.max_gap, now - self.t_last)
        if self.p_last is not None:
            step = math.hypot(xyz[0] - self.p_last[0], xyz[1] - self.p_last[1])
            if step > JUMP_M:
                self.jumps += 1
            else:
                self.path_len += step
        if self.p0 is None:
            self.p0, self.t_first = xyz, now
        self.p_last, self.t_last = xyz, now
        self.min_z = min(self.min_z, p.z)
        self.vx_sum += msg.twist.twist.linear.x
        self.n += 1

    def summary(self, duration):
        if self.n == 0:
            return {"robot": self.name, "odom_n": 0}
        disp = math.hypot(self.p_last[0] - self.p0[0], self.p_last[1] - self.p0[1])
        hz = self.n / duration
        return {
            "robot": self.name,
            "odom_n": self.n,
            "odom_hz": round(hz, 1),
            "rtf_from_odom": round(hz / POLICY_HZ, 2),
            "max_gap_s": round(self.max_gap, 3),
            "start": [round(v, 2) for v in self.p0],
            "end": [round(v, 2) for v in self.p_last],
            "displacement_m": round(disp, 2),
            "path_len_m": round(self.path_len, 2),
            "mean_vx_body": round(self.vx_sum / self.n, 3),
            "min_z": round(self.min_z, 3),
            "jumps": self.jumps,
        }


class SysSampler(threading.Thread):
    def __init__(self, pid=None, period=1.0):
        super().__init__(daemon=True)
        self.period = period
        self.proc = psutil.Process(pid) if pid else None
        self.gpu, self.vram, self.cpu, self.pcpu = [], [], [], []
        self._halt = threading.Event()

    def run(self):
        psutil.cpu_percent(None)
        if self.proc:
            self.proc.cpu_percent(None)
        while not self._halt.wait(self.period):
            self.cpu.append(psutil.cpu_percent(None))
            if self.proc:
                try:
                    self.pcpu.append(self.proc.cpu_percent(None))
                except psutil.Error:
                    self.proc = None
            try:
                out = subprocess.run(
                    ["nvidia-smi", "--query-gpu=utilization.gpu,memory.used", "--format=csv,noheader,nounits"],
                    capture_output=True, text=True, timeout=3).stdout.strip().splitlines()[0]
                g, m = (float(v) for v in out.split(","))
                self.gpu.append(g)
                self.vram.append(m)
            except Exception:  # noqa: BLE001
                pass

    def stop(self):
        self._halt.set()
        self.join(timeout=3)

    def summary(self):
        def mm(xs, nd=0):
            return {"mean": round(sum(xs) / len(xs), nd), "max": round(max(xs), nd)} if xs else None
        ncpu = psutil.cpu_count()
        return {
            "gpu_util_pct": mm(self.gpu),
            "vram_used_mib": mm(self.vram),
            "cpu_total_pct": mm(self.cpu, 1),
            "proc_cpu_pct": mm(self.pcpu),          # 100 % = 코어 1개
            "proc_cpu_cores": round(sum(self.pcpu) / len(self.pcpu) / 100.0, 2) if self.pcpu else None,
            "ncpu": ncpu,
        }


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--robots", default="robot1", help="관찰할 namespace, 쉼표로 (기본 robot1)")
    ap.add_argument("--cmd", action="append", default=[],
                    help="명령 보낼 로봇: ns=vx[,vy,wz] (여러 번). 없으면 관찰만")
    ap.add_argument("--duration", type=float, default=30.0, help="측정 시간 [s]")
    ap.add_argument("--wait", type=float, default=300.0, help="모든 로봇의 odom 이 올 때까지 기다리는 최대 시간 [s]")
    ap.add_argument("--settle", type=float, default=3.0, help="odom 이 온 뒤 측정 시작 전 대기 [s]")
    ap.add_argument("--rate", type=float, default=20.0, help="cmd_vel 발행 주기 [Hz]")
    ap.add_argument("--pid", type=int, default=0, help="CPU 를 따로 볼 프로세스 (Isaac python) PID")
    ap.add_argument("--json", default="", help="결과 저장 경로")
    ap.add_argument("--label", default="", help="결과에 붙일 이름")
    args = ap.parse_args()

    robots = [r.strip().strip("/") for r in args.robots.split(",") if r.strip()]
    cmds = parse_cmd(args.cmd)

    rclpy.init()
    node = rclpy.create_node("bench_cmd_vel")
    ex = SingleThreadedExecutor()
    ex.add_node(node)

    seen = {r: False for r in robots}
    stats = {r: RobotStat(r) for r in robots}
    measuring = {"on": False}

    def make_cb(r):
        def cb(msg):
            seen[r] = True
            if measuring["on"]:
                stats[r].on_odom(msg, time.monotonic())
        return cb

    for r in robots:
        node.create_subscription(Odometry, f"/{r}/odom", make_cb(r), qos_profile_sensor_data)
    pubs = {r: node.create_publisher(Twist, f"/{r}/cmd_vel", 10) for r in cmds}

    t_wait = time.monotonic()
    print(f"[bench] odom 기다리는 중: {robots}", flush=True)
    while not all(seen.values()):
        ex.spin_once(timeout_sec=0.1)
        if time.monotonic() - t_wait > args.wait:
            print(f"[bench] {args.wait:.0f}s 안에 odom 이 오지 않았습니다: {[r for r, s in seen.items() if not s]}")
            rclpy.try_shutdown()
            raise SystemExit(2)
    t_end_settle = time.monotonic() + args.settle
    while time.monotonic() < t_end_settle:
        ex.spin_once(timeout_sec=0.05)

    sampler = SysSampler(args.pid or None)
    sampler.start()
    print(f"[bench] 측정 시작 {args.duration:.0f}s  cmd={cmds or '없음'}", flush=True)
    measuring["on"] = True
    t0 = time.monotonic()
    next_pub = t0
    period = 1.0 / args.rate
    while True:
        now = time.monotonic()
        if now - t0 >= args.duration:
            break
        if now >= next_pub:
            for r, (vx, vy, wz) in cmds.items():
                m = Twist()
                m.linear.x, m.linear.y, m.angular.z = vx, vy, wz
                pubs[r].publish(m)
            next_pub += period
        ex.spin_once(timeout_sec=min(0.01, max(0.0, next_pub - time.monotonic())))
    duration = time.monotonic() - t0
    measuring["on"] = False
    for r in cmds:                         # 멈춤 명령 한 번
        pubs[r].publish(Twist())
    sampler.stop()

    result = {
        "label": args.label,
        "time": time.strftime("%Y-%m-%d %H:%M:%S"),
        "duration_s": round(duration, 1),
        "cmd": {r: list(v) for r, v in cmds.items()},
        "robots": [stats[r].summary(duration) for r in robots],
        "system": sampler.summary(),
    }
    print(json.dumps(result, ensure_ascii=False, indent=1))
    if args.json:
        with open(args.json, "w", encoding="utf-8") as f:
            json.dump(result, f, ensure_ascii=False, indent=1)
        print(f"[bench] 저장: {args.json}")
    ex.remove_node(node)
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
