"""PoC-01 External ROS 2 Jazzy (Python 3.12) Driver & Quantitative Verifier.

Drives /go2_1 (through notorious x=-16..-12 corridor) and /go2_2 (independent corridor patrol)
for 60.0 s of simulation time while auditing:
1. /clock & /go2_N/odom message frequencies
2. TF lookups map -> go2_1/base_link and map -> go2_2/base_link
3. Falls, floor sink-through, and invisible-collider stuck events
4. Peak GPU VRAM usage (MiB / GiB) and Sim Real-Time Factor (RTF)
"""

from __future__ import annotations

import json
import math
import subprocess
import sys
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Empty
from tf2_ros import Buffer, TransformListener


def quat_to_rpy(x: float, y: float, z: float, w: float):
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)
    sinp = 2.0 * (w * y - z * x)
    pitch = math.asin(max(-1.0, min(1.0, sinp)))
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw


def query_vram_mib() -> float:
    try:
        out = subprocess.check_output(
            ["nvidia-smi", "--query-gpu=memory.used", "--format=csv,noheader,nounits"],
            text=True,
            timeout=2.0,
        )
        return float(out.strip().splitlines()[0])
    except Exception:
        return 0.0


class PoC01Verifier(Node):
    def __init__(self, target_sim_s: float = 60.0):
        super().__init__("poc_01_ros2_verifier")
        self.target_sim_s = target_sim_s
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.sim_time = None
        self.sim_t0 = None
        self.wall_t0 = None
        self.clock_count = 0

        self.robots = {
            "go2_1": {
                "waypoints": [(-10.0, 3.65), (-15.0, 3.65), (-21.0, 3.65), (-25.5, 3.65)],
                "wp_idx": 0,
                "odom_count": 0,
                "pose": None,
                "start_pose": None,
                "dist_traveled": 0.0,
                "max_tilt_deg": 0.0,
                "min_z": 99.0,
                "stuck_events": 0,
                "progress_anchor": None,
                "tf_ok": 0,
                "tf_drop": 0,
                "waypoints_reached": 0,
            },
            "go2_2": {
                "waypoints": [(-15.0, 9.90), (-5.0, 9.90), (6.0, 9.90), (17.5, 9.90)],
                "wp_idx": 0,
                "odom_count": 0,
                "pose": None,
                "start_pose": None,
                "dist_traveled": 0.0,
                "max_tilt_deg": 0.0,
                "min_z": 99.0,
                "stuck_events": 0,
                "progress_anchor": None,
                "tf_ok": 0,
                "tf_drop": 0,
                "waypoints_reached": 0,
            },
        }

        self.cmd_pubs = {
            ns: self.create_publisher(Twist, f"/{ns}/cmd_vel", 10) for ns in self.robots
        }
        self.shutdown_pub = self.create_publisher(Empty, "/poc_01/shutdown", 10)

        self.create_subscription(Clock, "/clock", self.on_clock, 10)
        for ns in self.robots:
            self.create_subscription(Odometry, f"/{ns}/odom", lambda msg, n=ns: self.on_odom(n, msg), 10)

        self.vram_samples_mib = []
        self.last_vram_wall = 0.0
        self.done = False
        self.create_timer(0.05, self.control_tick)

    def on_clock(self, msg: Clock):
        t = msg.clock.sec + msg.clock.nanosec * 1e-9
        self.sim_time = t
        self.clock_count += 1
        if self.sim_t0 is None and all(r["pose"] is not None for r in self.robots.values()):
            self.sim_t0 = t
            self.wall_t0 = time.perf_counter()
            self.clock_count = 0
            for r in self.robots.values():
                r["odom_count"] = 0
                r["start_pose"] = r["pose"]
                r["progress_anchor"] = (t, r["pose"][0], r["pose"][1])
            self.get_logger().info(f"Both Go2 robots online at sim_t0={t:.2f}s. Starting 60s independent walk...")

    def on_odom(self, ns: str, msg: Odometry):
        r = self.robots[ns]
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        roll, pitch, yaw = quat_to_rpy(q.x, q.y, q.z, q.w)
        if r["pose"] is not None and self.sim_t0 is not None:
            step_d = math.hypot(p.x - r["pose"][0], p.y - r["pose"][1])
            if step_d < 1.0:
                r["dist_traveled"] += step_d
        r["pose"] = (p.x, p.y, p.z, yaw)
        if self.sim_t0 is not None:
            r["odom_count"] += 1
            r["min_z"] = min(r["min_z"], p.z)
            tilt = math.degrees(math.hypot(roll, pitch))
            r["max_tilt_deg"] = max(r["max_tilt_deg"], tilt)

    def control_tick(self):
        if self.done or self.sim_t0 is None or self.sim_time is None:
            return

        now_wall = time.perf_counter()
        if now_wall - self.last_vram_wall >= 1.0:
            self.vram_samples_mib.append(query_vram_mib())
            self.last_vram_wall = now_wall

        elapsed_sim = self.sim_time - self.sim_t0
        if elapsed_sim >= self.target_sim_s:
            for pub in self.cmd_pubs.values():
                pub.publish(Twist())
            for _ in range(5):
                self.shutdown_pub.publish(Empty())
            self.done = True
            return

        for ns, r in self.robots.items():
            # TF verification: map -> go2_N/base_link
            if elapsed_sim >= 0.5:
                try:
                    self.tf_buffer.lookup_transform("map", f"{ns}/base_link", Time(), timeout=Duration(seconds=0.0))
                    r["tf_ok"] += 1
                except Exception:
                    r["tf_drop"] += 1

            x, y, _z, yaw = r["pose"]
            gx, gy = r["waypoints"][r["wp_idx"]]
            dist = math.hypot(gx - x, gy - y)
            finished_route = False
            if dist < 0.55:
                if r["wp_idx"] + 1 < len(r["waypoints"]):
                    r["wp_idx"] += 1
                    r["waypoints_reached"] += 1
                    r["progress_anchor"] = (self.sim_time, x, y)
                    gx, gy = r["waypoints"][r["wp_idx"]]
                else:
                    finished_route = True

            cmd = Twist()
            if not finished_route:
                desired_yaw = math.atan2(gy - y, gx - x)
                yaw_err = math.atan2(math.sin(desired_yaw - yaw), math.cos(desired_yaw - yaw))
                cmd.linear.x = 0.42 if abs(yaw_err) <= 0.6 else 0.30
                cmd.angular.z = max(-0.75, min(0.75, 1.25 * yaw_err))
            self.cmd_pubs[ns].publish(cmd)

            # Stuck check over 4.0 s window while actively commanding motion
            if not finished_route:
                at, ax, ay = r["progress_anchor"]
                if self.sim_time - at >= 4.0:
                    moved = math.hypot(x - ax, y - ay)
                    if moved < 0.25:
                        r["stuck_events"] += 1
                    r["progress_anchor"] = (self.sim_time, x, y)


def main():
    out_path = Path(__file__).resolve().parent / "results" / "poc_01_report.json"
    sim_json_path = Path(__file__).resolve().parent / "results" / "poc_01_sim_side.json"

    rclpy.init()
    node = PoC01Verifier(target_sim_s=60.0)
    boot_deadline = time.perf_counter() + 180.0
    while rclpy.ok() and node.sim_t0 is None and time.perf_counter() < boot_deadline:
        rclpy.spin_once(node, timeout_sec=0.05)

    walk_deadline = time.perf_counter() + 180.0
    while rclpy.ok() and not node.done and time.perf_counter() < walk_deadline:
        rclpy.spin_once(node, timeout_sec=0.02)

    wall_dt = max(time.perf_counter() - (node.wall_t0 or time.perf_counter()), 1e-6)
    sim_dt = max((node.sim_time or 0.0) - (node.sim_t0 or 0.0), 1e-6)

    # Wait up to 8s for sim side json flush
    for _ in range(40):
        if sim_json_path.is_file():
            break
        time.sleep(0.2)
    sim_side = json.loads(sim_json_path.read_text(encoding="utf-8")) if sim_json_path.is_file() else {}

    peak_vram_gb = round(max(node.vram_samples_mib or [0.0]) / 1024.0, 3)
    mean_vram_gb = round((sum(node.vram_samples_mib) / max(len(node.vram_samples_mib), 1)) / 1024.0, 3)
    rtf = round(sim_dt / wall_dt, 3)

    robot_metrics = {}
    all_odom_ok = True
    all_tf_ok = True
    total_falls = 0
    total_stuck = 0

    for ns, r in node.robots.items():
        odom_hz_sim = round(r["odom_count"] / sim_dt, 2)
        odom_hz_wall = round(r["odom_count"] / wall_dt, 2)
        falls = sim_side.get("robots", {}).get(ns, {}).get("falls", 0)
        total_falls += falls
        total_stuck += r["stuck_events"]
        if odom_hz_sim < 45.0:
            all_odom_ok = False
        if r["tf_drop"] > 0 or r["tf_ok"] == 0:
            all_tf_ok = False
        robot_metrics[ns] = {
            "odom_hz_sim_rate": odom_hz_sim,
            "odom_hz_wall_rate": odom_hz_wall,
            "distance_traveled_m": round(r["dist_traveled"], 2),
            "waypoints_reached": r["waypoints_reached"],
            "tf_lookup_ok": r["tf_ok"],
            "tf_lookup_drops": r["tf_drop"],
            "falls": falls,
            "stuck_events": r["stuck_events"],
            "min_base_z_m": round(r["min_z"], 3),
            "max_tilt_deg": round(r["max_tilt_deg"], 2),
        }

    criteria = {
        "c1_clock_and_odom_ge_45hz": bool(node.clock_count > 0 and all_odom_ok),
        "c2_tf_tree_zero_drops": bool(all_tf_ok),
        "c3_zero_falls_and_zero_stuck": bool(total_falls == 0 and total_stuck == 0),
        "c4_vram_le_7gb_and_rtf_ge_075": bool(peak_vram_gb <= 7.0 and rtf >= 0.75),
    }
    overall_pass = all(criteria.values())

    report = {
        "poc_id": "PoC-01",
        "python_verifier_version": sys.version.split()[0],
        "sim_duration_s": round(sim_dt, 2),
        "wall_duration_s": round(wall_dt, 2),
        "measured_rtf": rtf,
        "peak_vram_gb": peak_vram_gb,
        "mean_vram_gb": mean_vram_gb,
        "hospital_patch": sim_side.get("patch_info", {}),
        "robots": robot_metrics,
        "criteria": criteria,
        "overall_pass": overall_pass,
    }
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
    print(json.dumps(report, indent=2, ensure_ascii=False), flush=True)

    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if overall_pass else 1)


if __name__ == "__main__":
    main()
