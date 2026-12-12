"""PoC-07: ROS 2 Jazzy Closed-Loop Verification of Online Pose-Graph Net Distance,
Conditional Go2-2 Dispatch (8-A / 8-B), Duplicate Filtering, and 180.0s Global Hard-Stop CSV Export.
"""

from __future__ import annotations

import csv
import json
import math
import os
import sys
import time
from pathlib import Path

POC_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(POC_DIR))

import rclpy  # noqa: E402
from ares_interfaces.msg import VictimCandidate  # noqa: E402
from geometry_msgs.msg import Twist  # noqa: E402
from nav_msgs.msg import Odometry, Path as RosPath  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rosgraph_msgs.msg import Clock  # noqa: E402
from std_msgs.msg import String  # noqa: E402

from mission_11step_orchestrator import (  # noqa: E402
    CSV_COLUMNS,
    Mission11StepOrchestrator,
    OrchestratorConfig,
    VictimObservation,
)


def corridor_line_of_sight_free(a, b) -> bool:
    """Wall-inflated (0.35 m robot clearance) L-corridor free-space:
      Horizontal corridor centerline band: x in [-0.5, 12.4], y in [-0.45, +0.45]
      Vertical East wing centerline band : x in [11.55, 12.45], y in [-0.45, +15.0]
      Dead-end Room 1                    : x in [3.6, 4.4],   y in [0.45, 7.2]
      Side Loop Room                     : x in [3.7, 6.3],   y in [-3.3, -0.45]
      Dead-end Room 2                    : x in [9.6, 10.4],  y in [0.45, 6.8]
    True Euclidean shortest path around inflated inner corner (11.55, 0.45) to (12.0, 6.0):
      hypot(11.55, 0.45) + hypot(12.0 - 11.55, 6.0 - 0.45) = 11.5588 + 5.5682 = 17.1270 m.
    """
    steps = max(4, int(math.hypot(b[0] - a[0], b[1] - a[1]) / 0.05))
    for k in range(steps + 1):
        u = k / steps
        x = a[0] + u * (b[0] - a[0])
        y = a[1] + u * (b[1] - a[1])
        in_h = (-0.5 <= x <= 12.45) and (-0.45 <= y <= 0.45)
        in_v = (11.55 <= x <= 12.45) and (-0.45 <= y <= 15.0)
        in_r1 = (3.6 <= x <= 4.4) and (0.45 <= y <= 7.2)
        in_loop = (3.7 <= x <= 6.3) and (-3.3 <= y <= -0.45)
        in_r2 = (9.6 <= x <= 10.4) and (0.45 <= y <= 6.8)
        if not (in_h or in_v or in_r1 or in_loop or in_r2):
            return False
    return True


class MissionRosNode(Node):
    """ROS 2 Jazzy node wrapping Mission11StepOrchestrator over real DDS topics."""

    def __init__(self, log_dir: str):
        super().__init__("ares_poc07_mission_orchestrator")
        self.orch = Mission11StepOrchestrator(
            OrchestratorConfig(
                time_limit_s=180.0,
                support_distance_threshold_m=12.0,
                log_dir=log_dir,
            )
        )
        self.sim_now = 0.0
        self.r1_xy = (0.0, 0.0)
        self.r2_xy = (0.0, -0.8)
        self.dup_reject_count = 0
        self.noise_reject_count = 0

        self.cmd1_pub = self.create_publisher(Twist, "/go2_1/cmd_vel", 10)
        self.cmd2_pub = self.create_publisher(Twist, "/go2_2/cmd_vel", 10)
        self.state_pub = self.create_publisher(String, "/mission/state", 10)
        self.path_pub = self.create_publisher(RosPath, "/mission/pose_graph_path", 10)

        self.create_subscription(Clock, "/clock", self.on_clock, 20)
        self.create_subscription(Odometry, "/go2_1/odom", self.on_odom1, 20)
        self.create_subscription(Odometry, "/go2_2/odom", self.on_odom2, 20)
        self.create_subscription(VictimCandidate, "/perception/victim_candidates", self.on_candidate, 20)

    def on_clock(self, msg: Clock):
        self.sim_now = msg.clock.sec + msg.clock.nanosec * 1e-9
        was_stopped = self.orch.hard_stopped
        if self.orch.check_time_limit(self.sim_now) and not was_stopped:
            # Immediate global 180s zero-velocity publish on BOTH robots!
            self.cmd1_pub.publish(Twist())
            self.cmd2_pub.publish(Twist())
            s = String()
            s.data = self.orch.state
            self.state_pub.publish(s)

    def on_odom1(self, msg: Odometry):
        self.r1_xy = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        self.orch.on_odom(self.sim_now, self.r1_xy, self.r2_xy, is_segment_free=corridor_line_of_sight_free)

    def on_odom2(self, msg: Odometry):
        self.r2_xy = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        self.orch.on_odom(self.sim_now, self.r1_xy, self.r2_xy, is_segment_free=corridor_line_of_sight_free)

    def on_candidate(self, msg: VictimCandidate):
        p = msg.pose.pose.position
        d = math.hypot(p.x - self.r1_xy[0], p.y - self.r1_xy[1])
        res = self.orch.on_victim_observation(
            VictimObservation(
                obs_id=int(msg.id),
                x=float(p.x),
                y=float(p.y),
                z=float(p.z),
                distance_m=d,
                confidence=float(msg.confidence),
                sim_time_s=self.sim_now,
            ),
            self.sim_now,
        )
        if res == "DUPLICATE_CONTINUE":
            self.dup_reject_count += 1
        elif res == "UNCONFIRMED":
            self.noise_reject_count += 1


class SimHarnessNode(Node):
    """Publishes /clock, /go2_1/odom, /go2_2/odom, /perception/victim_candidates and records cmd_vel latency."""

    def __init__(self):
        super().__init__("ares_poc07_sim_harness")
        self.clock_pub = self.create_publisher(Clock, "/clock", 20)
        self.odom1_pub = self.create_publisher(Odometry, "/go2_1/odom", 20)
        self.odom2_pub = self.create_publisher(Odometry, "/go2_2/odom", 20)
        self.cand_pub = self.create_publisher(VictimCandidate, "/perception/victim_candidates", 20)

        self.last_cmd1 = (0.0, 0.0)
        self.last_cmd2 = (0.0, 0.0)
        self.stop_cmd1_wall: float | None = None
        self.stop_cmd2_wall: float | None = None
        self.t180_published_wall: float | None = None

        self.create_subscription(Twist, "/go2_1/cmd_vel", self._cb1, 20)
        self.create_subscription(Twist, "/go2_2/cmd_vel", self._cb2, 20)

    def _cb1(self, msg: Twist):
        self.last_cmd1 = (msg.linear.x, msg.angular.z)
        if self.t180_published_wall is not None and abs(msg.linear.x) < 1e-6 and abs(msg.angular.z) < 1e-6:
            if self.stop_cmd1_wall is None:
                self.stop_cmd1_wall = time.perf_counter()

    def _cb2(self, msg: Twist):
        self.last_cmd2 = (msg.linear.x, msg.angular.z)
        if self.t180_published_wall is not None and abs(msg.linear.x) < 1e-6 and abs(msg.angular.z) < 1e-6:
            if self.stop_cmd2_wall is None:
                self.stop_cmd2_wall = time.perf_counter()

    def pub_clock(self, t_s: float):
        c = Clock()
        c.clock.sec = int(t_s)
        c.clock.nanosec = int(round((t_s - int(t_s)) * 1e9)) % 1_000_000_000
        self.clock_pub.publish(c)

    def pub_odom(self, pub, x: float, y: float, yaw: float):
        m = Odometry()
        m.pose.pose.position.x = float(x)
        m.pose.pose.position.y = float(y)
        m.pose.pose.orientation.z = math.sin(yaw * 0.5)
        m.pose.pose.orientation.w = math.cos(yaw * 0.5)
        pub.publish(m)

    def pub_candidate(self, cid: int, x: float, y: float, conf: float = 0.92):
        m = VictimCandidate()
        m.id = cid
        m.pose.header.frame_id = "map"
        m.pose.pose.position.x = float(x)
        m.pose.pose.position.y = float(y)
        m.pose.pose.position.z = 0.0
        m.confidence = float(conf)
        m.source = "thermal_seg_depth"
        self.cand_pub.publish(m)


def interpolate_segments(waypoints, step_m: float = 0.15):
    pts = []
    for i in range(len(waypoints) - 1):
        ax, ay = waypoints[i]
        bx, by = waypoints[i + 1]
        d = math.hypot(bx - ax, by - ay)
        n = max(1, int(math.ceil(d / step_m)))
        for k in range(n):
            u = k / n
            pts.append((ax + u * (bx - ax), ay + u * (by - ay), 0.0))
    pts.append((waypoints[-1][0], waypoints[-1][1], 0.0))
    return pts


def main():
    os.environ.setdefault("ROS_DOMAIN_ID", "157")
    results_dir = POC_DIR / "results"
    csv_dir = results_dir / "poc07_logs"
    results_dir.mkdir(parents=True, exist_ok=True)
    csv_dir.mkdir(parents=True, exist_ok=True)

    rclpy.init()
    mission_node = MissionRosNode(log_dir=str(csv_dir))
    sim_node = SimHarnessNode()
    exec_multi = rclpy.executors.SingleThreadedExecutor()
    exec_multi.add_node(mission_node)
    exec_multi.add_node(sim_node)

    def spin_frames(n: int = 4):
        for _ in range(n):
            exec_multi.spin_once(timeout_sec=0.002)

    t_sim = 0.0
    r1_x, r1_y, r1_yaw = 0.0, 0.0, 0.0
    r2_x, r2_y, r2_yaw = 0.0, -0.8, 0.0

    # Step 1: Start mission at (0, 0)
    mission_node.orch.start_mission(sim_time_s=0.0, go2_1_xy=(0.0, 0.0), go2_2_xy=(0.0, -0.8), mission_id="poc07_verify")

    # Build Go2-1 exploration path BEFORE Victim A (true distance = 8.00 m):
    # - Walk (0,0) -> (4,0) [4m]
    # - Dead-end room round-trip (4,0) -> (4,7) -> (4,0) [+14m redundant!]
    # - 720 deg (4*pi rad) in-place scan rotation at (4,0) [+0m net, pure spin!]
    # - Side loop (4,0) -> (6,0) -> (6,-3) -> (4,-3) -> (4,0) [+10m redundant loop!]
    # - Continue (4,0) -> (6.2, 0.0) where Victim A at (8.0, 0.0) comes into thermal camera view!
    seg_a1 = interpolate_segments([(0.0, 0.0), (4.0, 0.0), (4.0, 7.0), (4.0, 0.0)])
    spins_720 = [(4.0, 0.0, k * (4.0 * math.pi / 40.0)) for k in range(41)]
    seg_a2 = interpolate_segments([(4.0, 0.0), (6.0, 0.0), (6.0, -3.0), (4.0, -3.0), (4.0, 0.0), (6.2, 0.0)])

    for x, y, yaw in seg_a1 + spins_720 + seg_a2:
        t_sim += 0.25
        r1_x, r1_y, r1_yaw = x, y, yaw
        sim_node.pub_clock(t_sim)
        sim_node.pub_odom(sim_node.odom1_pub, r1_x, r1_y, r1_yaw)
        sim_node.pub_odom(sim_node.odom2_pub, r2_x, r2_y, r2_yaw)
        spin_frames(4)

    # Inject 1-frame noise spike -> must NOT stop exploration!
    sim_node.pub_candidate(999, 7.5, 0.5, conf=0.90)
    spin_frames(4)
    state_after_1frame_noise = mission_node.orch.state
    mission_node.orch.on_victim_observation(None, t_sim)
    mission_node.orch.on_victim_observation(None, t_sim)

    # Now emit 4 consecutive frames of Victim A at (8.0, 0.0) (true distance = 8.00 m < 12.0 m threshold)
    for _ in range(4):
        t_sim += 0.1
        sim_node.pub_clock(t_sim)
        sim_node.pub_candidate(1, 8.0, 0.0, conf=0.93)
        spin_frames(4)

    # Step 5: Drive Go2-1 to approach_xy (~6.85, 0.0) -> triggers Step 6, 7, 8-B, 9, 10 automatically!
    app_a = mission_node.orch.go2_1_goal or (6.85, 0.0)
    for x, y, yaw in interpolate_segments([(r1_x, r1_y), app_a], step_m=0.12):
        t_sim += 0.15
        r1_x, r1_y, r1_yaw = x, y, yaw
        sim_node.pub_clock(t_sim)
        sim_node.pub_odom(sim_node.odom1_pub, r1_x, r1_y, r1_yaw)
        spin_frames(4)

    go2_2_dispatched_for_a = bool(mission_node.orch.go2_2_busy_victim_id is not None)
    state_after_a = mission_node.orch.state

    # Re-observe Victim A 5 times -> must be 100% rejected as duplicate while staying in EXPLORING!
    for _ in range(5):
        t_sim += 0.1
        sim_node.pub_clock(t_sim)
        sim_node.pub_candidate(1, 8.04, -0.03, conf=0.95)
        spin_frames(4)
    state_after_dup_a = mission_node.orch.state

    # Explore onward to Victim B at (12.0, 6.0):
    # Include +12.8m dead-end Room 2 detour (10,0)->(10,6.4)->(10,0) so raw_odom > 50m!
    seg_b = interpolate_segments([
        (r1_x, r1_y), (10.0, 0.0), (10.0, 6.4), (10.0, 0.0), (12.0, 0.0), (12.0, 4.2)
    ])
    for x, y, yaw in seg_b:
        t_sim += 0.25
        r1_x, r1_y, r1_yaw = x, y, yaw
        sim_node.pub_clock(t_sim)
        sim_node.pub_odom(sim_node.odom1_pub, r1_x, r1_y, r1_yaw)
        spin_frames(4)

    for _ in range(4):
        t_sim += 0.1
        sim_node.pub_clock(t_sim)
        sim_node.pub_candidate(2, 12.0, 6.0, conf=0.94)
        spin_frames(4)

    app_b = mission_node.orch.go2_1_goal or (12.0, 4.85)
    for x, y, yaw in interpolate_segments([(r1_x, r1_y), app_b], step_m=0.12):
        t_sim += 0.15
        r1_x, r1_y, r1_yaw = x, y, yaw
        sim_node.pub_clock(t_sim)
        sim_node.pub_odom(sim_node.odom1_pub, r1_x, r1_y, r1_yaw)
        spin_frames(4)

    # Verify Step 8-A: Go2-2 received support path and drives along it to deliver supplies!
    support_path_b_len = len(mission_node.orch.go2_2_path)
    for px, py in list(mission_node.orch.go2_2_path)[::3] + [mission_node.orch.go2_2_path[-1]]:
        t_sim += 0.18
        r2_x, r2_y = px, py
        sim_node.pub_clock(t_sim)
        sim_node.pub_odom(sim_node.odom2_pub, r2_x, r2_y, 0.0)
        spin_frames(4)

    state_after_b_delivery = mission_node.orch.state

    # Now advance Go2-1 up the East wing to (12.0, 10.2) and detect Victim C at (12.0, 12.0) (true dist 24.0m)
    # so Go2-2 is actively EN ROUTE when t = 180.0 s global interrupt strikes!
    for x, y, yaw in interpolate_segments([(r1_x, r1_y), (12.0, 10.2)], step_m=0.20):
        t_sim += 0.20
        r1_x, r1_y, r1_yaw = x, y, yaw
        sim_node.pub_clock(t_sim)
        sim_node.pub_odom(sim_node.odom1_pub, r1_x, r1_y, r1_yaw)
        spin_frames(4)

    for _ in range(4):
        t_sim += 0.1
        sim_node.pub_clock(t_sim)
        sim_node.pub_candidate(3, 12.0, 12.0, conf=0.91)
        spin_frames(4)

    app_c = mission_node.orch.go2_1_goal or (12.0, 10.85)
    for x, y, yaw in interpolate_segments([(r1_x, r1_y), app_c], step_m=0.12):
        t_sim += 0.15
        r1_x, r1_y, r1_yaw = x, y, yaw
        sim_node.pub_clock(t_sim)
        sim_node.pub_odom(sim_node.odom1_pub, r1_x, r1_y, r1_yaw)
        spin_frames(4)

    # Publish non-zero moving commands prior to 180.0s, then fire t = 180.0s /clock and measure hard-stop latency!
    moving = Twist()
    moving.linear.x = 0.85
    mission_node.cmd1_pub.publish(moving)
    mission_node.cmd2_pub.publish(moving)
    spin_frames(4)

    sim_node.t180_published_wall = time.perf_counter()
    sim_node.pub_clock(180.02)
    while (sim_node.stop_cmd1_wall is None or sim_node.stop_cmd2_wall is None) and (
        time.perf_counter() - sim_node.t180_published_wall < 1.0
    ):
        exec_multi.spin_once(timeout_sec=0.001)

    lat1_s = (sim_node.stop_cmd1_wall - sim_node.t180_published_wall) if sim_node.stop_cmd1_wall else 9.9
    lat2_s = (sim_node.stop_cmd2_wall - sim_node.t180_published_wall) if sim_node.stop_cmd2_wall else 9.9
    max_stop_latency_s = max(lat1_s, lat2_s)

    # Read and validate generated CSV
    csv_path = mission_node.orch.csv_saved_path
    csv_rows = []
    csv_header = []
    if csv_path and os.path.isfile(csv_path):
        with open(csv_path, encoding="utf-8") as f:
            reader = csv.DictReader(f)
            csv_header = list(reader.fieldnames or [])
            csv_rows = list(reader)

    va = csv_rows[0] if len(csv_rows) >= 1 else {}
    vb = csv_rows[1] if len(csv_rows) >= 2 else {}
    vc = csv_rows[2] if len(csv_rows) >= 3 else {}

    net_a = float(va.get("net_effective_distance_m", -1.0))
    raw_a = float(va.get("raw_odom_distance_m", 0.0))
    net_b = float(vb.get("net_effective_distance_m", -1.0))
    raw_b = float(vb.get("raw_odom_distance_m", 0.0))

    gt_a = 8.0
    gt_b = math.hypot(11.55, 0.45) + math.hypot(12.0 - 11.55, 6.0 - 0.45)  # 17.127 m exact inflated Euclidean shortest
    err_a_pct = abs(net_a - gt_a) / gt_a * 100.0
    err_b_pct = abs(net_b - gt_b) / gt_b * 100.0

    criteria = {
        "c1_net_distance_err_le_5pct_under_heavy_detour": bool(
            raw_a > 30.0 and err_a_pct <= 5.0 and raw_b > 50.0 and err_b_pct <= 5.0
        ),
        "c2_victim_a_short_dist_8B_skip_and_resume": bool(
            not go2_2_dispatched_for_a
            and va.get("support_required") == "False"
            and va.get("go2_2_dispatch_status") == "SKIPPED_SHORT_DIST"
            and state_after_a == "EXPLORING"
            and state_after_1frame_noise == "EXPLORING"
            and state_after_dup_a == "EXPLORING"
            and mission_node.dup_reject_count == 5
        ),
        "c3_victim_b_long_dist_8A_dispatch_deliver_and_resume": bool(
            support_path_b_len >= 100
            and vb.get("support_required") == "True"
            and vb.get("go2_2_dispatch_status") == "DELIVERED"
            and state_after_b_delivery == "EXPLORING"
        ),
        "c4_180s_interrupt_stop_le_015s_and_csv_100pct_valid": bool(
            max_stop_latency_s <= 0.15
            and csv_header == CSV_COLUMNS
            and len(csv_rows) == 3
            and vc.get("go2_2_dispatch_status") == "EN_ROUTE_INTERRUPTED_180S"
            and vc.get("mission_end_reason") == "TIME_LIMIT_180S"
        ),
    }

    report = {
        "poc_id": "PoC-07",
        "victim_A_gt_8m": {
            "raw_odom_m": raw_a,
            "net_effective_m": net_a,
            "error_pct": round(err_a_pct, 2),
            "branch": va.get("go2_2_dispatch_status"),
        },
        "victim_B_gt_18m": {
            "raw_odom_m": raw_b,
            "net_effective_m": net_b,
            "error_pct": round(err_b_pct, 2),
            "support_path_waypoints": support_path_b_len,
            "branch": vb.get("go2_2_dispatch_status"),
        },
        "victim_C_interrupted_at_180s": {
            "net_effective_m": float(vc.get("net_effective_distance_m", 0.0)),
            "branch": vc.get("go2_2_dispatch_status"),
        },
        "single_frame_noise_ignored": state_after_1frame_noise == "EXPLORING",
        "duplicate_revisit_rejected_frames": mission_node.dup_reject_count,
        "global_180s_stop_latency_ms": round(max_stop_latency_s * 1000.0, 2),
        "csv_saved_path": csv_path,
        "csv_columns_valid": csv_header == CSV_COLUMNS,
        "criteria": criteria,
        "overall_pass": all(criteria.values()),
    }
    out_p = results_dir / "poc_07_report.json"
    out_p.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
    print(json.dumps(report, indent=2, ensure_ascii=False), flush=True)

    mission_node.destroy_node()
    sim_node.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if report["overall_pass"] else 1)


if __name__ == "__main__":
    main()
