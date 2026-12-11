#!/usr/bin/env python3
"""로봇마다 다른 goal_pose 를 보내고 plan_status 가 ARRIVED 가 될 때까지 지켜본다 (시스템 ROS 2 Jazzy).

  python3 src/ares_planning/tools/multi_goal_check.py --goal robot1=8.0,3.0 --goal robot2=-4.8,10.0
  python3 src/ares_planning/tools/multi_goal_check.py --goal robot1=8.0,3.0 --timeout 180

로봇별로 상태 변화 (시각 포함), 도착 시간, 마지막 odom 위치와 목표까지 거리를 출력한다.
모든 로봇이 ARRIVED 면 종료 코드 0, 하나라도 FAILED · NO_PATH · 시간 초과면 1.
"""
import argparse
import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import String

FINAL = ("ARRIVED", "FAILED", "NO_PATH")


def parse_goal(text):
    ns, _, xy = text.partition("=")
    parts = [float(v) for v in xy.split(",")]
    x, y = parts[0], parts[1]
    yaw = parts[2] if len(parts) > 2 else 0.0
    return ns.strip().strip("/"), (x, y, yaw)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--goal", action="append", required=True, help="ns=x,y[,yaw] (여러 번)")
    ap.add_argument("--timeout", type=float, default=180.0, help="전체 제한 시간 [s]")
    ap.add_argument("--wait", type=float, default=60.0, help="planner · odom 이 준비될 때까지 기다리는 시간 [s]")
    args = ap.parse_args()
    goals = dict(parse_goal(g) for g in args.goal)

    rclpy.init()
    node = rclpy.create_node("multi_goal_check")
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    status_qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                            reliability=ReliabilityPolicy.RELIABLE)
    st = {ns: {"status": None, "hist": [], "odom": None, "sent": None, "done": None} for ns in goals}
    t0 = time.monotonic()

    def status_cb(ns):
        def cb(msg):
            s = st[ns]
            if s["sent"] is None:
                return                      # 보내기 전 (TRANSIENT_LOCAL 로 남은 이전 상태) 는 무시
            s["status"] = msg.data
            s["hist"].append((round(time.monotonic() - s["sent"], 1), msg.data))
            print(f"[{time.monotonic() - t0:6.1f}s] /{ns}/plan_status {msg.data}", flush=True)
            if msg.data in FINAL and s["done"] is None:
                s["done"] = time.monotonic()
        return cb

    def odom_cb(ns):
        def cb(msg):
            p = msg.pose.pose.position
            st[ns]["odom"] = (p.x, p.y)
        return cb

    pubs = {}
    for ns in goals:
        node.create_subscription(String, f"/{ns}/plan_status", status_cb(ns), status_qos)
        node.create_subscription(Odometry, f"/{ns}/odom", odom_cb(ns), qos_profile_sensor_data)
        pubs[ns] = node.create_publisher(PoseStamped, f"/{ns}/goal_pose", 10)

    # planner (goal_pose 구독자) 와 odom 이 준비될 때까지
    while time.monotonic() - t0 < args.wait:
        ex.spin_once(timeout_sec=0.1)
        if all(pubs[ns].get_subscription_count() > 0 and st[ns]["odom"] is not None for ns in goals):
            break
    else:
        print("[goal] planner 또는 odom 이 준비되지 않았습니다:",
              {ns: (pubs[ns].get_subscription_count(), st[ns]["odom"]) for ns in goals})
        rclpy.try_shutdown()
        return 2

    for ns, (x, y, yaw) in goals.items():
        m = PoseStamped()
        m.header.frame_id = "map"
        m.header.stamp = node.get_clock().now().to_msg()
        m.pose.position.x, m.pose.position.y = x, y
        m.pose.orientation.z, m.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        st[ns]["sent"] = time.monotonic()
        st[ns]["start"] = st[ns]["odom"]
        pubs[ns].publish(m)
        print(f"[{time.monotonic() - t0:6.1f}s] /{ns}/goal_pose ({x}, {y}) 보냄, 현재 {tuple(round(v, 2) for v in st[ns]['odom'])}",
              flush=True)

    t_send = time.monotonic()
    while time.monotonic() - t_send < args.timeout and not all(s["done"] for s in st.values()):
        ex.spin_once(timeout_sec=0.1)
    for _ in range(10):
        ex.spin_once(timeout_sec=0.05)

    ok = True
    print("\n로봇    결과       시간[s]  시작 → 끝 odom              목표까지[m]")
    for ns, (x, y, _yaw) in goals.items():
        s = st[ns]
        end = s["odom"]
        dist = math.hypot(end[0] - x, end[1] - y)
        dur = f"{s['done'] - s['sent']:.1f}" if s["done"] else f">{args.timeout:.0f}"
        res = s["status"] if s["done"] else f"시간초과({s['status']})"
        ok &= s["status"] == "ARRIVED"
        print(f"{ns:7s} {res:10s} {dur:>7s}  ({s['start'][0]:.2f}, {s['start'][1]:.2f}) → ({end[0]:.2f}, {end[1]:.2f})"
              f"   {dist:.3f}   {s['hist']}")
    ex.remove_node(node)
    node.destroy_node()
    rclpy.try_shutdown()
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
