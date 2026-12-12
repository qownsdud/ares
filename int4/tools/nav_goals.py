#!/usr/bin/env python3
"""robot2 이동 시험: nav_goals.py "x,y;x,y;..." → /robot2/navigate 로 차례로 보내고 결과·남은 거리·걸린 시간 (시뮬레이션) 을 적는다"""
import math, sys, rclpy
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data as Q
rclpy.init(); n = rclpy.create_node("nav_goals"); c = ActionClient(n, NavigateToPose, "/robot2/navigate"); p = [None]; n.create_subscription(Odometry, "/robot2/odom", lambda m: p.__setitem__(0, (m.pose.pose.position.x, m.pose.pose.position.y, m.header.stamp.sec)), Q); c.wait_for_server()
for g in sys.argv[1].split(";"):
    x, y = map(float, g.split(",")); m = NavigateToPose.Goal(); m.pose.header.frame_id = "map"; m.pose.pose.position.x, m.pose.pose.position.y = x, y; m.pose.pose.orientation.w = 1.0
    while p[0] is None: rclpy.spin_once(n)
    t0, way, last = p[0][2], 0.0, p[0]; f = c.send_goal_async(m); rclpy.spin_until_future_complete(n, f); h = f.result()
    if not h.accepted: print(g, "거절"); continue
    r = h.get_result_async()
    while not r.done() and p[0][2] - t0 < 150: rclpy.spin_once(n, timeout_sec=0.1); d = math.dist(p[0][:2], last[:2]); way, last = (way + d, p[0]) if d > 0.05 else (way, last)
    ok = r.done() and r.result().status == 4
    if not r.done(): h.cancel_goal_async(); rclpy.spin_once(n, timeout_sec=1)
    print(f"({x}, {y}) {'도착' if ok else '실패'} 남은 거리 {math.dist(p[0][:2], (x, y)):.2f} m, {p[0][2]-t0} s, 걸은 거리 {way:.1f} m", flush=True)
