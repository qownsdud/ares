#!/usr/bin/env python3
"""두 로봇에 서로 다른 속도 명령을 줘서 따로 걷는지, 명령대로 움직이는지 잰다. walk_test.py [출력.json]"""
import json, math, sys, rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data as Q
from rosgraph_msgs.msg import Clock
#        초,  robot1 (vx, vy, wz),   robot2
SEQ = [(4, (0.6, 0, 0), (0, 0, 0)), (4, (0, 0, 0), (0.4, 0, 0)), (6, (0, 0, 0.9), (0, 0, -0.5)), (5, (0.5, 0, 0.5), (0.3, 0.2, 0)), (3, (-0.3, 0, 0), (-0.35, 0, 0)), (4, (0.2, 0, 0), (0, -0.3, 0)), (3, (0, 0, 0), (0, 0, 0))]
rclpy.init(); n = rclpy.create_node("walk_test"); now = [0.0]; od = {}; n.create_subscription(Clock, "/clock", lambda m: now.__setitem__(0, m.clock.sec + m.clock.nanosec * 1e-9), Q)
pub = {r: n.create_publisher(Twist, f"/{r}/cmd_vel", 1) for r in ("robot1", "robot2")}; log = {r: [] for r in pub}
def on(r, m): q = m.pose.pose.orientation; t = m.twist.twist; od[r] = 1; log[r].append((now[0], t.linear.x, t.linear.y, t.angular.z, m.pose.pose.position.z, 1 - 2 * (q.x**2 + q.y**2)))
for r in pub: n.create_subscription(Odometry, f"/{r}/odom", lambda m, r=r: on(r, m), Q)
while len(od) < 2 or not now[0]: rclpy.spin_once(n)
out = []; t0 = now[0]
for dur, *cmds in SEQ:
    a = now[0]
    while now[0] - a < dur:
        for r, c in zip(pub, cmds): m = Twist(); m.linear.x, m.linear.y, m.angular.z = map(float, c); pub[r].publish(m)
        e = now[0]
        while now[0] - e < 0.05: rclpy.spin_once(n, timeout_sec=0.2)
    for r, c in zip(pub, cmds):
        S = [s for s in log[r] if a + 1 < s[0] <= now[0]]; av = [sum(s[k] for s in S) / len(S) for k in (1, 2, 3)]; out.append(dict(robot=r, cmd=c, got=[round(v, 2) for v in av], z=round(min(s[4] for s in S), 2), tilt=round(max(math.degrees(math.acos(min(1, s[5]))) for s in S)))); print(out[-1], flush=True)
if len(sys.argv) > 1: json.dump(out, open(sys.argv[1], "w"), indent=1)
