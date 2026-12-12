#!/usr/bin/env python3
"""지도에 다른 로봇이 벽으로 찍히지 않게: robot1 라이다 · 깊이에서 robot2 둘레 --radius 안의 점을 지워 매퍼에만 준다.
/robot1/scan → /robot1/scan_map,  /robot1/camera/depth/image_raw → /robot1/depth_map   (주행용 DWA 는 원래 값을 써서 robot2 를 피한다)
지운 점은 라이다 0.0 (매퍼가 벽도 빈칸도 아니라고 본다), 깊이 NaN.
또 /robotN/scan → /robotN/scan_nav: RPLIDAR 는 '안 맞음' 을 -1 로 낸다 → Nav2 가 빈 공간으로 알도록 inf 로."""
import argparse, math
from collections import deque
import numpy as np, rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data as Q
from sensor_msgs.msg import CameraInfo, Image, LaserScan

ap = argparse.ArgumentParser(); ap.add_argument("--radius", type=float, default=0.5); a, ros = ap.parse_known_args()
rclpy.init(args=ros); n = rclpy.create_node("robot_filter"); P = {"robot1": deque(maxlen=60), "robot2": deque(maxlen=60)}; K = []
sec = lambda s: s.sec + s.nanosec * 1e-9  # noqa: E731
A = math.radians(18); C_B = np.array([[0, -math.sin(A), math.cos(A)], [-1, 0, 0], [0, -math.cos(A), -math.sin(A)]], np.float32)     # 카메라 광학 → 몸 (아래로 18도)


def rot(q): x, y, z, w = q.x, q.y, q.z, q.w; return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)], [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)], [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]], np.float32)
def at(ns, t): return min(P[ns], key=lambda e: abs(e[0] - t)) if P[ns] else None
def odom(ns, m): p = m.pose.pose.position; P[ns].append((sec(m.header.stamp), np.array([p.x, p.y, p.z], np.float32), rot(m.pose.pose.orientation)))


def scan(ns, m):
    r = np.asarray(m.ranges, np.float32); nav = r.copy(); nav[~np.isfinite(nav) | (nav < 0)] = np.inf; m.ranges = nav.tolist(); pub[ns].publish(m)
    if ns != "robot1": return
    t = sec(m.header.stamp); me, ot = at("robot1", t), at("robot2", t)
    if me and ot:
        ang = m.angle_min + np.arange(len(r)) * m.angle_increment; h = np.where(np.isfinite(r) & (r > 0), r, 99.0)
        w = me[2] @ np.vstack((h * np.cos(ang), h * np.sin(ang), np.full(len(r), 0.14))); d = np.hypot(w[0] + me[1][0] - ot[1][0], w[1] + me[1][1] - ot[1][1]); r = r.copy(); r[d < a.radius] = 0.0
    m.ranges = r.tolist(); mp.publish(m)


def depth(m):
    t = sec(m.header.stamp); me, ot = at("robot1", t), at("robot2", t)
    if K and me and ot and np.hypot(*(me[1] - ot[1])[:2]) < 5.0 and m.encoding == "32FC1":
        d = np.frombuffer(m.data, np.float32).reshape(m.height, -1).copy(); v, u = np.mgrid[0:m.height, 0:d.shape[1]]; fx, fy, cx, cy = K
        z = np.nan_to_num(d, posinf=99.0); b = np.stack(((u - cx) * z / fx, (v - cy) * z / fy, z)).reshape(3, -1); w = me[2] @ (C_B @ b + np.array([[0.32], [0], [0.06]])) + me[1][:, None]
        d.reshape(-1)[np.hypot(w[0] - ot[1][0], w[1] - ot[1][1]) < a.radius] = np.nan; m.data = d.tobytes()
    dp.publish(m)


pub = {ns: n.create_publisher(LaserScan, f"/{ns}/scan_nav", 5) for ns in P}; mp = n.create_publisher(LaserScan, "/robot1/scan_map", 5); dp = n.create_publisher(Image, "/robot1/depth_map", 2)
for ns in P: n.create_subscription(Odometry, f"/{ns}/odom", lambda m, ns=ns: odom(ns, m), Q); n.create_subscription(LaserScan, f"/{ns}/scan", lambda m, ns=ns: scan(ns, m), Q)
n.create_subscription(CameraInfo, "/robot1/camera/camera_info", lambda m: K.__setitem__(slice(None), [m.k[0], m.k[4], m.k[2], m.k[5]]), Q); n.create_subscription(Image, "/robot1/camera/depth/image_raw", depth, Q)
try: rclpy.spin(n)
except KeyboardInterrupt: pass
