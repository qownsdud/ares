#!/usr/bin/env python3
"""만들어지는 지도를 그림으로 찍는다: /map + 두 로봇 위치·지나온 길 + 탐색 경로 + 찾은 사람. map_film.py <저장폴더> [폴더이름: 2초에 한 장] (compose.py 가 읽는 webframes/<ms>.jpg)"""
import json, math, sys, time
from pathlib import Path
import cv2, numpy as np, rclpy
from nav_msgs.msg import OccupancyGrid, Odometry, Path as NPath
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data as Q
from std_msgs.msg import String
SLOW = len(sys.argv) > 2; D = Path(sys.argv[1]).expanduser() / (sys.argv[2] if SLOW else "webframes"); D.mkdir(parents=True, exist_ok=True); L = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
rclpy.init(); n = rclpy.create_node("map_film"); S = dict(map=None, path=[], people=[], robot1=[], robot2=[], goal=[]); t0 = [0]
def odom(r, m): p, q = m.pose.pose.position, m.pose.pose.orientation; S[r].append((p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))))
for r in ("robot1", "robot2"): n.create_subscription(Odometry, f"/{r}/odom", lambda m, r=r: odom(r, m), Q)
n.create_subscription(OccupancyGrid, "/map", lambda m: S.__setitem__("map", m), L); n.create_subscription(String, "/detected_people", lambda m: S.__setitem__("people", json.loads(m.data)), L)
for k, t in (("path", "/explorer_path"), ("goal", "/robot2/plan")): n.create_subscription(NPath, t, lambda m, k=k: S.__setitem__(k, [(p.pose.position.x, p.pose.position.y) for p in m.poses]), L if k == "path" else 5)
C = {"robot1": (255, 154, 76), "robot2": (58, 163, 242)}
def draw():
    m = S["map"]; i = m.info; g = np.array(m.data, np.int8).reshape(i.height, i.width); im = np.full((*g.shape, 3), (60, 52, 46), np.uint8); im[g == 0] = (235, 235, 235); im[g == 65] = (120, 170, 220); im[g >= 90] = (30, 30, 30)
    im = cv2.resize(im[::-1], None, fx=2, fy=2, interpolation=cv2.INTER_NEAREST); px = lambda x, y: (int((x - i.origin.position.x) / i.resolution * 2), int(im.shape[0] - (y - i.origin.position.y) / i.resolution * 2))  # noqa: E731
    for k, c in (("path", (200, 160, 0)), ("goal", (0, 120, 255))):
        if len(S[k]) > 1: cv2.polylines(im, [np.array([px(*p) for p in S[k]])], False, c, 2, cv2.LINE_AA)
    for r in C:
        T = S[r]
        if not T: continue
        cv2.polylines(im, [np.array([px(*p[:2]) for p in T[::10] + T[-1:]])], False, C[r], 2, cv2.LINE_AA); x, y, a = T[-1]
        cv2.fillPoly(im, [np.array([px(x + .45 * math.cos(a + d), y + .45 * math.sin(a + d)) for d in (0, 2.5, -2.5)])], C[r], cv2.LINE_AA); cv2.putText(im, r, (px(x, y)[0] + 12, px(x, y)[1] - 8), 0, .55, C[r], 2, cv2.LINE_AA)
    for p in S["people"]: cv2.circle(im, px(p["map_x"], p["map_y"]), 9, (40, 40, 230), -1, cv2.LINE_AA); cv2.putText(im, f"P{p['id']} {p['confidence']:.2f}", (px(p["map_x"], p["map_y"])[0] + 12, px(p["map_x"], p["map_y"])[1] + 5), 0, .5, (40, 40, 230), 2, cv2.LINE_AA)
    cv2.putText(im, f"/map  people {len(S['people'])}", (12, 28), 0, .7, (255, 255, 255), 2, cv2.LINE_AA); return im
try:
    while True:
        rclpy.spin_once(n, timeout_sec=0.1)
        if S["map"] is not None and time.time() - t0[0] > (2.0 if SLOW else 0.33): t0[0] = time.time(); cv2.imwrite(f"{D}/{int(time.time()*1000)}.jpg", draw(), [1, 85])
except KeyboardInterrupt: pass
