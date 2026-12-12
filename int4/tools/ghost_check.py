#!/usr/bin/env python3
"""robot1 이 지나간 자리가 robot2 costmap 에 벽으로 남았는지: ghost_check.py <run폴더>/trace.csv"""
import csv, sys, numpy as np, rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile
rclpy.init(); n = rclpy.create_node("ghost"); G = {}; L = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
for k, t in (("map", "/map_web"), ("cost", "/robot2/global_costmap/costmap")): n.create_subscription(OccupancyGrid, t, lambda m, k=k: G.__setitem__(k, m), L)
while len(G) < 2: rclpy.spin_once(n, timeout_sec=1)
np.savez(sys.argv[1] + ".ghost.npz", **{k: np.array(m.data, np.int16).reshape(m.info.height, m.info.width) for k, m in G.items()}, o=[(m.info.origin.position.x, m.info.origin.position.y) for m in G.values()]); print({k: (m.info.width, m.info.height, m.info.origin.position.x, m.info.origin.position.y, dict(zip(*[v.tolist() for v in np.unique(np.array(m.data), return_counts=True)])) if k == "map" else "") for k, m in G.items()})
T = [(float(r["x"]), float(r["y"])) for r in csv.DictReader(open(sys.argv[1])) if r["robot"] == "robot1"]; now = T[-1]; bad = 0; free = 0
A = {k: np.array(m.data, np.int16).reshape(m.info.height, m.info.width) for k, m in G.items()}; o = G["cost"].info.origin.position
for x, y in T:
    if np.hypot(x - now[0], y - now[1]) < 1.0: continue
    i, j = int((y - o.y) / .05), int((x - o.x) / .05)
    if 0 <= i < A["cost"].shape[0] and 0 <= j < A["cost"].shape[1] and A["map"][i, j] == 0: free += 1; bad += A["cost"][i, j] >= 99
print(f"robot1 이 지나간 빈 자리 {free} 곳 중 robot2 지도에 벽으로 남은 곳 {bad}")
