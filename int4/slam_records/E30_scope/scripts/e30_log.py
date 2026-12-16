#!/usr/bin/env python3
"""e30_log.py <run폴더>: 2초(시뮬)마다 /map 을 눌러 담는다 → maps.npz (metrics.py), mapper.npz (마지막 지도), full.npz (나중에 뼈대를 다시 그릴 때). 탐색 끝 시각은 done.txt"""
import signal, sys, zlib, numpy as np, rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Bool
def off(*_): raise KeyboardInterrupt
signal.signal(signal.SIGTERM, off); signal.signal(signal.SIGINT, off); L = sys.argv[1]; rclpy.init(); n = rclpy.create_node("e30_log"); C = [0.0]; T, F, Z = [], [], []; last = [-9.0, None]; Q = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
def on(m):
    if C[0] - last[0] < 2: return
    last[0] = C[0]; g = np.array(m.data, np.int8); last[1] = m.info; T.append(C[0]); F.append(np.packbits((g >= 0) & (g < 90))); Z.append(zlib.compress(g.tobytes(), 1))
def done(m):
    if m.data: open(L + "/done.txt", "a").write(f"{C[0]:.2f}\n")
n.create_subscription(OccupancyGrid, "/map", on, Q); n.create_subscription(Bool, "/planner/explore_done", done, Q); n.create_subscription(Clock, "/clock", lambda m: C.__setitem__(0, m.clock.sec + m.clock.nanosec * 1e-9), 1)
try: rclpy.spin(n)
except BaseException: pass
i = last[1]; org = dict(ox=i.origin.position.x, oy=i.origin.position.y, res=i.resolution); g = np.frombuffer(zlib.decompress(Z[-1]), np.int8).reshape(i.height, i.width)
np.savez_compressed(L + "/maps.npz", t=np.array(T), free=np.array(F)); np.savez_compressed(L + "/mapper.npz", g=g, t=T[-1], **org); np.savez(L + "/full.npz", t=np.array(T), z=np.array(Z, dtype=object), shape=g.shape, **org); print("지도", len(T))
