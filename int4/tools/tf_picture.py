#!/usr/bin/env python3
"""TF 트리 그림: tf_picture.py <out.png> (run4 에서 잰 변환 목록)"""
import sys, matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
from matplotlib import font_manager as F
plt.rcParams["font.family"] = next((f.name for f in F.fontManager.ttflist if "CJK" in f.name or "Nanum" in f.name), "sans-serif")
N = {"map": (6, 3.4), "robot1/odom": (3, 2.4), "robot2/odom": (9, 2.4), "robot1/base": (3, 1.4), "robot2/base": (9, 1.4), "robot1/lidar": (1.5, .4), "robot1/FrontCamera": (4.5, .4), "robot2/lidar": (9, .4)}
E = [("map", "robot1/odom", "고정: test1 매퍼"), ("map", "robot2/odom", "고정: nav.launch.py"), ("robot1/odom", "robot1/base", "시뮬레이터 (시뮬 시간 47 Hz)"), ("robot2/odom", "robot2/base", "시뮬레이터 (시뮬 시간 47 Hz)"), ("robot1/base", "robot1/lidar", "고정"), ("robot1/base", "robot1/FrontCamera", "고정"), ("robot2/base", "robot2/lidar", "고정")]
f, a = plt.subplots(figsize=(12, 5.4)); a.axis("off"); a.set(xlim=(0, 12), ylim=(0, 4))
for p, c, t in E:
    (x0, y0), (x1, y1) = N[p], N[c]; a.annotate("", (x1, y1 + .17), (x0, y0 - .17), arrowprops=dict(arrowstyle="->", color="#52514e", lw=1.6)); a.text((x0 + x1) / 2 + .12, (y0 + y1) / 2, t, fontsize=9.5, color="#52514e", va="center")
for n, (x, y) in N.items(): a.text(x, y, n, ha="center", va="center", fontsize=12, bbox=dict(boxstyle="round,pad=.45", fc="#cde2fb" if "robot1" in n else "#fde3c4" if "robot2" in n else "#eeeeec", ec="#898781"))
a.set_title("int4 TF 트리 — 모든 프레임의 부모는 하나, odom 은 시뮬레이터 정답 위치", fontsize=13, loc="left"); f.savefig(sys.argv[1], dpi=110, bbox_inches="tight")
