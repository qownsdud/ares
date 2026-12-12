"""Isaac 없이 경로 추종을 눈으로 확인하는 시뮬레이터.

Go2 대신 '명령한 속도로 조금 늦게 따라가는 점 로봇'을 쓴다.
실행: python3 tools/sim_follow.py   → sim_follow.png 저장
"""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from ares_control.command_filter import CommandFilter
from ares_control.pure_pursuit import PurePursuit

for f in ["Noto Sans CJK KR", "NanumGothic", "Noto Sans KR"]:
    if any(f in x.name for x in matplotlib.font_manager.fontManager.ttflist):
        plt.rcParams["font.family"] = f
        break
plt.rcParams["axes.unicode_minus"] = False


def make_path():
    """병원 복도처럼: 오른쪽으로 6 m 가다가 위로 4 m (꺾이는 경로, 0.1 m 간격)."""
    pts = [(x * 0.1, 0.0) for x in range(0, 61)]
    pts += [(6.0, y * 0.1) for y in range(1, 41)]
    return pts


def run(dt=0.05, t_max=40.0, start=(0.0, -0.6, math.radians(180))):
    follower = PurePursuit()
    follower.set_path(make_path())
    bridge = CommandFilter()

    x, y, yaw = start
    vx_act = wz_act = 0.0
    tau = 0.3                     # Go2가 명령 속도를 따라가는 데 걸리는 시간(가정)
    log = []
    t = 0.0
    while t < t_max:
        r = follower.compute(x, y, yaw)                 # ① 경로 추종: 위치 → cmd_vel
        bridge.on_cmd_vel(t, r.vx, 0.0, r.wz)           # ② cmd_vel 전송 (ROS 대신 함수 호출)
        cmd = bridge.step(t, dt)                        # ③ 브리지: 제한 · 부드럽게
        vx_act += (cmd[0] - vx_act) * dt / tau          # ④ 로봇이 그 속도로 걷는다 (Go2 대신)
        wz_act += (cmd[2] - wz_act) * dt / tau
        x += vx_act * math.cos(yaw) * dt
        y += vx_act * math.sin(yaw) * dt
        yaw += wz_act * dt
        log.append((t, x, y, yaw, r.vx, r.wz, vx_act, r.status, r.target))
        if r.status == "ARRIVED":
            break
        t += dt
    return follower.path, log


def main():
    path, log = run()
    fig = plt.figure(figsize=(12, 6))
    ax = fig.add_subplot(1, 2, 1)
    ax.plot(*zip(*path), "--", color="#8a857c", label="경로 (경로 계획이 준 점들)")
    ax.plot([l[1] for l in log], [l[2] for l in log], color="#c8371e", lw=2, label="로봇이 실제 지나간 길")
    for l in log[::25]:
        if l[8]:
            ax.plot([l[1], l[8][0]], [l[2], l[8][1]], color="#3e6fa8", lw=0.8)
            ax.plot(*l[8], "o", color="#3e6fa8", ms=3)
        ax.arrow(l[1], l[2], 0.25 * math.cos(l[3]), 0.25 * math.sin(l[3]), head_width=0.08, color="#2f7f67")
    ax.plot(*path[-1], "*", ms=14, color="#b07d1e", label="목표")
    ax.plot([], [], color="#3e6fa8", label="그 순간 고른 앞쪽 목표점")
    ax.set_aspect("equal")
    ax.set_title(f"경로 추종 결과: {log[-1][7]} ({log[-1][0]:.1f}초)")
    ax.legend(loc="upper left", fontsize=9)
    ax.grid(alpha=0.3)

    ax2 = fig.add_subplot(2, 2, 2)
    ax2.plot([l[0] for l in log], [l[4] for l in log], label="vx 명령 (추종이 계산)")
    ax2.plot([l[0] for l in log], [l[6] for l in log], label="vx 실제 (로봇)")
    ax2.set_ylabel("전진 속도 [m/s]")
    ax2.legend(fontsize=9)
    ax2.grid(alpha=0.3)
    ax3 = fig.add_subplot(2, 2, 4)
    ax3.plot([l[0] for l in log], [l[5] for l in log], color="#6a5aae", label="wz 명령")
    rot = [l[0] for l in log if l[7] == "ROTATING"]
    if rot:
        ax3.axvspan(min(rot), max(rot), color="#faefd6", label="제자리 회전 구간")
    ax3.set_xlabel("시간 [s]")
    ax3.set_ylabel("회전 속도 [rad/s]")
    ax3.legend(fontsize=9)
    ax3.grid(alpha=0.3)
    fig.tight_layout()
    out = os.path.join(os.path.dirname(__file__), "..", "sim_follow.png")
    fig.savefig(out, dpi=110)
    last = log[-1]
    gx, gy = path[-1]
    print(f"status={last[7]} time={last[0]:.1f}s final_error={math.hypot(gx - last[1], gy - last[2]):.3f} m")


if __name__ == "__main__":
    main()
