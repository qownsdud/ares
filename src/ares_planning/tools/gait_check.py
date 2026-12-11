#!/usr/bin/env python3
"""Go2 걸음 품질 측정: 정해진 명령 순서를 보내고 속도 추종 오차 · 넘어짐 · 몸 높이를 잰다 (시스템 ROS 2 Jazzy).

  python3 src/ares_planning/tools/gait_check.py --robot robot1 --label urdf_pd --json out.json

명령 순서 (cmd_vel 20 Hz, 단계 사이 정지):
  정지 3 s → 직진 vx 0.5 m/s 20 s → 정지 2 s → [reset_pose: 시작 위치로] 정지 3 s → 제자리 회전 wz 0.5 rad/s 10 s → 정지 1 s
  직진에서 휘어 벽에 닿아도 회전은 넓은 시작 위치에서 잰다 (--no-reset 이면 되돌리지 않음).
  reset_pose 는 run_go2_multi_bridge.py 의 /robotN/reset_pose (std_msgs/Empty).
  (--straight-v, --straight-s, --turn-w, --turn-s 로 바꿀 수 있다)

단계별 지표 (각 단계 처음 --skip 초 (기본 1.0) 는 가속 구간이라 뺀다)
  vx / vy / wz 평균      odom twist (몸체 좌표계) 평균
  vx_err / wz_err        평균 오차 (실제 - 명령)  → 느리면 음수
  vx_rmse / wz_rmse      오차 RMS (걸음 흔들림 포함)
  vy_rms                 옆 미끄러짐 RMS (명령 0)
  드리프트               직진: 시작 방향에 수직인 옆 이동 [m], 방향 변화 [deg]
  z 평균 · 최저          몸 높이 (odom pose z)
  넘어짐                 위치가 한 번에 0.5 m 넘게 튄 횟수 (브리지가 넘어짐 reset 하면 spawn 으로 순간 이동)
                         + z < 0.15 m 로 내려간 횟수
"""
import argparse
import json
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Empty

JUMP_M = 0.5
LOW_Z = 0.15


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def mean(xs):
    return sum(xs) / len(xs) if xs else float("nan")


def rms(xs):
    return math.sqrt(sum(x * x for x in xs) / len(xs)) if xs else float("nan")


def summarize(name, cmd, samples, skip):
    """samples: [(t_rel, x, y, z, yaw, vx, vy, wz)]"""
    s = [r for r in samples if r[0] >= skip]
    if not s:
        return {"phase": name, "n": 0}
    vx = [r[5] for r in s]
    vy = [r[6] for r in s]
    wz = [r[7] for r in s]
    z = [r[3] for r in s]
    out = {
        "phase": name, "cmd": list(cmd), "n": len(s),
        "vx": round(mean(vx), 3), "vy": round(mean(vy), 3), "wz": round(mean(wz), 3),
        "vx_err": round(mean(vx) - cmd[0], 3), "wz_err": round(mean(wz) - cmd[2], 3),
        "vx_rmse": round(rms([v - cmd[0] for v in vx]), 3), "vy_rms": round(rms(vy), 3),
        "wz_rmse": round(rms([w - cmd[2] for w in wz]), 3),
        "z_mean": round(mean(z), 3), "z_min": round(min(z), 3),
    }
    x0, y0, yaw0 = samples[0][1], samples[0][2], samples[0][4]
    x1, y1, yaw1 = samples[-1][1], samples[-1][2], samples[-1][4]
    dx, dy = x1 - x0, y1 - y0
    out["forward_m"] = round(dx * math.cos(yaw0) + dy * math.sin(yaw0), 2)
    out["lateral_m"] = round(-dx * math.sin(yaw0) + dy * math.cos(yaw0), 2)
    # 누적 yaw 변화 (회전 단계는 여러 바퀴일 수 있으므로 매 샘플 차이를 더한다)
    turned = sum(wrap(samples[i][4] - samples[i - 1][4]) for i in range(1, len(samples)))
    out["yaw_change_deg"] = round(math.degrees(turned), 1)
    dur = samples[-1][0] - samples[0][0]
    if cmd[2] != 0.0 and dur > 0:
        out["yaw_rate_from_pose"] = round(turned / dur, 3)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--robot", default="robot1")
    ap.add_argument("--straight-v", type=float, default=0.5)
    ap.add_argument("--straight-s", type=float, default=20.0)
    ap.add_argument("--turn-w", type=float, default=0.5)
    ap.add_argument("--turn-s", type=float, default=10.0)
    ap.add_argument("--skip", type=float, default=1.0, help="각 단계 처음 이 시간 [s] 은 지표에서 뺀다")
    ap.add_argument("--wait", type=float, default=500.0, help="odom 을 기다리는 최대 시간 [s]")
    ap.add_argument("--no-reset", action="store_true", help="회전 전에 시작 위치로 되돌리지 않는다")
    ap.add_argument("--label", default="")
    ap.add_argument("--json", default="")
    args = ap.parse_args()

    phases = [("settle", (0.0, 0.0, 0.0), 3.0),
              ("straight", (args.straight_v, 0.0, 0.0), args.straight_s),
              ("stop1", (0.0, 0.0, 0.0), 2.0),
              ("reset", (0.0, 0.0, 0.0), 3.0),
              ("turn", (0.0, 0.0, args.turn_w), args.turn_s),
              ("stop2", (0.0, 0.0, 0.0), 1.0)]

    rclpy.init()
    node = rclpy.create_node("gait_check")
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    st = {"last": None, "buf": None, "t0": 0.0, "prev": None, "jumps": 0, "low": 0, "low_now": False,
          "count": True}

    def on_odom(msg):
        p = msg.pose.pose.position
        tw = msg.twist.twist
        row = (time.monotonic(), p.x, p.y, p.z, yaw_of(msg.pose.pose.orientation), tw.linear.x, tw.linear.y,
               tw.angular.z)
        if st["count"] and st["prev"] is not None and math.hypot(p.x - st["prev"][1], p.y - st["prev"][2]) > JUMP_M:
            st["jumps"] += 1
        low = p.z < LOW_Z
        if low and not st["low_now"] and st["count"]:
            st["low"] += 1
        st["low_now"] = low
        st["prev"] = row
        st["last"] = row
        if st["buf"] is not None:
            st["buf"].append((row[0] - st["t0"],) + row[1:])

    node.create_subscription(Odometry, f"/{args.robot}/odom", on_odom, qos_profile_sensor_data)
    pub = node.create_publisher(Twist, f"/{args.robot}/cmd_vel", 10)
    reset_pub = node.create_publisher(Empty, f"/{args.robot}/reset_pose", 10)

    t_wait = time.monotonic()
    while st["last"] is None:
        ex.spin_once(timeout_sec=0.1)
        if time.monotonic() - t_wait > args.wait:
            print(f"[gait] /{args.robot}/odom 이 오지 않습니다")
            rclpy.try_shutdown()
            return 2
    st["jumps"], st["low"] = 0, 0

    results = []
    period = 1.0 / 20.0
    for name, cmd, dur in phases:
        if name == "reset":
            if args.no_reset:
                continue
            st["count"] = False                 # 되돌릴 때의 순간 이동은 넘어짐이 아니다
            reset_pub.publish(Empty())
        elif not st["count"]:
            st["count"] = True
        st["buf"], st["t0"] = [], time.monotonic()
        print(f"[gait] {args.robot} {name} cmd={cmd} {dur:.0f}s", flush=True)
        t_next = st["t0"]
        while time.monotonic() - st["t0"] < dur:
            now = time.monotonic()
            if now >= t_next:
                m = Twist()
                m.linear.x, m.linear.y, m.angular.z = cmd
                pub.publish(m)
                t_next += period
            ex.spin_once(timeout_sec=min(0.01, max(0.0, t_next - time.monotonic())))
        results.append(summarize(name, cmd, st["buf"], args.skip if name in ("straight", "turn") else 0.0))
    pub.publish(Twist())

    res = {"label": args.label, "robot": args.robot, "time": time.strftime("%Y-%m-%d %H:%M:%S"),
           "falls_jump": st["jumps"], "low_z_events": st["low"], "phases": results}
    print(json.dumps(res, ensure_ascii=False, indent=1))
    if args.json:
        with open(args.json, "w", encoding="utf-8") as f:
            json.dump(res, f, ensure_ascii=False, indent=1)
    ex.remove_node(node)
    node.destroy_node()
    rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
