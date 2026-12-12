#!/usr/bin/env python3
"""관제 없이 탐색만 시험: /robot1/navigate 에 탐색 목표 (-50 → -51) 를 보낸다. explore_goal.py [최대초] [멈췄다 재개할 시각 초]"""
import sys, time, rclpy
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
rclpy.init(); n = rclpy.create_node("explore_goal"); c = ActionClient(n, NavigateToPose, "/robot1/navigate"); c.wait_for_server(); T = float(sys.argv[1]) if len(sys.argv) > 1 else 300; hold = float(sys.argv[2]) if len(sys.argv) > 2 else 0; t0 = time.time()
def go(x):
    g = NavigateToPose.Goal(); g.pose.header.frame_id = "map"; g.pose.pose.position.x = x; g.pose.pose.position.y = x; f = c.send_goal_async(g); rclpy.spin_until_future_complete(n, f); return f.result()
def wait(h, until):
    r = h.get_result_async()
    while not r.done() and time.time() - t0 < until: rclpy.spin_once(n, timeout_sec=0.1)
    print(f"{time.time()-t0:.0f}s", "결과", r.result().status if r.done() else "시간", flush=True); return r.done()
wait(go(-50.0), T); h = go(-51.0)
if hold and not wait(h, hold): h.cancel_goal_async(); rclpy.spin_once(n, timeout_sec=1); print("멈춤", flush=True); e = time.time(); [rclpy.spin_once(n, timeout_sec=0.1) for _ in iter(lambda: time.time() - e < 12, False)]; print("재개", flush=True); h = go(-51.0)
if not wait(h, T): h.cancel_goal_async(); rclpy.spin_once(n, timeout_sec=1)
