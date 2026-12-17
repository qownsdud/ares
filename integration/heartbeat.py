#!/usr/bin/env python3
"""노트북 두 대로 나눠 돌릴 때 (--pc pc_a / pc_b) PC 마다 하나. 이 PC 가 살아 있다고 알리고 상대 PC 를 지켜본다.

    heartbeat.py --name pc_a --peer pc_b [--peer-timeout 1.5]
냄:   /ares/heartbeat/<name> (String, JSON {name, host, seq, wall}) 2 Hz, 벽시계 (시뮬 시각이 멈춰도 낸다)
받음: /ares/heartbeat/<peer> → 끊기면 / 다시 오면 로그 한 줄. robot1 을 세우는 일은 mission_bridge.py --peer 가 한다
"""
import argparse, json, socket, time
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from std_msgs.msg import String

ap = argparse.ArgumentParser(); ap.add_argument("--name", required=True); ap.add_argument("--peer", required=True)
ap.add_argument("--peer-timeout", type=float, default=1.5); A, ros = ap.parse_known_args()


class Heartbeat(Node):
    def __init__(self):
        super().__init__(f"heartbeat_{A.name}")
        self.pub = self.create_publisher(String, f"/ares/heartbeat/{A.name}", 5)
        self.create_subscription(String, f"/ares/heartbeat/{A.peer}", self.on_peer, 5)
        self.seq, self.last, self.alive = 0, None, None
        self.create_timer(0.5, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(f"{A.name}: 상대 {A.peer} 를 지켜본다 (끊김 기준 {A.peer_timeout} s)")

    def on_peer(self, _m):
        self.last = time.monotonic()

    def tick(self):
        self.seq += 1
        self.pub.publish(String(data=json.dumps({"name": A.name, "host": socket.gethostname(), "seq": self.seq, "wall": time.time()})))
        alive = self.last is not None and time.monotonic()-self.last < A.peer_timeout
        if alive != self.alive:
            if alive:
                self.get_logger().info(f"상대 {A.peer} 연결됨")
            elif self.alive is not None:
                self.get_logger().error(f"상대 {A.peer} heartbeat 가 {A.peer_timeout} s 넘게 없음: 상대 PC 가 꺼졌거나 네트워크가 끊겼다")
            self.alive = alive


def main():
    rclpy.init(args=ros); n = Heartbeat()
    try: rclpy.spin(n)
    except KeyboardInterrupt: pass
    finally: n.destroy_node(); rclpy.ok() and rclpy.shutdown()


if __name__ == "__main__":
    main()
