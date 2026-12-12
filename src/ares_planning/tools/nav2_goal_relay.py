#!/usr/bin/env python3
"""관제 웹 ↔ Nav2 연결 (로봇 하나, 네임스페이스 안에서 실행. launch/nav2_go2.launch.py 가 띄운다).

  goal_pose (PoseStamped)  → navigate 액션 (nav2_msgs/NavigateToPose)
  액션 진행 · 결과          → plan_status (String, TRANSIENT_LOCAL): ares_planning/plan_status.py 와 같은 값

도착 방향은 planner (NavFn) 도 goal checker 도 보지 않는다. Nav2 가 아직 준비 중이면 READY_WAIT 초까지 기다렸다 보낸다.
"""
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

_P = ComputePathToPose.Result
PLAN_ERRORS = {getattr(_P, k) for k in ("UNKNOWN", "INVALID_PLANNER", "TF_ERROR", "START_OUTSIDE_MAP", "GOAL_OUTSIDE_MAP",
                                        "START_OCCUPIED", "GOAL_OCCUPIED", "TIMEOUT", "NO_VALID_PATH") if hasattr(_P, k)}


READY_WAIT = 20.0         # [벽시계 s]


class GoalRelay(Node):
    def __init__(self):
        super().__init__("nav2_goal_relay")
        self.seq = 0
        self.status = self.create_publisher(String, "plan_status", QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        self.client = ActionClient(self, NavigateToPose, "navigate")
        self.create_subscription(PoseStamped, "goal_pose", self.on_goal, 10)
        self.get_logger().info("goal_pose → navigate 준비")

    def say(self, seq, text, why=""):
        if seq == self.seq:                     # 새 목표로 바뀐 뒤에 온 옛 결과는 버린다
            self.status.publish(String(data=text))
            self.get_logger().info(f"plan_status: {text} {why}")

    def on_goal(self, msg):
        self.seq += 1
        seq = self.seq
        self.say(seq, "PLANNING", f"({msg.pose.position.x:.2f}, {msg.pose.position.y:.2f})")
        if msg.header.frame_id not in ("", "map"):
            self.say(seq, "FAILED", f"frame 이 map 이 아님: {msg.header.frame_id}")
            return
        self.try_send(seq, msg.pose, time.monotonic() + READY_WAIT)

    def try_send(self, seq, pose, until):
        if seq != self.seq:
            return
        if not self.client.server_is_ready():
            if time.monotonic() > until:
                self.say(seq, "FAILED", f"{READY_WAIT:.0f}초 기다려도 Nav2 가 준비되지 않음")
                return
            timer = self.create_timer(0.5, lambda: (self.destroy_timer(timer), self.try_send(seq, pose, until)))
            return
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose = pose
        self.client.send_goal_async(goal).add_done_callback(lambda f: self.on_accept(seq, f.result()))

    def on_accept(self, seq, handle):
        if not handle.accepted:
            self.say(seq, "FAILED", "Nav2 가 목표를 거절함")
            return
        self.say(seq, "FOLLOWING")
        handle.get_result_async().add_done_callback(lambda f: self.on_result(seq, f.result()))

    def on_result(self, seq, res):
        if res.status == GoalStatus.STATUS_SUCCEEDED:
            self.say(seq, "ARRIVED")
        else:
            code = int(getattr(res.result, "error_code", 0))
            self.say(seq, "NO_PATH" if code in PLAN_ERRORS else "FAILED", f"error_code {code}")


def main():
    rclpy.init()
    node = GoalRelay()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
