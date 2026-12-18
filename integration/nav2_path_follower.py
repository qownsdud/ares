#!/usr/bin/env python3
"""Use Nav2 FollowPath/BackUp/Wait/Spin; this node never publishes cmd_vel.

A small adapter retains the existing exploration policy states. FollowPath
updates use Nav2 preemption, not cancel/restart, so the progress checker is not
reset on every replanning cycle. All old requests remain tracked for hand-off.
"""
import json
import math
import time

import rclpy
from nav2_msgs.action import BackUp, FollowPath, Spin, Wait
from nav_msgs.msg import Path
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Bool, String

from integration_common import latched_qos
from nav2_runtime import ActionPool, Gate, worker_status


class Nav2PathFollower(Node):
    def __init__(self):
        super().__init__("nav2_path_follower")
        defaults = {"backup_distance": 0.30, "backup_speed": 0.15,
                    "backup_time_allowance": 5.0, "recovery_wait": 0.5,
                    "scan_yaw": 0.60, "scan_time_allowance": 1.1,
                    "max_recoveries_per_goal": 1, "cancel_timeout": 5.0}
        self.params = {k: self.declare_parameter(k, v).value for k, v in defaults.items()}
        self.pool = ActionPool()
        self.gate = None
        self.inputs = (False, -float("inf"))
        self.state = "SCAN"
        self.path = None
        self.path_stamp = self.state_stamp = self.sent_stamp = 0
        self.epoch_started = 0
        self.current = None
        self.phase = None
        self.scan_phase = None
        self.recovery = None
        self.recovery_count = 0
        self.last_target = None
        self.min_path_stamp = 0
        self.follow = ActionClient(self, FollowPath, "/robot1/follow_path")
        self.backup = ActionClient(self, BackUp, "/robot1/backup")
        self.wait = ActionClient(self, Wait, "/robot1/wait")
        self.spin_client = ActionClient(self, Spin, "/robot1/spin")
        self.report = self.create_publisher(String, "/robot1/explore_follower_status", 5)
        self.replan = self.create_publisher(String, "/planner/replan_request", 5)
        self.create_subscription(String, "/robot1/explore_gate", self.on_gate, latched_qos())
        self.create_subscription(String, "/robot1/explore_state", self.on_state, latched_qos())
        self.create_subscription(Path, "/explorer_path", self.on_path, latched_qos())
        self.create_subscription(Bool, "/robot1/nav2_inputs_ready",
                                 lambda m: setattr(self, "inputs", (m.data, time.monotonic())), 5)
        self.create_timer(0.05, self.tick)

    def on_gate(self, msg):
        try:
            gate = Gate.decode(msg.data)
        except (ValueError, TypeError):
            self.pool.fault = "invalid exploration gate"
            self.pool.cancel_all()
            return
        if self.gate and self.gate.session == gate.session and gate.epoch <= self.gate.epoch:
            return
        self.pool.cancel_all()
        self.gate = gate
        self.state, self.path = "SCAN", None
        self.current = self.phase = self.scan_phase = self.recovery = None
        self.path_stamp = self.state_stamp = self.sent_stamp = 0
        self.epoch_started = self.get_clock().now().nanoseconds
        self.min_path_stamp = self.epoch_started
        self.recovery_count, self.last_target = 0, None
        self.publish_status()

    def on_state(self, msg):
        try:
            state = json.loads(msg.data)
            if (self.gate and self.gate.enabled and state["session"] == self.gate.session
                    and state["epoch"] == self.gate.epoch):
                self.state = str(state["state"])
                self.state_stamp = int(state["path_stamp"])
        except (ValueError, TypeError, KeyError):
            self.get_logger().warning("Invalid explorer state", throttle_duration_sec=5.0)

    def on_path(self, msg):
        stamp = msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        if (self.gate and self.gate.enabled and msg.header.frame_id == "map"
                and stamp > self.epoch_started and stamp >= self.path_stamp):
            if any(not math.isfinite(v) for p in msg.poses for v in
                   (p.pose.position.x, p.pose.position.y, p.pose.orientation.w)):
                return
            self.path, self.path_stamp = msg, stamp

    def publish_status(self):
        moving = bool(self.current and not self.current.done and self.current.accepted
                      and self.phase in ("follow", "backup", "spin"))
        self.report.publish(String(data=worker_status(
            self.gate, idle=self.pool.idle, healthy=not bool(self.pool.fault) and (not self.gate or not self.gate.enabled or self.inputs_ok()), moving=moving)))

    def send(self, client, goal, phase, tag):
        if not client.server_is_ready():
            return False
        self.current = self.pool.send(client, goal, tag)
        self.phase = phase
        return True

    def request_replan(self, blacklist=False):
        self.replan.publish(String(data="blacklist" if blacklist else "replan"))
        self.min_path_stamp = max(self.path_stamp, self.get_clock().now().nanoseconds)
        self.recovery = None
        self.current = self.phase = None

    def handle_events(self):
        for event in self.pool.take_events():
            if self.current is None or event.number != self.current.number:
                continue  # terminal result from a superseded path/old epoch
            phase = self.phase
            self.current, self.phase = None, None
            if event.cancel_requested or not self.gate or not self.gate.enabled:
                continue
            succeeded = event.status == 4 and getattr(event.result, "error_code", 0) == 0
            if phase == "follow" and not succeeded:
                self.pool.cancel_all()
                if self.recovery_count >= self.params["max_recoveries_per_goal"]:
                    self.request_replan(blacklist=True)
                else:
                    self.recovery_count += 1
                    self.recovery = "backup"
            elif phase == "backup":
                self.recovery = "wait" if succeeded else "blacklist"
            elif phase == "wait":
                self.request_replan()
            # Successful FollowPath waits for the policy's next target/path.
            # Spin completion waits for the next DEAD_END phase.

    def inputs_ok(self):
        return self.inputs[0] and time.monotonic()-self.inputs[1] < 1.0

    def tick(self):
        self.pool.check_timeouts(cancel_timeout=float(self.params["cancel_timeout"]))
        self.handle_events()
        self.publish_status()
        if self.pool.fault or self.gate is None or not self.gate.enabled:
            self.pool.cancel_all()
            return
        if not self.inputs_ok():
            self.pool.cancel_all()
            self.current = self.phase = self.recovery = None
            self.min_path_stamp = self.get_clock().now().nanoseconds
            return
        # Old canceled requests must terminate before this epoch can move.
        if any(t.cancel_requested for t in self.pool.tickets.values()):
            return
        if self.recovery:
            self.run_recovery()
            return
        if self.state.startswith("DEAD_END_"):
            self.run_scan()
            return
        if self.state != "ACTIVE":
            self.pool.cancel_all()
            self.current = self.phase = None
            self.scan_phase = None
            return
        if self.phase not in (None, "follow"):
            self.pool.cancel_all()
            self.current = self.phase = None
            return
        self.scan_phase = None
        if (self.path is None or self.path_stamp != self.state_stamp
                or self.path_stamp <= max(self.sent_stamp, self.min_path_stamp)):
            return
        if not self.path.poses:
            self.pool.cancel_all()
            return
        # Avoid flooding the action server while an acceptance response is pending.
        if any(t.handle is None for t in self.pool.tickets.values()):
            return
        if len(self.pool.tickets) >= 3:
            self.pool.fault = "FollowPath preemption did not terminate previous goals"
            self.pool.cancel_all()
            return
        end = self.path.poses[-1].pose.position
        target = (end.x, end.y)
        if self.last_target is None or math.dist(target, self.last_target) > 0.5:
            self.recovery_count, self.last_target = 0, target
        goal = FollowPath.Goal()
        goal.path = self.path
        goal.controller_id, goal.goal_checker_id, goal.progress_checker_id = "FollowPath", "goal_checker", "progress_checker"
        if self.send(self.follow, goal, "follow", (self.gate.key, self.path_stamp)):
            self.sent_stamp = self.path_stamp

    def run_scan(self):
        if self.scan_phase == self.state:
            return
        if not self.pool.idle:
            self.pool.cancel_all()
            self.current = self.phase = None
            return
        goal = Spin.Goal()
        goal.target_yaw = float(self.params["scan_yaw"])*(1 if self.state == "DEAD_END_LEFT" else -1)
        goal.time_allowance = Duration(seconds=float(self.params["scan_time_allowance"])).to_msg()
        if self.send(self.spin_client, goal, "spin", (self.gate.key, self.state)):
            self.scan_phase = self.state

    def run_recovery(self):
        if not self.pool.idle:
            return
        if self.recovery == "blacklist":
            self.request_replan(blacklist=True)
        elif self.recovery == "backup":
            goal = BackUp.Goal()
            goal.target.x = float(self.params["backup_distance"])
            goal.speed = float(self.params["backup_speed"])
            goal.time_allowance = Duration(seconds=float(self.params["backup_time_allowance"])).to_msg()
            # Nav2 BackUp keeps its costmap/footprint collision checks enabled.
            if self.send(self.backup, goal, "backup", (self.gate.key, "backup")):
                self.recovery = "running"
        elif self.recovery == "wait":
            goal = Wait.Goal()
            goal.time = Duration(seconds=float(self.params["recovery_wait"])).to_msg()
            if self.send(self.wait, goal, "wait", (self.gate.key, "wait")):
                self.recovery = "running"


def main():
    rclpy.init()
    node = Nav2PathFollower()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.pool.cancel_all()
        # Best-effort bounded drain during graceful shutdown. The bridge's
        # heartbeat gate closes independently if this process disappears.
        deadline = time.monotonic()+2.0
        while rclpy.ok() and not node.pool.idle and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
