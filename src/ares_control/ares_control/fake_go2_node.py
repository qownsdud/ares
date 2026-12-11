"""가짜 Go2 노드: cmd_vel → unicycle 적분 → odom + TF (Isaac · 실제 로봇 없이 경로 추종 확인용).

구독: cmd_vel (geometry_msgs/Twist)
발행: odom (nav_msgs/Odometry, frame odom → base_link, 기본 50 Hz)
      /tf  odom → base_link
서비스: reset (std_srvs/Trigger) — 시작 위치(start_x/y/yaw)로 순간 이동, 속도 0 (테스트 초기화용)
모델은 ares_control/fake_go2.py (tools/sim_follow.py 와 같은 1차 지연, tau 0.3 s).
cmd_vel 이 cmd_timeout(0.5 s) 넘게 오지 않으면 정지한다.

실행 예:
  ros2 run ares_control fake_go2 --ros-args -r __ns:=/robot1 -p start_x:=-4.8 -p start_y:=4.0
"""
import math

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster

from ares_control.fake_go2 import FakeGo2, FakeGo2Params


class FakeGo2Node(Node):
    def __init__(self):
        super().__init__("fake_go2")
        self.declare_parameter("start_x", -4.8)      # 병원 지도 중앙 복도
        self.declare_parameter("start_y", 4.0)
        self.declare_parameter("start_yaw", 0.0)
        self.declare_parameter("tau", FakeGo2Params.tau)
        self.declare_parameter("cmd_timeout", FakeGo2Params.cmd_timeout)
        self.declare_parameter("rate", 50.0)          # 적분 · odom 발행 주기 [Hz]
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("publish_tf", True)

        g = self.get_parameter
        self.robot = FakeGo2(g("start_x").value, g("start_y").value, g("start_yaw").value,
                             FakeGo2Params(tau=g("tau").value, cmd_timeout=g("cmd_timeout").value))
        self.odom_frame = g("odom_frame").value
        self.base_frame = g("base_frame").value
        self.tf = TransformBroadcaster(self) if g("publish_tf").value else None

        self.odom_pub = self.create_publisher(Odometry, "odom", 10)
        self.create_subscription(Twist, "cmd_vel", self.on_cmd, 10)
        self.create_service(Trigger, "reset", self.on_reset)
        self.last_t = self.now_s()
        self.was_active = False
        self.create_timer(1.0 / g("rate").value, self.on_timer)
        self.get_logger().info(
            f"fake_go2 시작: ({self.robot.x:.2f}, {self.robot.y:.2f}, "
            f"{math.degrees(self.robot.yaw):.0f}°), tau {self.robot.p.tau} s")

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_reset(self, _req, res):
        g = self.get_parameter
        self.robot = FakeGo2(g("start_x").value, g("start_y").value, g("start_yaw").value, self.robot.p)
        self.was_active = False
        self.publish(self.robot.x, self.robot.y, self.robot.yaw)
        self.get_logger().info(f"reset: 시작 위치 ({self.robot.x:.2f}, {self.robot.y:.2f}) 로 이동")
        res.success, res.message = True, "시작 위치로 이동"
        return res

    def on_cmd(self, msg: Twist):
        self.robot.set_cmd(self.now_s(), msg.linear.x, msg.linear.y, msg.angular.z)

    def on_timer(self):
        t = self.now_s()
        dt, self.last_t = t - self.last_t, t
        active = self.robot.cmd_active(t)
        if self.was_active and not active:
            self.get_logger().info(f"cmd_vel {self.robot.p.cmd_timeout} s 이상 없음: 정지")
        self.was_active = active
        x, y, yaw = self.robot.step(t, min(dt, 0.2))   # 멈췄다 깨어나도 크게 튀지 않게
        self.publish(x, y, yaw)

    def publish(self, x, y, yaw):
        stamp = self.get_clock().now().to_msg()
        qz, qw = math.sin(yaw / 2.0), math.cos(yaw / 2.0)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x, odom.pose.pose.position.y = x, y
        odom.pose.pose.orientation.z, odom.pose.pose.orientation.w = qz, qw
        odom.twist.twist.linear.x = self.robot.vx
        odom.twist.twist.linear.y = self.robot.vy
        odom.twist.twist.angular.z = self.robot.wz
        self.odom_pub.publish(odom)

        if self.tf is not None:
            tf = TransformStamped()
            tf.header.stamp = stamp
            tf.header.frame_id = self.odom_frame
            tf.child_frame_id = self.base_frame
            tf.transform.translation.x, tf.transform.translation.y = x, y
            tf.transform.rotation.z, tf.transform.rotation.w = qz, qw
            self.tf.sendTransform(tf)


def main(args=None):
    rclpy.init(args=args)
    node = FakeGo2Node()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
