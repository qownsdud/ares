"""ROS 2 경로 추종 노드 (PC3에서 1호기용, PC4에서 2호기용으로 실행).

구독: plan (nav_msgs/Path)  ← 경로 계획(팀원3)이 보내는 경로, 지도 좌표
      odom (nav_msgs/Odometry) ← go2_bridge가 보내는 현재 위치
발행: cmd_vel (geometry_msgs/Twist) → go2_bridge
      trail (nav_msgs/Path)  → 1호기가 지나온 길 (2호기 경로 재사용용)
      follow_status (std_msgs/String) → IDLE | FOLLOWING | ROTATING | ARRIVED | FAILED

실행 예:
  ros2 run ares_control path_follower --ros-args -r __ns:=/robot1
"""
import math

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String

from ares_control.pure_pursuit import FollowerParams, PurePursuit


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class PathFollowerNode(Node):
    def __init__(self):
        super().__init__("path_follower")
        d = FollowerParams()
        for name, default in [("lookahead", d.lookahead), ("max_vx", d.max_vx), ("min_vx", d.min_vx),
                              ("max_wz", d.max_wz), ("rotate_in_place_deg", d.rotate_in_place_deg),
                              ("k_rotate", d.k_rotate), ("goal_tolerance", d.goal_tolerance),
                              ("slowdown_dist", d.slowdown_dist)]:
            self.declare_parameter(name, default)
        self.declare_parameter("control_rate", 20.0)
        self.declare_parameter("odom_timeout", 0.5)       # odom이 끊기면 정지
        self.declare_parameter("stuck_timeout", 10.0)     # 이 시간 동안 못 가까워지면 FAILED
        self.declare_parameter("trail_spacing", 0.2)      # 지나온 길 기록 간격 [m]

        self.follower = PurePursuit(FollowerParams(**{
            k: self.get_parameter(k).value for k in FollowerParams.__dataclass_fields__}))

        self.pose = None            # (x, y, yaw)
        self.last_odom_time = None
        self.active = False
        self.best_dist = float("inf")
        self.best_dist_time = None
        self.trail = Path()
        self.trail.header.frame_id = "map"

        self.cmd_pub = self.create_publisher(Twist, "cmd_vel", 10)
        self.trail_pub = self.create_publisher(Path, "trail", 10)
        self.status_pub = self.create_publisher(String, "follow_status", 10)
        self.create_subscription(Path, "plan", self.on_plan, 10)
        self.create_subscription(Odometry, "odom", self.on_odom, qos_profile_sensor_data)
        self.create_timer(1.0 / self.get_parameter("control_rate").value, self.on_timer)
        self.create_timer(1.0, lambda: self.trail_pub.publish(self.trail))
        self.status = "IDLE"
        self.get_logger().info("path_follower 준비 완료: plan을 기다리는 중")

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_plan(self, msg: Path):
        pts = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        self.follower.set_path(pts)
        self.active = len(pts) > 0
        self.best_dist, self.best_dist_time = float("inf"), self.now_s()
        self.get_logger().info(f"새 경로: 점 {len(pts)}개")
        # 새 경로를 받자마자 한 번 알린다 (planner 가 이전 경로의 늦은 ARRIVED 와 구분하는 기준)
        self.status = "FOLLOWING" if self.active else "IDLE"
        self.status_pub.publish(String(data=self.status))
        if not self.active:
            self.cmd_pub.publish(Twist())   # 빈 경로 = 추종 중지: 바로 정지 명령

    def on_odom(self, msg: Odometry):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.pose = (p.x, p.y, yaw_from_quat(q))
        self.last_odom_time = self.now_s()
        # 지나온 길 기록 (일정 간격마다)
        last = self.trail.poses[-1].pose.position if self.trail.poses else None
        if last is None or math.hypot(p.x - last.x, p.y - last.y) >= self.get_parameter("trail_spacing").value:
            ps = PoseStamped()
            ps.header = msg.header
            ps.header.frame_id = "map"
            ps.pose = msg.pose.pose
            self.trail.poses.append(ps)
            self.trail.header.stamp = msg.header.stamp

    def publish(self, vx, wz, status):
        t = Twist()
        t.linear.x, t.angular.z = float(vx), float(wz)
        self.cmd_pub.publish(t)
        if status != self.status:
            self.get_logger().info(f"상태: {self.status} → {status}")
            self.status = status
        self.status_pub.publish(String(data=status))

    def on_timer(self):
        now = self.now_s()
        if not self.active:
            return
        if self.pose is None or now - self.last_odom_time > self.get_parameter("odom_timeout").value:
            self.publish(0.0, 0.0, "FOLLOWING")       # 위치를 모르면 멈춰서 기다린다
            return

        r = self.follower.compute(*self.pose)
        if r.status == "ARRIVED":
            self.active = False
            self.publish(0.0, 0.0, "ARRIVED")
            return

        # 진전이 없으면 실패 (잔해에 막힘 등) → 관제가 다음 지점으로 넘어가게
        if r.dist_to_goal < self.best_dist - 0.1:
            self.best_dist, self.best_dist_time = r.dist_to_goal, now
        elif now - self.best_dist_time > self.get_parameter("stuck_timeout").value:
            self.active = False
            self.publish(0.0, 0.0, "FAILED")
            return

        self.publish(r.vx, r.wz, r.status)


def main():
    rclpy.init()
    node = PathFollowerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_pub.publish(Twist())   # 종료할 때 정지 명령
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
