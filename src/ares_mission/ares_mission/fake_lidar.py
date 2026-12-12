"""가짜 2D LiDAR (데모용, Isaac LiDAR 대역).

'실제 세계' 지도(world_yaml)를 로봇 위치에서 광선으로 훑어 sensor_msgs/LaserScan 을 낸다.
world_yaml 에는 /map 에 없는 잔해가 있으므로, 경로 계획기는 로봇이 가까이 가야 그것을 알게 된다.

    구독  odom (nav_msgs/Odometry, 네임스페이스 안. map 좌표로 취급: 데모의 map→odom TF 는 항등)
    발행  scan (sensor_msgs/LaserScan, frame_id = frame_id 파라미터, 기본 10 Hz)

실행 예:
  ros2 run ares_mission fake_lidar --ros-args -r __ns:=/robot1 -p world_yaml:=/경로/world.yaml
"""
import math
import os

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from ares_mission.lidar_sim import ray_circle, scan
from ares_planning.grid_map import GridMap


class FakeLidar(Node):

    def __init__(self):
        super().__init__('fake_lidar')
        d = self.declare_parameter
        d('world_yaml', '')
        d('frame_id', 'base_link')
        d('num_beams', 360)
        d('range_max', 8.0)
        d('rate', 10.0)
        d('other_odoms', [''])          # 다른 로봇 odom 토픽들: 그 로봇도 LiDAR 에 보인다 (실제 LiDAR 처럼)
        d('other_radius', 0.3)          # 다른 로봇을 이 반지름 [m] 원기둥으로 본다
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        path = os.path.expanduser(g('world_yaml'))
        if not path or not os.path.isfile(path):
            raise RuntimeError(f'world_yaml 파일이 없습니다: {path!r}')
        world = GridMap.load(path)
        self.cells, self.res, self.origin = world.cells, world.resolution, world.origin
        self.frame_id = g('frame_id')
        self.num_beams = int(g('num_beams'))
        self.range_max = float(g('range_max'))
        self.pose = None
        self.pose_stamp = None
        self.other_radius = float(g('other_radius'))
        self.others = {}
        for topic in [t for t in g('other_odoms') if t]:
            self.create_subscription(Odometry, topic, lambda m, t=topic: self.on_other(t, m),
                                     qos_profile_sensor_data)
        self.pub = self.create_publisher(LaserScan, 'scan', qos_profile_sensor_data)
        self.create_subscription(Odometry, 'odom', self.on_odom, qos_profile_sensor_data)
        self.create_timer(1.0 / float(g('rate')), self.on_timer)
        self.get_logger().info(f'가짜 LiDAR: 세계 지도 {path}, 광선 {self.num_beams}개, '
                               f'최대 {self.range_max} m, frame {self.frame_id}')

    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.pose = (p.x, p.y, yaw)
        self.pose_stamp = msg.header.stamp

    def on_other(self, topic, msg):
        p = msg.pose.pose.position
        self.others[topic] = (p.x, p.y)

    def on_timer(self):
        if self.pose is None:
            return
        angles, ranges = scan(self.cells, self.res, self.origin, *self.pose,
                              num_beams=self.num_beams, range_max=self.range_max)
        for cx, cy in self.others.values():
            ranges = np.minimum(ranges, ray_circle(*self.pose, angles, cx, cy, self.other_radius))
        msg = LaserScan()
        # 광선을 쏜 위치(odom)의 시각을 붙인다. '지금' 시각을 붙이면 costmap 이 그 사이 움직인
        # 위치로 점을 옮겨 벽이 몇 cm 두꺼워 보이고, 문 가장자리가 새 장애물로 잡혀 재계획이 잦아진다.
        msg.header.stamp = self.pose_stamp
        msg.header.frame_id = self.frame_id
        msg.angle_min = float(angles[0])
        msg.angle_max = float(angles[-1])
        msg.angle_increment = float(angles[1] - angles[0])
        msg.range_min = 0.05
        msg.range_max = self.range_max
        msg.ranges = [float(r) for r in ranges]
        if self.context.ok():           # 종료 중(Ctrl+C) 이면 내보내지 않는다
            self.pub.publish(msg)


def main():
    rclpy.init()
    node = FakeLidar()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
