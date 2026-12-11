"""ui_mock: 관제 웹 UI 테스트용 가짜 데이터 노드.

* /map (TRANSIENT_LOCAL) 병원 지도 발행 (ares_ui/hospital_map.py).
  rosbridge 가 ui_mock 보다 먼저 /map 을 VOLATILE 로 구독하면 한 번 발행한
  지도를 놓칠 수 있어 map_republish_sec(기본 5초)마다 다시 발행한다.
* /mission/start, /mission/stop 서비스 서버
* /robot1/goal_pose 구독: 1호기를 목표까지 직선 이동 (UI 확인용, 경로 계획 없음)
  follow_goal_pose:=false 면 구독하지 않는다. 실제 경로 계획 데모는
  ares_planning/launch/web_nav_demo.launch.py (ui_mock 없이 planner + follower + fake_go2) 를 쓴다.
* 고정 시나리오 (ares_ui/mock_scenario.py 상단 상수: 탐색 지점 3곳 등)
  - /robot1/odom, /robot2/odom: publish_rate(기본 20 Hz)
  - /robot1/plan, /robot2/plan, /robot1/trail, /victims, /mission/state: 2 Hz
  - /mission/state 는 바뀌는 즉시 한 번 더 발행
"""

from geometry_msgs.msg import Pose, PoseArray, PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger

from ares_ui.hospital_map import build_hospital_map
from ares_ui.map_geometry import quaternion_from_yaw, yaw_from_quaternion
from ares_ui.mock_scenario import DEFAULT_SPEED, MockScenario

TOPIC_DEFAULTS = {
    'map_topic': '/map',
    'robot1_odom_topic': '/robot1/odom',
    'robot2_odom_topic': '/robot2/odom',
    'robot1_plan_topic': '/robot1/plan',
    'robot2_plan_topic': '/robot2/plan',
    'robot1_trail_topic': '/robot1/trail',
    'victims_topic': '/victims',
    'mission_state_topic': '/mission/state',
    'start_service': '/mission/start',
    'stop_service': '/mission/stop',
    'robot1_goal_topic': '/robot1/goal_pose',
}
SLOW_RATE_HZ = 2.0


def _set_pose(pose, x, y, yaw=0.0):
    pose.position.x = float(x)
    pose.position.y = float(y)
    pose.position.z = 0.0
    qx, qy, qz, qw = quaternion_from_yaw(yaw)
    pose.orientation.x = qx
    pose.orientation.y = qy
    pose.orientation.z = qz
    pose.orientation.w = qw


class UiMockNode(Node):

    def __init__(self):
        super().__init__('ui_mock')
        names = {k: self.declare_parameter(k, v).value
                 for k, v in TOPIC_DEFAULTS.items()}
        speed = float(self.declare_parameter('speed', DEFAULT_SPEED).value)
        rate = float(self.declare_parameter('publish_rate', 20.0).value)
        self.frame_id = self.declare_parameter('frame_id', 'map').value
        republish = float(self.declare_parameter('map_republish_sec', 5.0).value)
        follow_goal = bool(self.declare_parameter('follow_goal_pose', True).value)

        self.scenario = MockScenario(speed=speed)
        self.dt = 1.0 / rate
        self.slow_every = max(1, int(round(rate / SLOW_RATE_HZ)))
        self.tick = 0
        self.last_state = None

        map_qos = QoSProfile(depth=1,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.map_pub = self.create_publisher(OccupancyGrid, names['map_topic'], map_qos)
        self.odom_pubs = {
            1: self.create_publisher(Odometry, names['robot1_odom_topic'], 10),
            2: self.create_publisher(Odometry, names['robot2_odom_topic'], 10),
        }
        self.plan_pubs = {
            1: self.create_publisher(Path, names['robot1_plan_topic'], 10),
            2: self.create_publisher(Path, names['robot2_plan_topic'], 10),
        }
        self.trail_pub = self.create_publisher(Path, names['robot1_trail_topic'], 10)
        self.victims_pub = self.create_publisher(PoseArray, names['victims_topic'], 10)
        self.state_pub = self.create_publisher(String, names['mission_state_topic'], 10)
        self.create_service(Trigger, names['start_service'], self._on_start)
        self.create_service(Trigger, names['stop_service'], self._on_stop)
        if follow_goal:
            self.create_subscription(PoseStamped, names['robot1_goal_topic'], self._on_goal, 10)
        else:
            self.get_logger().info('follow_goal_pose=false: goal_pose 로 1호기를 움직이지 않음')

        self.map_msg = self._build_map_msg()
        self._publish_map()
        if republish > 0.0:
            self.create_timer(republish, self._publish_map)
        self.create_timer(self.dt, self._on_tick)
        self.get_logger().info(
            f'ui_mock 준비 완료 (speed={speed} m/s, odom {rate:g} Hz). '
            f"출동: ros2 service call {names['start_service']} std_srvs/srv/Trigger")

    # ----- 서비스 ---------------------------------------------------------
    def _on_start(self, request, response):
        response.success, response.message = self.scenario.start()
        self.get_logger().info(f'start 요청 → {response.message}')
        self._publish_slow()
        return response

    def _on_stop(self, request, response):
        response.success, response.message = self.scenario.stop()
        self.get_logger().info(f'stop 요청 → {response.message}')
        self._publish_slow()
        return response

    def _on_goal(self, msg):
        frame = msg.header.frame_id
        if frame and frame != self.frame_id:
            self.get_logger().warn(
                f"목표 무시: frame_id '{frame}' (기대값 '{self.frame_id}')")
            return
        p, q = msg.pose.position, msg.pose.orientation
        ok, text = self.scenario.set_goal(
            p.x, p.y, yaw_from_quaternion(q.x, q.y, q.z, q.w))
        (self.get_logger().info if ok else self.get_logger().warn)(f'1호기 {text}')
        self._publish_slow()

    # ----- 발행 -----------------------------------------------------------
    def _build_map_msg(self):
        geom, grid = build_hospital_map()
        msg = OccupancyGrid()
        msg.header.frame_id = self.frame_id
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.info.map_load_time = msg.header.stamp
        msg.info.resolution = float(geom.resolution)
        msg.info.width = geom.width
        msg.info.height = geom.height
        _set_pose(msg.info.origin, geom.origin_x, geom.origin_y, geom.origin_yaw)
        msg.data = grid
        self.get_logger().info(
            f'/map 준비: {geom.width}x{geom.height}, {geom.resolution} m/칸')
        return msg

    def _publish_map(self):
        self.map_msg.header.stamp = self.get_clock().now().to_msg()
        self.map_pub.publish(self.map_msg)

    def _on_tick(self):
        self.scenario.step(self.dt)
        self.tick += 1
        stamp = self.get_clock().now().to_msg()
        for rid, mover in ((1, self.scenario.r1), (2, self.scenario.r2)):
            msg = Odometry()
            msg.header.stamp = stamp
            msg.header.frame_id = self.frame_id
            msg.child_frame_id = f'robot{rid}/base_link'
            _set_pose(msg.pose.pose, mover.x, mover.y, mover.yaw)
            msg.twist.twist.linear.x = float(mover.v)
            self.odom_pubs[rid].publish(msg)
        if self.scenario.state != self.last_state or self.tick % self.slow_every == 0:
            self._publish_slow()

    def _path(self, points, stamp):
        msg = Path()
        msg.header.stamp = stamp
        msg.header.frame_id = self.frame_id
        for x, y in points:
            ps = PoseStamped()
            ps.header = msg.header
            _set_pose(ps.pose, x, y)
            msg.poses.append(ps)
        return msg

    def _publish_slow(self):
        scn = self.scenario
        stamp = self.get_clock().now().to_msg()
        self.plan_pubs[1].publish(self._path(scn.r1.plan(), stamp))
        self.plan_pubs[2].publish(self._path(scn.r2.plan(), stamp))
        self.trail_pub.publish(self._path(scn.trail, stamp))
        victims = PoseArray()
        victims.header.stamp = stamp
        victims.header.frame_id = self.frame_id
        for x, y in scn.found:
            pose = Pose()
            _set_pose(pose, x, y)
            victims.poses.append(pose)
        self.victims_pub.publish(victims)
        self.state_pub.publish(String(data=scn.state))
        if scn.state != self.last_state:
            self.get_logger().info(f'임무 상태 → {scn.state}')
            self.last_state = scn.state


def main(args=None):
    rclpy.init(args=args)
    node = UiMockNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
