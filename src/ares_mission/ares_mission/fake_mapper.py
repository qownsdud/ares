"""가짜 매퍼 (데모용, 통합 실행 매퍼 대역): 로봇들이 움직이며 LiDAR 로 본 만큼 지도를 채워 /map 으로 낸다.

처음 지도는 전부 '모름'(-1) 이다. 스캔마다 LiDAR 로 '보인 영역' (로봇에서 각 방향 광선이 닿은 거리 안쪽,
부채꼴을 빈틈없이) 을 구해, 그 칸들에 미리 아는 지도(prior_map_topic, 예: /hospital/map) 의 값을 그대로 옮긴다.
그래서 지나간 곳은 공식 지도와 똑같은 모양 (벽 · 가구 = 벽, 나머지 = 빈칸) 으로 드러난다.
LiDAR 가 맞힌 점은 언제나 벽으로 찍는다 (공식 지도에 없는 잔해를 world 로 넣어 시험할 때).
mode:=raycast 면 예전처럼 광선이 지나간 칸 = 빈칸, 멈춘 칸 = 벽 만 쓴다 (미리 아는 지도 없이).
지도의 크기 · 해상도 · 원점은 미리 아는 지도와 똑같이 맞춘다.
그래서 웹 [매퍼 지도] 는 매핑 과정을, [공식 병원] 은 완성된 지도를 같은 좌표로 보여 준다.
경로 계획 · 관제는 계속 미리 아는 지도를 쓴다 (모르는 칸으로는 경로가 안 나오므로).

    구독  prior_map_topic (nav_msgs/OccupancyGrid, TRANSIENT_LOCAL)  지도 크기 · 원점
          /<robot>/odom (nav_msgs/Odometry)  로봇 위치 (map 좌표로 취급: 데모의 map→odom TF 는 항등)
          /<robot>/scan (sensor_msgs/LaserScan)  fake_lidar 또는 Isaac LiDAR
    발행  map_topic (기본 /map, nav_msgs/OccupancyGrid, TRANSIENT_LOCAL, publish_rate Hz)
    서비스 /mapper/reset (std_srvs/Trigger)  지도를 다시 '모름' 으로 (mission_fsm 출동 · 초기화 때 부른다)
"""
import array
import math

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Trigger

UNKNOWN, FREE, OCCUPIED = -1, 0, 100


class MapperGrid:
    """OccupancyGrid 순서 (row 0 = 맨 아래, origin.y 쪽) 의 격자에 스캔을 누적한다. origin 회전은 없다고 본다."""

    def __init__(self, width, height, resolution, origin_x, origin_y, prior=None):
        """prior: 미리 아는 지도 (height, width) int8 배열, OccupancyGrid 순서. 주면 reveal 을 쓸 수 있다."""
        self.width, self.height = int(width), int(height)
        self.res = float(resolution)
        self.ox, self.oy = float(origin_x), float(origin_y)
        self.data = np.full((self.height, self.width), UNKNOWN, dtype=np.int8)
        self.prior = None if prior is None else np.asarray(prior, dtype=np.int8).reshape(self.height, self.width)

    def reset(self):
        self.data.fill(UNKNOWN)

    def _cells(self, xs, ys):
        cols = np.floor((xs - self.ox) / self.res).astype(np.int64)
        rows = np.floor((ys - self.oy) / self.res).astype(np.int64)
        ok = (cols >= 0) & (cols < self.width) & (rows >= 0) & (rows < self.height)
        return rows[ok], cols[ok]

    def _mark_free(self, rows, cols):
        """모르는 칸만 빈칸으로 (한 번 벽으로 본 칸은 그대로: 정적인 세계, 상대 로봇은 LiDAR 에 안 보임)"""
        sel = self.data[rows, cols] == UNKNOWN
        self.data[rows[sel], cols[sel]] = FREE

    def integrate(self, x, y, yaw, angles, ranges, range_max):
        """로봇 (x, y, yaw) 에서 쏜 광선들 (angles: 로봇 기준 [rad], ranges [m], inf = 못 맞힘)."""
        angles = np.asarray(angles, dtype=float)
        ranges = np.asarray(ranges, dtype=float)
        hit = np.isfinite(ranges) & (ranges < range_max)
        reach = np.where(hit, ranges, range_max)
        a = yaw + angles
        step = self.res * 0.5
        ts = np.arange(0.0, range_max, step)                       # (S,)
        inside = ts[None, :] < (reach[:, None] - step)             # 벽 칸 바로 앞까지만 빈칸
        xs = x + np.cos(a)[:, None] * ts[None, :]
        ys = y + np.sin(a)[:, None] * ts[None, :]
        self._mark_free(*self._cells(xs[inside], ys[inside]))
        hx = x + np.cos(a[hit]) * ranges[hit]
        hy = y + np.sin(a[hit]) * ranges[hit]
        rows, cols = self._cells(hx, hy)
        self.data[rows, cols] = OCCUPIED

    def reveal(self, x, y, yaw, angle_min, angle_increment, ranges, range_max, margin=None):
        """LiDAR 로 보인 영역의 칸에 미리 아는 지도 값을 옮긴다 (빈틈 없이).

        로봇 둘레 range_max 안의 칸마다 방향 · 거리를 구하고, 그 방향 광선의 거리 (못 맞혔으면 range_max)
        + margin 안쪽이면 보인 칸이다. margin 은 광선이 멈춘 벽 칸 자체도 드러나게 하는 여유 (기본 2 칸).
        """
        if self.prior is None:
            raise ValueError('reveal 에는 prior 지도가 필요합니다')
        ranges = np.asarray(ranges, dtype=float)
        n = len(ranges)
        if n == 0:
            return
        margin = 2.0 * self.res if margin is None else margin
        reach = np.where(np.isfinite(ranges) & (ranges < range_max), ranges + margin, range_max)
        k = int(math.ceil(range_max / self.res)) + 1
        c0 = int(math.floor((x - self.ox) / self.res))
        r0 = int(math.floor((y - self.oy) / self.res))
        rlo, rhi = max(0, r0 - k), min(self.height, r0 + k + 1)
        clo, chi = max(0, c0 - k), min(self.width, c0 + k + 1)
        if rlo >= rhi or clo >= chi:
            return
        cy = self.oy + (np.arange(rlo, rhi) + 0.5) * self.res          # 칸 중심
        cx = self.ox + (np.arange(clo, chi) + 0.5) * self.res
        dx = cx[None, :] - x
        dy = cy[:, None] - y
        dist = np.hypot(dx, dy)
        rel = np.mod(np.arctan2(dy, dx) - yaw - angle_min, 2 * math.pi)  # angle_min 기준 [0, 2π)
        idx = np.rint(rel / angle_increment).astype(np.int64)
        idx = np.where(idx == int(round(2 * math.pi / angle_increment)), 0, idx)   # 한 바퀴 = 0 번 광선
        inside = idx < n                                                  # 시야각 밖 방향은 못 봄
        seen = inside & (dist <= reach[np.minimum(idx, n - 1)])
        win = self.data[rlo:rhi, clo:chi]
        win[seen] = self.prior[rlo:rhi, clo:chi][seen]
        hit = np.isfinite(ranges) & (ranges < range_max)                  # 맞힌 점은 언제나 벽
        if hit.any():
            a = yaw + angle_min + angle_increment * np.nonzero(hit)[0]
            rows, cols = self._cells(x + np.cos(a) * ranges[hit], y + np.sin(a) * ranges[hit])
            self.data[rows, cols] = OCCUPIED

    def mark_footprint(self, x, y, radius=0.35):
        """로봇이 서 있는 자리는 빈칸 (LiDAR 가 자기 발밑은 못 본다)"""
        n = int(math.ceil(radius / self.res))
        g = np.arange(-n, n + 1) * self.res
        gx, gy = np.meshgrid(g, g)
        m = gx ** 2 + gy ** 2 <= radius ** 2
        self._mark_free(*self._cells(x + gx[m], y + gy[m]))

    def counts(self):
        return (int((self.data == FREE).sum()), int((self.data == OCCUPIED).sum()),
                int((self.data == UNKNOWN).sum()))


class FakeMapper(Node):

    def __init__(self):
        super().__init__('fake_mapper')
        d = self.declare_parameter
        d('prior_map_topic', '/hospital/map')
        d('map_topic', '/map')
        d('robots', ['robot1', 'robot2'])
        d('publish_rate', 1.0)
        d('scan_period', 0.2)            # 로봇마다 스캔을 이 간격 [s] 보다 자주 넣지 않는다 (CPU)
        d('mode', 'reveal')              # reveal: 보인 곳에 미리 아는 지도를 드러냄 · raycast: 광선 끝점만
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.scan_period = float(g('scan_period'))
        self.mode = g('mode')
        if self.mode not in ('reveal', 'raycast'):
            raise ValueError(f'mode 는 reveal 또는 raycast: {self.mode}')
        self.grid = None
        self.prior_info = None
        self.pose = {}
        self.last_scan = {}
        self.dirty = False

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(OccupancyGrid, g('map_topic'), latched)
        self.create_subscription(OccupancyGrid, g('prior_map_topic'), self.on_prior, latched)
        for r in [r for r in g('robots') if r]:
            self.create_subscription(Odometry, f'/{r}/odom', lambda m, r=r: self.on_odom(r, m),
                                     qos_profile_sensor_data)
            self.create_subscription(LaserScan, f'/{r}/scan', lambda m, r=r: self.on_scan(r, m),
                                     qos_profile_sensor_data)
        self.create_service(Trigger, '/mapper/reset', self.on_reset)
        self.create_timer(1.0 / float(g('publish_rate')), self.publish)
        self.get_logger().info(f'매퍼 ({self.mode}): {g("prior_map_topic")} 크기로 {g("map_topic")} 를 채운다 '
                               f'(로봇 {", ".join(g("robots"))})')

    def on_prior(self, m):
        i = m.info
        if self.prior_info is not None and (i.width, i.height, i.resolution) == (
                self.prior_info.width, self.prior_info.height, self.prior_info.resolution):
            return
        self.prior_info = i
        prior = np.asarray(m.data, dtype=np.int8) if self.mode == 'reveal' else None
        self.grid = MapperGrid(i.width, i.height, i.resolution, i.origin.position.x, i.origin.position.y, prior)
        self.dirty = True
        self.get_logger().info(f'지도 크기 {i.width}x{i.height}, {i.resolution:.3f} m/칸, '
                               f'origin ({i.origin.position.x:.3f}, {i.origin.position.y:.3f}) · 전부 모름에서 시작')

    def on_odom(self, robot, m):
        p = m.pose.pose
        q = p.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose[robot] = (p.position.x, p.position.y, yaw)

    def on_scan(self, robot, m):
        if self.grid is None or robot not in self.pose:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self.last_scan.get(robot, -1e9) < self.scan_period:
            return
        self.last_scan[robot] = now
        x, y, yaw = self.pose[robot]
        ranges = np.asarray(m.ranges, dtype=float)
        if self.mode == 'reveal':
            self.grid.reveal(x, y, yaw, m.angle_min, m.angle_increment, ranges, m.range_max)
        else:
            angles = m.angle_min + m.angle_increment * np.arange(len(ranges))
            self.grid.integrate(x, y, yaw, angles, ranges, m.range_max)
            self.grid.mark_footprint(x, y)
        self.dirty = True

    def on_reset(self, _req, res):
        if self.grid is not None:
            self.grid.reset()
            self.dirty = True
        res.success, res.message = True, '매퍼 지도를 비웠습니다'
        self.get_logger().info('지도 초기화 (전부 모름)')
        return res

    def publish(self):
        if self.grid is None or not self.dirty:
            return
        self.dirty = False
        now = self.get_clock().now().to_msg()
        msg = OccupancyGrid()
        msg.header.stamp = now
        msg.header.frame_id = 'map'
        msg.info = self.prior_info
        msg.info.map_load_time = now   # 웹은 map_load_time 이 바뀌어야 새 지도로 본다
        msg.data = array.array('b', self.grid.data.tobytes())
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = FakeMapper()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
