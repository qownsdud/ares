"""ROS 2 경로 계획 노드 (네임스페이스로 1호기 · 2호기 구분).

구독: /map (nav_msgs/OccupancyGrid, TRANSIENT_LOCAL)  ← 미리 만든 지도 (map_yaml 파라미터로 파일 대신 가능)
      odom (nav_msgs/Odometry)                       ← 현재 위치 (Isaac 정답 위치, map = odom 좌표로 취급)
      goal_pose (geometry_msgs/PoseStamped)          ← RViz "2D Goal Pose" · 관제 웹 "목표 지정"
      follow_status (std_msgs/String)                ← ares_control: ARRIVED / FAILED 로 액션 결과 결정
발행: plan (nav_msgs/Path, frame_id "map", 0.1 m 간격) → ares_control path_follower
      plan_status (std_msgs/String, TRANSIENT_LOCAL) → 관제 웹
        PLANNING / NO_PATH / FOLLOWING / ARRIVED / FAILED (plan_status.py 참고)
        FOLLOWING · ARRIVED · FAILED 는 follow_status 를 받아 다시 낸다
      경로가 없으면 (NO_PATH) 빈 plan 을 보내 이전 경로 추종도 멈춘다
재계획: 지도가 바뀌면 (map_topic 을 costmap 으로 주면 LiDAR 장애물이 실시간으로 들어온다)
      남은 경로가 새 장애물에 막혔는지 보고, 막혔으면 같은 목표로 다시 계획한다 (replan_min_period 간격).
      다시 계획할 경로가 없으면 NO_PATH, 진행 중인 navigate 액션은 바로 실패.
액션: navigate (nav2_msgs/action/NavigateToPose)     ← 관제(mission_fsm)
      - 계획 실패 → 바로 abort
      - follow_status ARRIVED → succeed, FAILED → abort
      - feedback: 남은 거리 (odom 기준)
      - nav2_msgs 가 없으면 액션 서버만 끄고 goal_pose 는 동작

실행 예:
  ros2 run ares_planning path_planner --ros-args -r __ns:=/robot1 \\
    --params-file install/ares_planning/share/ares_planning/config/path_planner.yaml
"""
import math
import os
import threading
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import String

from ares_planning import astar
from ares_planning import plan_status as ps
from ares_planning.grid_map import GridMap
from ares_planning.path_utils import remaining_length, resample, simplify

try:   # nav2_msgs 가 없는 환경에서도 goal_pose 는 동작하게
    from nav2_msgs.action import NavigateToPose
    from rclpy.action import ActionServer, CancelResponse, GoalResponse
    HAVE_NAV2 = True
except ImportError:
    HAVE_NAV2 = False

MAP_FRAME = "map"
TERMINAL = ("ARRIVED", "FAILED")


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def quat_from_yaw(yaw):
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


class PathPlannerNode(Node):
    def __init__(self):
        super().__init__("path_planner")
        self.declare_parameter("inflation_radius", 0.35)    # 벽에서 떨어질 거리 [m]
        self.declare_parameter("downsample", 2)             # 지도 k×k 칸 → 계획 칸 1개
        self.declare_parameter("resample_step", 0.1)        # plan 점 간격 [m] (ares_control 기대값)
        self.declare_parameter("simplify", True)            # 지그재그 직선화
        self.declare_parameter("map_yaml", "")              # 주면 /map 대신 파일에서 읽음 (테스트용)
        self.declare_parameter("map_topic", "/map")         # 지도는 로봇들이 같이 쓰므로 절대 이름
        self.declare_parameter("result_timeout", 300.0)     # 액션: 이 시간 안에 ARRIVED/FAILED 없으면 abort [s]
        self.declare_parameter("replan_on_map_update", True)  # 지도(costmap) 갱신 때 막힌 경로 다시 계획
        self.declare_parameter("replan_min_period", 1.0)      # 재계획 최소 간격 [s]
        self.declare_parameter("replan_skip_ahead", 0.3)      # 로봇 바로 앞 이 거리 [m] 는 막힘 검사에서 뺀다

        self.lock = threading.Lock()
        self.grid = None
        self.coarse = None
        self.pose = None                 # (x, y, yaw)
        self.plan_pts = []
        self.status_seq = 0              # follow_status 받은 횟수
        self.last_status = None
        self.active_goal = None          # 진행 중인 액션 goal (새 목표가 오면 바뀜)
        self.relay = ps.FollowRelay()    # follow_status → plan_status
        self.current_goal = None         # 따라가는 중인 경로의 목표 (재계획용, 도착·실패·중지 때 None)
        self.plan_blocked0 = set()       # 계획할 때 이미 막혀 있던 경로 점 (목표 근처 등) — 재계획 판단에서 뺀다
        self.last_replan = 0.0
        self.replan_fail_seq = 0         # 재계획 실패 횟수 (진행 중인 액션이 보고 실패 처리)
        self.map_updates = 0

        cb = ReentrantCallbackGroup()
        self.plan_pub = self.create_publisher(Path, "plan", 10)
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        # 늦게 붙은 관제 웹도 마지막 상태를 받도록 TRANSIENT_LOCAL
        self.status_pub = self.create_publisher(String, "plan_status", map_qos)
        self.create_subscription(Odometry, "odom", self.on_odom, qos_profile_sensor_data,
                                 callback_group=cb)
        self.create_subscription(PoseStamped, "goal_pose", self.on_goal_pose, 10, callback_group=cb)
        self.create_subscription(String, "follow_status", self.on_status, 10, callback_group=cb)

        map_yaml = self.get_parameter("map_yaml").value
        if map_yaml:
            self.load_map_file(map_yaml)
        else:
            self.create_subscription(OccupancyGrid, self.get_parameter("map_topic").value,
                                     self.on_map, map_qos, callback_group=cb)

        if HAVE_NAV2:
            self.action_server = ActionServer(
                self, NavigateToPose, "navigate", execute_callback=self.execute_navigate,
                goal_callback=lambda _goal: GoalResponse.ACCEPT,
                cancel_callback=lambda _handle: CancelResponse.ACCEPT,
                callback_group=cb)
            act = "액션 navigate 준비"
        else:
            self.get_logger().warn("nav2_msgs 가 없어 액션 서버(navigate)를 끕니다. goal_pose 토픽은 동작합니다.")
            act = "액션 없음"
        self.get_logger().info(f"path_planner 준비 완료 ({act}). 지도를 기다리는 중")

    # ------------------------------------------------------------------ 지도
    def load_map_file(self, path):
        """map_yaml: 절대 경로, 현재 폴더 기준 상대 경로, 또는 패키지 maps/ 안의 파일 이름."""
        if not os.path.isabs(path) and not os.path.exists(path):
            try:
                from ament_index_python.packages import get_package_share_directory
                path = os.path.join(get_package_share_directory("ares_planning"), "maps", path)
            except Exception:   # noqa: BLE001 (패키지를 못 찾으면 원래 경로로 오류 표시)
                pass
        try:
            grid = GridMap.load(path)
        except (OSError, KeyError, ValueError) as e:
            self.get_logger().error(f"지도 파일을 읽지 못했습니다: {path} ({e})")
            return
        self.set_grid(grid, f"파일 {path}")

    def on_map(self, msg: OccupancyGrid):
        info = msg.info
        if msg.header.frame_id and msg.header.frame_id != MAP_FRAME:
            self.get_logger().warn(f"/map frame_id '{msg.header.frame_id}' (map 으로 취급)")
        grid = GridMap.from_occupancy_grid(
            info.width, info.height, info.resolution,
            (info.origin.position.x, info.origin.position.y), msg.data,
            origin_yaw=yaw_from_quat(info.origin.orientation))
        self.set_grid(grid, "/map 토픽")

    def set_grid(self, grid, source):
        t = time.perf_counter()
        grid.inflate(self.get_parameter("inflation_radius").value)
        coarse = astar.CoarseGrid(grid, self.get_parameter("downsample").value)
        with self.lock:
            self.grid, self.coarse = grid, coarse
        self.map_updates += 1
        if self.map_updates == 1:        # costmap 은 1초에 몇 번씩 오므로 처음만 알린다
            self.get_logger().info(
                f"지도 준비 ({source}): {grid.width}×{grid.height}칸, {grid.resolution} m/칸, "
                f"origin {tuple(round(v, 3) for v in grid.origin)}, "
                f"부풀리기 {grid.inflation_radius} m ({(time.perf_counter() - t) * 1000:.0f} ms)")
        if self.get_parameter("replan_on_map_update").value:
            self.replan_if_blocked()

    def replan_if_blocked(self):
        """남은 경로가 새로 막혔으면 같은 목표로 다시 계획한다."""
        with self.lock:
            pts, goal, grid, blocked0 = self.plan_pts, self.current_goal, self.grid, self.plan_blocked0
        if not pts or goal is None or grid is None or self.pose is None:
            return
        now = time.monotonic()
        if now - self.last_replan < self.get_parameter("replan_min_period").value:
            return
        x, y = self.pose[0], self.pose[1]
        i0 = min(range(len(pts)), key=lambda i: (pts[i][0] - x) ** 2 + (pts[i][1] - y) ** 2)
        skip = self.get_parameter("replan_skip_ahead").value
        step = self.get_parameter("resample_step").value
        start = i0 + max(1, int(round(skip / step)))
        hit = next((i for i in range(start, len(pts))
                    if i not in blocked0 and not grid.is_free_xy(*pts[i])), None)
        if hit is None:
            return
        self.last_replan = now
        self.get_logger().info(f"경로가 새 장애물에 막힘 ({pts[hit][0]:.2f}, {pts[hit][1]:.2f}) → 다시 계획")
        new_pts, why = self.plan_and_publish(goal)
        if new_pts is None:
            with self.lock:
                self.replan_fail_seq += 1
                self.current_goal = None
            self.get_logger().warn(f"다시 계획 실패: {why}")

    # ------------------------------------------------------------------ 입력
    def on_odom(self, msg: Odometry):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.pose = (p.x, p.y, yaw_from_quat(q))

    def on_status(self, msg: String):
        with self.lock:
            self.status_seq += 1
            self.last_status = msg.data
            relayed = self.relay.on_follow_status(msg.data)
            if relayed in TERMINAL:
                self.current_goal = None     # 도착·실패한 경로는 더 다시 계획하지 않는다
        if relayed:
            self.set_plan_status(relayed)

    def set_plan_status(self, status, why=""):
        self.status_pub.publish(String(data=status))
        text = f"plan_status: {status}" + (f" ({why})" if why else "")
        # rclpy 는 한 호출 위치에서 심각도를 바꾸면 ValueError 를 낸다 → 심각도마다 따로 부른다
        if status in (ps.NO_PATH, ps.FAILED):
            self.get_logger().warn(text)
        else:
            self.get_logger().info(text)

    def on_goal_pose(self, msg: PoseStamped):
        """수동 목표 (RViz · 관제 웹). 결과는 추적하지 않고 경로만 보낸다. 진행 중인 액션은 대체된다."""
        if not self._frame_ok(msg):
            self.set_plan_status(ps.NO_PATH, f"frame_id '{msg.header.frame_id}' (map 이어야 함)")
            return
        self.active_goal = None          # 진행 중인 액션이 있으면 그 루프가 abort 한다
        self.plan_and_publish(msg)

    def _frame_ok(self, msg):
        if msg.header.frame_id not in ("", MAP_FRAME):
            self.get_logger().warn(f"목표 무시: frame_id '{msg.header.frame_id}' (map 이어야 함)")
            return False
        return True

    # ------------------------------------------------------------------ 계획
    def plan_and_publish(self, goal_msg):
        """목표 PoseStamped → 경로 계획 → plan 발행. 반환: (경로 점 목록, "") 또는 (None, 이유).

        plan_status: 시작할 때 PLANNING, 실패하면 NO_PATH (+ 빈 plan 으로 추종 중지).
        """
        self.set_plan_status(ps.PLANNING)
        pts, why = self._plan(goal_msg)
        if pts is None:
            with self.lock:
                self.relay.disarm()
            self.stop_following()
            self.set_plan_status(ps.NO_PATH, why)
        return pts, why

    def _plan(self, goal_msg):
        with self.lock:
            grid, coarse = self.grid, self.coarse
        if grid is None:
            return None, "지도가 아직 없습니다"
        if self.pose is None:
            return None, "현재 위치(odom)가 아직 없습니다"
        gx, gy = goal_msg.pose.position.x, goal_msg.pose.position.y
        if not (math.isfinite(gx) and math.isfinite(gy)):
            return None, "목표 좌표가 숫자가 아닙니다"
        goal_yaw = yaw_from_quat(goal_msg.pose.orientation)
        problem = ps.endpoint_problem(grid, self.pose[:2], (gx, gy))
        if problem:
            return None, problem
        t = time.perf_counter()
        raw = astar.plan(grid, self.pose[:2], (gx, gy), coarse=coarse)
        if raw is None:
            ms = (time.perf_counter() - t) * 1000
            self.get_logger().warn(f"경로 없음: ({self.pose[0]:.2f}, {self.pose[1]:.2f}) → "
                                   f"({gx:.2f}, {gy:.2f}) ({ms:.0f} ms)")
            return None, "경로가 없습니다 (목표가 벽 근처이거나 막힘)"
        pts = simplify(raw, grid) if self.get_parameter("simplify").value else raw
        pts = resample(pts, self.get_parameter("resample_step").value)
        ms = (time.perf_counter() - t) * 1000
        with self.lock:
            self.relay.arm()             # 이 경로의 follow_status 부터 plan_status 로 중계
            self.current_goal = goal_msg
            self.plan_blocked0 = {i for i, p in enumerate(pts) if not grid.is_free_xy(*p)}
        self.publish_plan(pts, goal_yaw)
        length = sum(math.dist(a, b) for a, b in zip(pts, pts[1:]))
        self.get_logger().info(f"경로 발행: ({gx:.2f}, {gy:.2f}) 까지 {length:.1f} m, "
                               f"점 {len(pts)}개 ({ms:.0f} ms)")
        return pts, ""

    def publish_plan(self, pts, goal_yaw=None):
        msg = Path()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = MAP_FRAME
        for i, (x, y) in enumerate(pts):
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x, ps.pose.position.y = float(x), float(y)
            if i + 1 < len(pts):            # 각 점의 방향 = 다음 점 쪽
                yaw = math.atan2(pts[i + 1][1] - y, pts[i + 1][0] - x)
            else:
                yaw = goal_yaw if goal_yaw is not None else (
                    math.atan2(y - pts[i - 1][1], x - pts[i - 1][0]) if i > 0 else 0.0)
            (ps.pose.orientation.x, ps.pose.orientation.y,
             ps.pose.orientation.z, ps.pose.orientation.w) = quat_from_yaw(yaw)
            msg.poses.append(ps)
        with self.lock:
            self.plan_pts = list(pts)
        self.plan_pub.publish(msg)

    def stop_following(self):
        """빈 경로를 보내면 path_follower 가 추종을 멈춘다."""
        with self.lock:
            self.current_goal = None
        self.publish_plan([])

    # ------------------------------------------------------------------ 액션
    def execute_navigate(self, goal_handle):
        goal = goal_handle.request.pose
        me = object()
        self.active_goal = me
        result = NavigateToPose.Result()

        def finish(ok, text, code_name="UNKNOWN"):
            # Jazzy 의 Result 에는 error_code · error_msg 가 있다 (없는 배포판도 동작하게)
            if hasattr(result, "error_code"):
                result.error_code = 0 if ok else int(getattr(NavigateToPose.Result, code_name,
                                                             getattr(NavigateToPose.Result, "UNKNOWN", 1)))
            if hasattr(result, "error_msg"):
                result.error_msg = text
            (goal_handle.succeed if ok else goal_handle.abort)()
            self.get_logger().info(f"navigate {'성공' if ok else '실패'}: {text}")
            return result

        if not self._frame_ok(goal):
            return finish(False, f"frame_id '{goal.header.frame_id}' 는 지원하지 않습니다")
        with self.lock:
            seq0 = self.status_seq       # 이 경로를 보낸 뒤에 온 follow_status 만 본다
            fail0 = self.replan_fail_seq
        pts, why = self.plan_and_publish(goal)
        if pts is None:
            return finish(False, why, "NO_VALID_PATH")

        started = time.monotonic()
        timeout = self.get_parameter("result_timeout").value
        feedback = NavigateToPose.Feedback()
        while rclpy.ok():
            if self.active_goal is not me:
                return finish(False, "새 목표로 대체됨")
            if goal_handle.is_cancel_requested:
                self.stop_following()
                goal_handle.canceled()
                self.get_logger().info("navigate 취소: 추종 중지")
                return result
            with self.lock:
                status = self.last_status if self.status_seq > seq0 else None
                replan_failed = self.replan_fail_seq != fail0
                pts = self.plan_pts or pts   # 다시 계획했으면 새 경로로 남은 거리 계산
            if replan_failed:
                return finish(False, "새 장애물로 막혀 다시 계획할 경로가 없습니다", "NO_VALID_PATH")
            if status == "ARRIVED":
                return finish(True, "도착")
            if status == "FAILED":
                return finish(False, "경로 추종 실패 (막힘 등)")
            if timeout > 0 and time.monotonic() - started > timeout:
                with self.lock:
                    self.relay.disarm()
                self.stop_following()
                self.set_plan_status(ps.FAILED, "navigate 시간 초과")
                return finish(False, f"{timeout:.0f}초 안에 결과 없음 (path_follower 확인)", "TIMEOUT")
            if self.pose is not None:
                feedback.distance_remaining = float(
                    remaining_length(pts, self.pose[0], self.pose[1]))
                cur = feedback.current_pose
                cur.header.frame_id = MAP_FRAME
                cur.header.stamp = self.get_clock().now().to_msg()
                cur.pose.position.x, cur.pose.position.y = self.pose[0], self.pose[1]
                (cur.pose.orientation.x, cur.pose.orientation.y,
                 cur.pose.orientation.z, cur.pose.orientation.w) = quat_from_yaw(self.pose[2])
                goal_handle.publish_feedback(feedback)
            time.sleep(0.1)
        return finish(False, "노드 종료")


def main(args=None):
    rclpy.init(args=args)
    node = PathPlannerNode()
    executor = MultiThreadedExecutor()   # 액션 실행 중에도 odom · follow_status 를 받기 위해
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
