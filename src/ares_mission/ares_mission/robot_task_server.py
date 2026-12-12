"""robot_task_server: /robot_task (ares_interfaces/action/RobotTask) 액션 서버.

아키텍처의 '로봇 관제 ↔ 로봇 제어' 통로. 로봇 관제(mission_fsm)는 이 액션 하나로 두 로봇에
탐색 · 접근 · 지원 · 복귀 · 정지를 시키고, 실제 이동은 로봇별 경로 계획기(/robotN/navigate,
nav2_msgs/NavigateToPose — ares_planning)에 넘긴다. 그래서 계획기·추종기는 바꾸지 않는다.

    액션 서버    /robot_task                        ares_interfaces/action/RobotTask
    액션 클라이언트 /robot1/navigate, /robot2/navigate  nav2_msgs/action/NavigateToPose
    구독         /robot1/odom, /robot2/odom          이동 거리 · 현재 위치

규칙
    - EXPLORE · APPROACH · SUPPORT · RETURN: target 으로 이동. 도착하면 success.
    - STOP: 그 로봇이 하던 작업을 멈추고 바로 success.
    - 같은 로봇에 새 작업이 오면 하던 작업은 '새 작업으로 대체됨' 으로 실패 처리한다.
    - 결과에 이번 작업의 실제 이동 거리(odom 누적)와 걸린 시간을 담는다.
"""
import math
import threading
import time

import rclpy
from action_msgs.msg import GoalStatus
from ares_interfaces.action import RobotTask
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

ROBOTS = ('robot1', 'robot2')
TASK_NAMES = {RobotTask.Goal.EXPLORE: 'EXPLORE', RobotTask.Goal.APPROACH: 'APPROACH',
              RobotTask.Goal.SUPPORT: 'SUPPORT', RobotTask.Goal.RETURN: 'RETURN',
              RobotTask.Goal.STOP: 'STOP'}


class RobotTaskServer(Node):

    def __init__(self):
        super().__init__('robot_task_server')
        self.declare_parameter('server_wait_s', 5.0)     # navigate 서버를 기다릴 최대 시간
        self.cb = ReentrantCallbackGroup()
        self.lock = threading.Lock()
        self.nav = {r: ActionClient(self, NavigateToPose, f'/{r}/navigate', callback_group=self.cb)
                    for r in ROBOTS}
        self.pose = {r: None for r in ROBOTS}           # (x, y, yaw)
        self.odometer = {r: 0.0 for r in ROBOTS}        # 누적 이동 거리 [m]
        self.active = {r: None for r in ROBOTS}         # 진행 중인 작업 표식 (새 작업이 오면 바뀜)
        self.nav_handle = {r: None for r in ROBOTS}
        for r in ROBOTS:
            self.create_subscription(Odometry, f'/{r}/odom', lambda m, r=r: self.on_odom(r, m),
                                     qos_profile_sensor_data, callback_group=self.cb)
        ActionServer(self, RobotTask, '/robot_task', execute_callback=self.execute,
                     goal_callback=self.on_goal, cancel_callback=lambda _h: CancelResponse.ACCEPT,
                     callback_group=self.cb)
        self.get_logger().info('robot_task_server 준비: /robot_task → /robot1/navigate, /robot2/navigate')

    def on_odom(self, robot, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        with self.lock:
            prev = self.pose[robot]
            if prev is not None:
                self.odometer[robot] += math.hypot(p.x - prev[0], p.y - prev[1])
            self.pose[robot] = (p.x, p.y, yaw)

    def on_goal(self, goal):
        if goal.robot not in ROBOTS:
            self.get_logger().warn(f'알 수 없는 로봇 {goal.robot!r}: 거절')
            return GoalResponse.REJECT
        if goal.task not in TASK_NAMES:
            self.get_logger().warn(f'알 수 없는 작업 {goal.task}: 거절')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    # ------------------------------------------------------------------ 실행
    def execute(self, handle):
        g = handle.request
        robot, task = g.robot, TASK_NAMES[g.task]
        me = object()
        with self.lock:
            self.active[robot] = me                  # 같은 로봇의 이전 작업은 이걸 보고 물러난다
            odo0 = self.odometer[robot]
        t0 = time.monotonic()
        result = RobotTask.Result()

        def finish(ok, text, status='succeed'):
            with self.lock:
                result.distance_traveled = float(self.odometer[robot] - odo0)
            result.elapsed_s = float(time.monotonic() - t0)
            result.success, result.message = ok, text
            {'succeed': handle.succeed, 'abort': handle.abort, 'canceled': handle.canceled}[status]()
            self.get_logger().info(f'[{robot}] {task} {g.label or ""}: {text} '
                                   f'({result.distance_traveled:.1f} m, {result.elapsed_s:.1f} s)')
            return result

        if task == 'STOP':
            self.cancel_nav(robot)
            return finish(True, '정지')

        client = self.nav[robot]
        if not client.wait_for_server(timeout_sec=self.get_parameter('server_wait_s').value):
            return finish(False, f'/{robot}/navigate 서버 없음', 'abort')
        nav_goal = NavigateToPose.Goal()
        nav_goal.pose = g.target
        if not nav_goal.pose.header.frame_id:
            nav_goal.pose.header.frame_id = 'map'
        feedback = RobotTask.Feedback()

        def on_nav_feedback(fb):
            feedback.distance_remaining = float(fb.feedback.distance_remaining)

        send = client.send_goal_async(nav_goal, feedback_callback=on_nav_feedback)
        nav_handle = self.wait(send, handle, robot, me)
        if nav_handle is None or not nav_handle.accepted:
            if self.active[robot] is not me:
                return finish(False, '새 작업으로 대체됨', 'abort')
            if handle.is_cancel_requested:
                return finish(False, '취소됨', 'canceled')
            return finish(False, '경로 계획기가 목표를 거절', 'abort')
        with self.lock:
            self.nav_handle[robot] = nav_handle
        res_future = nav_handle.get_result_async()
        while not res_future.done():
            if not self.context.ok():                 # 종료 중(Ctrl+C): 아무것도 보내지 않고 끝낸다
                return result
            if self.active[robot] is not me:         # 새 작업이 이 로봇을 가져감 (계획기도 새 목표로 대체)
                return finish(False, '새 작업으로 대체됨', 'abort')
            if handle.is_cancel_requested:
                nav_handle.cancel_goal_async()
                return finish(False, '취소됨', 'canceled')
            with self.lock:
                pose = self.pose[robot]
            if pose is not None:
                feedback.current_pose.position.x, feedback.current_pose.position.y = pose[0], pose[1]
                feedback.current_pose.orientation.z = math.sin(pose[2] / 2.0)
                feedback.current_pose.orientation.w = math.cos(pose[2] / 2.0)
            try:
                handle.publish_feedback(feedback)
            except Exception:
                if not self.context.ok():             # 확인 직후 종료가 시작된 경우
                    return result
                raise
            time.sleep(0.1)
        with self.lock:
            if self.nav_handle[robot] is nav_handle:
                self.nav_handle[robot] = None
        nav_result = res_future.result()
        if nav_result.status == GoalStatus.STATUS_SUCCEEDED:
            return finish(True, '도착')
        msg = getattr(nav_result.result, 'error_msg', '') or f'이동 실패 (status {nav_result.status})'
        return finish(False, msg, 'abort')

    def wait(self, future, handle, robot, me, timeout=10.0):
        """목표 수락(send_goal) future 를 기다린다. 취소 · 대체 · 시간 초과면 None.
        그만 기다린 뒤에 뒤늦게 수락되면 그 목표를 바로 취소한다 (취소한 이동이 나중에 실행되지 않게)."""
        end = time.monotonic() + timeout
        while not future.done():
            if handle.is_cancel_requested or self.active[robot] is not me or time.monotonic() > end:
                future.add_done_callback(self._cancel_if_accepted)
                return None
            time.sleep(0.02)
        return future.result()

    def _cancel_if_accepted(self, future):
        try:
            h = future.result()
        except Exception:
            return
        if h is not None and h.accepted:
            self.get_logger().warn('그만 기다린 이동 목표가 뒤늦게 수락됨 → 취소')
            h.cancel_goal_async()

    def cancel_nav(self, robot):
        with self.lock:
            self.active[robot] = object()            # 진행 중인 작업이 물러나게
            h, self.nav_handle[robot] = self.nav_handle[robot], None
        if h is not None:
            h.cancel_goal_async()


def main():
    rclpy.init()
    node = RobotTaskServer()
    executor = MultiThreadedExecutor()   # 두 로봇 작업을 동시에 실행
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
