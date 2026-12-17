"""mission_fsm: 임무 상태 머신 ROS 2 노드 (1 시작·초기화, 7 지원 판단, 8 출동·대기, 11 시간 제한 종료·저장).

판단은 mission_logic.MissionCore 가 하고, 이 노드는 ROS 통신만 맡는다.

통신
    (아키텍처 인터페이스 표)
    서비스 서버       /start_mission                       std_srvs/Trigger   ① 출동 (= /mission/start, 예전 이름도 유지)
                     /confirm_victim                      ares_interfaces/ConfirmVictim ④ 관제사 판단 (지원 → 보급로봇 출동 · 취소)
    서비스 클라이언트 /report_victim                       ares_interfaces/ReportVictim  ⑨ 최종 보고 → 관제 UI (답하면 ⑩ 탐색 재개)
    액션 클라이언트   /robot_task                          ares_interfaces/RobotTask     ②⑤⑥⑧⑩⑪ 로봇 작업 (robot_task_server)
    구독             /victim/candidate                    ares_interfaces/VictimCandidate ③ AI 후보
    (관제 웹 전용)
    서비스 서버       /mission/stop, /mission/reset        std_srvs/Trigger   (정지·초기화 버튼)
                     /mission/robot1/start, /mission/robot1/stop,
                     /mission/robot2/start, /mission/robot2/stop  std_srvs/Trigger (로봇별 출동·정지)
    발행             /mission/state                        std_msgs/String    (mission_states 값 하나)
                     /mission/robot_status                 std_msgs/String    (JSON: 로봇별 할 일·정지 여부)
                     /mission/events                       std_msgs/String    (JSON: {"robot", "kind", "text"} 관제 이벤트 로그)
                     /mission/readiness                    std_msgs/String    (JSON: 출동 조건 충족 여부, 1 Hz)
    (기록 전용, mission_recorder → SQLite)
    발행             /mission/record                       std_msgs/String    (JSON: 임무 시작·종료·관제 조작·후보·보고)

출동 순서 (1번)
    /start_mission → 출동 조건(readiness) 검사. 안 되면 바로 거절 (success=False, 빠진 조건).
    조건이 맞으면 '출동 요청 접수'로 응답하고 INITIALIZING → 초기화 서비스(reset_services) 차례로 호출
    → 모두 성공하면 DISPATCH_R1(임무 시작), 하나라도 실패하면 ERROR (+ /mission/events 에 이유).
    즉 서비스 응답 success=True 는 '접수'이지 '준비 완료'가 아니다. 결과는 /mission/state 로 본다.
                     /mission/candidates                   std_msgs/String    (JSON: 후보 목록 · 판단 · 자동 처리까지 남은 시간)
    구독(호환)        victim_topic 파라미터 (기본 끔)        geometry_msgs/PoseArray → 판단 없이 바로 보급로봇 지원
    서비스 클라이언트 reset_services 파라미터의 각 이름       std_srvs/Trigger   (1번 초기화, 비우면 생략)
                     drop_service 파라미터                  std_srvs/Trigger   (물자 내려놓기, 비우면 대기 시간으로 대신)

임시 처리 (담당자 인터페이스가 정해지면 바꿀 것)
    - 신규 조난자 판별(4번, 윤영님): /victims 의 점을 victim_merge_radius 로 묶어 직접 번호를 붙인다.
    - 경로 거리(6번, 승훈님): robot1_home 에서 요구조자까지 직선 거리로 대신한다.
"""

import json
import math
import random
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseArray
from nav_msgs.msg import OccupancyGrid, Odometry
from ares_interfaces.action import RobotTask
from ares_interfaces.msg import VictimCandidate
from ares_interfaces.srv import ConfirmVictim, ReportVictim
from builtin_interfaces.msg import Time as TimeMsg
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import String
from std_srvs.srv import Trigger

from ares_mission import mission_logic as ml
from ares_mission import tour
from ares_mission.mission_record import make_mission_id, save_record
from ares_mission.traffic import TrafficConfig, YieldMonitor
from ares_planning.grid_map import FREE, GridMap


def pose_param(values, name):
    values = list(values)
    if len(values) != 3:
        raise ValueError(f'{name} 는 [x, y, yaw] 3개여야 합니다: {values}')
    return ml.Pose2D(*map(float, values))


def waypoints_param(values):
    values = list(values)
    if len(values) % 3:
        raise ValueError(f'explore_waypoints 개수({len(values)})가 3의 배수가 아닙니다')
    return [ml.Pose2D(*map(float, values[i:i + 3])) for i in range(0, len(values), 3)]


class MissionFsmNode(Node):

    def __init__(self):
        super().__init__('mission_fsm')
        d = self.declare_parameter
        d('time_limit_s', 180.0)
        d('explore_waypoints', [0.0, 0.0, 0.0])
        d('explore_names', [''])         # explore_waypoints 와 같은 순서의 이름 (로그 표시용, 비워도 됨)
        d('explore_random', False)       # true: 임무마다 탐색 순서를 섞는다
        d('explore_optimize', False)     # true: 첫 방만 정하고 (랜덤 또는 설정 첫 번째) 나머지는 최단 동선
        d('explore_inflation', 0.35)     # 최단 동선 거리 계산 때 벽 여유 [m] (path_planner 와 같게)
        d('random_seed', -1)             # -1: 매번 다르게, 0 이상: 같은 순서 재현
        d('robot1_home', [0.0, 0.0, 0.0])
        d('robot2_home', [0.0, 0.0, 0.0])
        d('approach_distance', 0.8)
        d('max_retries', 1)
        d('log_dir', '~/ares_logs')
        d('robot1_action', '/robot1/navigate')
        d('robot2_action', '/robot2/navigate')
        d('victim_topic', '')            # 예전 PoseArray 입력 (확정 없이 바로 판단). 비우면 끔
        d('candidate_topic', '/victim/candidate')
        d('robot_task_action', '/robot_task')
        d('report_service', '/report_victim')
        d('report_timeout_s', 5.0)       # 관제 UI 가 보고에 답하지 않으면 이 시간 뒤 탐색 재개
        d('confirm_timeout_s', 15.0)     # 사람 판단이 없으면 이 시간 뒤 자동 처리 (0: 끝까지 기다림)
        d('confirm_timeout_action', 'SUPPORT')   # 자동 처리: SUPPORT(자동 지원) / CANCEL(자동 취소)
        d('return_timeout_s', 120.0)             # 제한 시간 뒤 기지 복귀 최대 대기. 넘으면 그 자리 정지 + 저장
        d('delivery_timeout_s', 10.0)            # 물자 내려놓기 서비스 응답 최대 대기 (넘으면 전달 실패)
        d('pause_search_on_candidate', True)
        # 로봇끼리 길이 겹치면 한쪽이 멈췄다가 다시 간다 (traffic.py): 마주 오면 yield_robot 이 비켜서고,
        # 멈춰 있는 로봇 쪽으로 가면 움직이던 쪽이 멈춘다
        d('traffic_enable', True)
        d('yield_robot', 'robot1')               # 양보하는 쪽 (기본: 정찰로봇이 물자 실은 보급로봇에게)
        d('yield_dist', 4.0)                     # 이보다 가깝고 마주 오는 중이면 양보 [m]
        d('resume_dist', 4.5)                    # 상대가 이보다 멀어지면 다시 출발 [m]
        d('yield_timeout_s', 15.0)     # 후보가 나오면 정찰로봇 탐색 멈춤 → 보고 후 재개
        d('victim_merge_radius', 1.0)
        d('reset_services', [''])        # 비우면 외부 초기화 생략
        d('reset_timeout_s', 5.0)
        d('server_wait_s', 5.0)
        d('drop_service', '')
        d('delivery_wait_s', 2.0)
        d('state_publish_period_s', 0.5)
        # 출동 조건: 지도, 로봇별 이동 서버(navigate)와 위치(odom), 초기화 서비스
        d('require_map', True)
        d('map_topic', '/map')
        d('require_robot2', True)        # false: 보급로봇 없이 출동 (탐색 · 판단만, 지원은 기록만)
        d('robot1_odom', '/robot1/odom')
        d('robot2_odom', '/robot2/odom')
        d('odom_timeout_s', 2.0)         # 이 시간 안에 odom 이 와야 '위치 수신'
        p = lambda n: self.get_parameter(n).value  # noqa: E731

        self.core = ml.MissionCore(ml.MissionConfig(
            waypoints=waypoints_param(p('explore_waypoints')),
            robot1_home=pose_param(p('robot1_home'), 'robot1_home'),
            robot2_home=pose_param(p('robot2_home'), 'robot2_home'),
            time_limit_s=float(p('time_limit_s')),
            approach_distance=float(p('approach_distance')),
            max_retries=int(p('max_retries')),
            confirm_timeout_s=float(p('confirm_timeout_s')),
            confirm_timeout_action=str(p('confirm_timeout_action')).upper(),
            pause_search_on_candidate=bool(p('pause_search_on_candidate')),
            return_timeout_s=float(p('return_timeout_s')),
            robot2_enabled=bool(p('require_robot2')),
        ))
        if self.core.cfg.confirm_timeout_action not in ml.DECISIONS:
            raise ValueError('confirm_timeout_action 은 SUPPORT 또는 CANCEL')
        self.log_dir = p('log_dir')
        self.explore_random = bool(p('explore_random'))
        self.explore_optimize = bool(p('explore_optimize'))
        self.explore_inflation = float(p('explore_inflation'))
        self.tour_cache = None           # (지도, 거리표): 같은 지도면 임무마다 다시 계산하지 않는다
        names = [n for n in p('explore_names') if n]
        self.place_names = {(w.x, w.y): n for w, n in zip(self.core.cfg.waypoints, names)}
        self.place_names[(self.core.cfg.robot1_home.x, self.core.cfg.robot1_home.y)] = '정찰로봇 기지'
        self.place_names[(self.core.cfg.robot2_home.x, self.core.cfg.robot2_home.y)] = '보급로봇 기지'
        self.goal_purpose = {ml.ROBOT1: '', ml.ROBOT2: ''}
        seed = int(p('random_seed'))
        self.rng = random.Random(None if seed < 0 else seed)
        self.merge_radius = float(p('victim_merge_radius'))
        self.reset_names = [s for s in p('reset_services') if s]
        if not bool(p('require_robot2')):      # 보급로봇 없이 시험: 보급로봇 초기화 서비스는 부르지 않는다
            self.reset_names = [n for n in self.reset_names if not n.startswith('/robot2/')]
        self.reset_timeout_s = float(p('reset_timeout_s'))
        self.server_wait_s = float(p('server_wait_s'))
        self.delivery_wait_s = float(p('delivery_wait_s'))
        self.delivery_timeout_s = float(p('delivery_timeout_s'))

        self.nav_clients = {
            ml.ROBOT1: ActionClient(self, NavigateToPose, p('robot1_action')),
            ml.ROBOT2: ActionClient(self, NavigateToPose, p('robot2_action')),
        }
        self.task_client = ActionClient(self, RobotTask, p('robot_task_action'))
        self.report_client = self.create_client(ReportVictim, p('report_service'))
        self.report_timeout_s = float(p('report_timeout_s'))
        self.goal_handles = {ml.ROBOT1: None, ml.ROBOT2: None}
        self.goal_tokens = {ml.ROBOT1: 0, ml.ROBOT2: 0}
        # 양보: 관제 로직이 모르는 '비켜서기' 이동. 원래 이동은 held 에 두었다가 다시 보낸다
        self.traffic_enable = bool(p('traffic_enable'))
        yr = str(p('yield_robot'))
        if yr not in (ml.ROBOT1, ml.ROBOT2):
            raise ValueError('yield_robot 은 robot1 또는 robot2')
        self.traffic = YieldMonitor(TrafficConfig(
            yield_robot=yr, yield_dist=float(p('yield_dist')), resume_dist=float(p('resume_dist')),
            yield_timeout_s=float(p('yield_timeout_s'))))
        self.active_goal = {ml.ROBOT1: None, ml.ROBOT2: None}   # 관제 로직이 보낸, 끝나지 않은 이동
        self.held_goal = None                                   # 양보하는 동안 미뤄 둔 이동
        self.side_token = {ml.ROBOT1: None, ml.ROBOT2: None}    # 비켜서기 이동의 토큰 (결과를 관제 로직에 안 넘김)
        self.grid = None
        self.robot_xy = {ml.ROBOT1: None, ml.ROBOT2: None}
        self.reset_clients = {n: self.create_client(Trigger, n) for n in self.reset_names}
        drop = p('drop_service')
        self.drop_client = self.create_client(Trigger, drop) if drop else None

        self.delivering = False    # 물자 내려놓기 진행 중
        self.run_token = 0         # 임무 1회마다 증가: 끝난 임무의 늦은 콜백 무시
        self.known_victims = []    # [(id, x, y)] 임시 신규 판별용

        self.state_pub = self.create_publisher(String, '/mission/state', 10)
        # 11. 기록용 (mission_recorder → SQLite). 웹이 보는 /mission/events 와 따로 둔다
        self.record_pub = self.create_publisher(
            String, '/mission/record', QoSProfile(depth=200, reliability=ReliabilityPolicy.RELIABLE))
        self.create_service(Trigger, '/start_mission', self.operator('START', self.on_start))
        self.create_service(Trigger, '/mission/start', self.operator('START', self.on_start))   # 예전 이름 (호환)
        self.create_service(ConfirmVictim, '/confirm_victim', self.operator('CONFIRM', self.on_confirm))
        self.create_service(Trigger, '/mission/stop', self.operator('STOP', self.on_stop))
        self.create_service(Trigger, '/mission/reset', self.operator('RESET', self.on_reset))
        for robot in (ml.ROBOT1, ml.ROBOT2):
            self.create_service(Trigger, f'/mission/{robot}/start', self.operator(
                'ROBOT_START', lambda req, res, r=robot: self.on_robot_start(r, req, res), robot))
            self.create_service(Trigger, f'/mission/{robot}/stop', self.operator(
                'ROBOT_STOP', lambda req, res, r=robot: self.on_robot_stop(r, res), robot))
        self.robot_status_pub = self.create_publisher(String, '/mission/robot_status', 10)
        self.events_pub = self.create_publisher(String, '/mission/events', 50)
        if p('victim_topic'):
            self.create_subscription(PoseArray, p('victim_topic'), self.on_victims, 10)
        self.create_subscription(VictimCandidate, p('candidate_topic'), self.on_candidate, 10)
        self.candidates_pub = self.create_publisher(String, '/mission/candidates', 10)
        self.require_map = bool(p('require_map'))
        self.require_robot2 = bool(p('require_robot2'))
        self.odom_timeout_s = float(p('odom_timeout_s'))
        self.map_info = None
        self.odom_time = {ml.ROBOT1: None, ml.ROBOT2: None}
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, p('map_topic'), self.on_map, map_qos)
        for robot in (ml.ROBOT1, ml.ROBOT2):
            self.create_subscription(Odometry, p(f'{robot}_odom'),
                                     lambda m, r=robot: self.on_odom(r, m), qos_profile_sensor_data)
        self.readiness_pub = self.create_publisher(String, '/mission/readiness', 10)
        self.create_timer(1.0, self.publish_readiness)
        self.create_timer(0.2, self.on_tick)
        self.create_timer(0.1, self.on_traffic)
        self.create_timer(float(p('state_publish_period_s')), self.publish_state)

        cfg = self.core.cfg
        self.get_logger().info(
            f'준비: 탐색 좌표 {len(cfg.waypoints)}개, 제한 시간 {cfg.time_limit_s:.0f} s, '
            f'보급로봇 지원은 관제 판단(/confirm_victim), 초기화 서비스 {self.reset_names or "없음"}')

    # ================================================================= 공통
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def event(self, robot, kind, text):
        """관제 이벤트 로그. robot: 'robot1' · 'robot2' · ''(임무 공통). kind: 웹 로그 색 (state · victim · ok · warn · error · info)."""
        label = ml.LABEL.get(robot, '임무')
        # rclpy 는 같은 호출 위치에서 로그 수준을 바꾸면 ValueError → 수준마다 호출을 따로 둔다
        if kind == 'error':
            self.get_logger().error(f'[{label}] {text}')
        elif kind == 'warn':
            self.get_logger().warn(f'[{label}] {text}')
        else:
            self.get_logger().info(f'[{label}] {text}')
        self.events_pub.publish(String(data=json.dumps(
            {'robot': robot, 'kind': kind, 'text': text}, ensure_ascii=False)))

    def current_mission_id(self):
        run = self.core.run
        return run.mission_id if run is not None and (self.core.running or self.core.preparing) else None

    def record(self, kind, mission_id=None, **data):
        """11. 기록용 /mission/record (JSON). mission_recorder 가 SQLite 에 쓴다."""
        msg = {'type': kind, 'sim': self.now(), 'mission_id': mission_id or self.current_mission_id(), **data}
        self.record_pub.publish(String(data=json.dumps(msg, ensure_ascii=False)))

    def operator(self, action, handler, target=None):
        """관제 조작 서비스를 감싸 결과를 기록한다 (누가 · 언제 · 무엇을 · 됐는지)."""
        def call(req, res):
            mission_id = self.current_mission_id()          # 정지 · 초기화 뒤에도 어느 임무였는지 남게 먼저 잡는다
            res = handler(req, res)
            extra = {}
            if action == 'CONFIRM':
                extra = {'target': int(req.id), 'decision': self.DECISION_CODES.get(req.decision, str(req.decision))}
            self.record('OPERATOR', mission_id or self.current_mission_id(), action=action,
                        target=extra.pop('target', target), success=bool(res.success), message=res.message, **extra)
            return res
        return call

    def place(self, pose):
        name = self.place_names.get((pose.x, pose.y))
        return f'{name} ({pose.x:.1f}, {pose.y:.1f})' if name else f'({pose.x:.1f}, {pose.y:.1f})'

    # ============================================================ 출동 조건
    def on_odom(self, robot, msg):
        self.odom_time[robot] = self.now()
        self.robot_xy[robot] = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    # ================================================== 로봇끼리 양보 (traffic.py)
    def on_traffic(self):
        if not self.traffic_enable:
            return
        if not self.core.running:
            if self.traffic.yielding:
                self.side_token[self.traffic.holder] = None
                self.traffic.reset()
                self.held_goal = None
            return
        h0 = self.traffic.holder
        moving = {r: self.active_goal[r] is not None or r == h0 for r in (ml.ROBOT1, ml.ROBOT2)}
        act = self.traffic.update(self.now(), self.robot_xy, moving, self.is_free)
        if act is None:
            return
        kind, robot = act[0], act[1]
        other = ml.LABEL[self.traffic.other_of(robot)]
        if kind in ('yield', 'wait'):
            self.held_goal = self.active_goal[robot]
            self.active_goal[robot] = None
            spot = act[2] if kind == 'yield' else None
            d = act[-1]
            if spot is not None:
                self.event(robot, 'warn', f'{other} 충돌 감지 ({d:.1f} m) → 옆으로 비켜서 대기 '
                                          f'({spot[0]:.1f}, {spot[1]:.1f})')
                self.send_goal(robot, ml.Pose2D(spot[0], spot[1], 0.0), None, '양보 비켜서기')
                self.side_token[robot] = self.goal_tokens[robot]
            else:
                why = '충돌 감지' if kind == 'yield' else '충돌 감지 (앞에 정지)'
                self.event(robot, 'warn', f'{other} {why} ({d:.1f} m) → 정지 대기')
                self.cancel_goal(robot)
                self.side_token[robot] = None
        else:
            held, self.held_goal = self.held_goal, None
            self.side_token[robot] = None
            self.event(robot, 'ok', f'대기 해제 ({act[2]}) → '
                                    + (f'{held[2] or "이동"} 재출발' if held else '할 일 없음'))
            if held:
                self.active_goal[robot] = held
                self.send_goal(robot, *held)
            else:
                self.cancel_goal(robot)
        self.publish_robot_status()

    def on_map(self, msg):
        i = msg.info
        self.map_info = f'{i.width}×{i.height}, {i.resolution:.2f} m/칸'
        try:
            o = i.origin.orientation
            self.grid = GridMap.from_occupancy_grid(
                i.width, i.height, i.resolution, (i.origin.position.x, i.origin.position.y), msg.data,
                origin_yaw=math.atan2(2.0 * o.w * o.z, 1.0 - 2.0 * o.z * o.z))
        except ValueError as e:
            self.get_logger().warn(f'지도 변환 실패 (양보 비켜서기 끔): {e}')
            return
        if self.explore_optimize and self.tour_cache is None and not self.core.running:
            self.distance_table()            # 첫 지도에서 미리 계산 (출동 때 멈칫하지 않게)

    def is_free(self, x, y, clearance):
        """지도에서 (x, y) 둘레 clearance [m] 가 모두 빈칸인가 (비켜설 자리 검사)."""
        g = self.grid
        if g is None:
            return False
        r0, c0 = g.world_to_cell(x, y)
        k = int(math.ceil(clearance / g.resolution))
        if r0 - k < 0 or c0 - k < 0 or r0 + k >= g.height or c0 + k >= g.width:
            return False
        return bool((g.cells[r0 - k:r0 + k + 1, c0 - k:c0 + k + 1] == FREE).all())

    def readiness(self):
        """출동 조건 목록 [(이름, 충족 여부)]. 설정에서 빼면 목록에서도 빠진다."""
        now = self.now()

        def fresh(robot):
            t = self.odom_time[robot]
            return t is not None and now - t <= self.odom_timeout_s

        items = []
        if self.require_map:
            items.append(('지도', self.map_info is not None))
        items.append(('로봇 작업 서버(/robot_task)', self.task_client.server_is_ready()))
        robots = (ml.ROBOT1, ml.ROBOT2) if self.require_robot2 else (ml.ROBOT1,)
        for r in robots:
            items.append((f'{ml.LABEL[r]} 이동 서버', self.nav_clients[r].server_is_ready()))
            items.append((f'{ml.LABEL[r]} 위치(odom)', fresh(r)))
        for name, client in self.reset_clients.items():
            items.append((f'초기화 서비스 {name}', client.service_is_ready()))
        return items

    def publish_readiness(self):
        items = self.readiness()
        self.readiness_pub.publish(String(data=json.dumps({
            'ready': all(ok for _, ok in items),
            'items': [{'name': n, 'ok': ok} for n, ok in items],
            'last_error': self.core.error_reason,
        }, ensure_ascii=False)))

    def publish_state(self):
        self.state_pub.publish(String(data=self.core.state))
        self.publish_robot_status()
        self.publish_candidates()

    def publish_candidates(self):
        """웹 후보 목록: 확정 대기(남은 시간 포함) + 판단이 끝난 것."""
        run = self.core.run
        out = []
        if run is not None:
            now, t = self.now(), self.core.cfg.confirm_timeout_s
            for c in run.pending.values():
                out.append({'id': c.cid, 'x': c.x, 'y': c.y, 'confidence': c.confidence,
                            'path_distance': c.path_distance, 'status': 'PENDING',
                            'auto_in_s': (max(0.0, t - (now - c.found_at)) if t > 0 else None),
                            'auto_action': self.core.cfg.confirm_timeout_action})
            for v in run.victims.values():
                out.append({'id': v.victim_id, 'victim_no': v.victim_no, 'x': v.x, 'y': v.y, 'confidence': v.confidence,
                            'path_distance': v.path_distance, 'status': v.confirm or 'DIRECT',
                            'decision': v.decision, 'result': v.result,
                            'reported': v.victim_id not in run.holds})
        out.sort(key=lambda e: e['id'])
        self.candidates_pub.publish(String(data=json.dumps(out, ensure_ascii=False)))

    def publish_robot_status(self):
        """웹 표시용: {"robot1": {"task": "EXPLORING", "paused": false}, "robot2": {...}}"""
        run = self.core.run if self.core.running else None
        status = {
            r: {'task': (getattr(run, 'r1' if r == ml.ROBOT1 else 'r2') if run else 'IDLE'),
                'paused': self.core.is_paused(r)}
            for r in (ml.ROBOT1, ml.ROBOT2)}
        status[ml.ROBOT2]['queue'] = len(run.queue) if run else 0
        status[ml.ROBOT1]['held'] = self.core.r1_held()     # 후보 확인 · 보고 때문에 멈춤
        for r_ in (ml.ROBOT1, ml.ROBOT2):
            status[r_]['yielding'] = self.yielding(r_)       # 다른 로봇에게 길 양보 중
        self.robot_status_pub.publish(String(data=json.dumps(status)))

    def apply(self, cmds):
        """MissionCore 가 돌려준 명령을 ROS 동작으로 옮긴다."""
        for c in cmds:
            if c.kind == ml.STATE:
                self.get_logger().info(f'상태 → {c.value}')
                self.state_pub.publish(String(data=c.value))   # 중간 상태(VICTIM_FOUND)도 순서대로
            elif c.kind == ml.NAVIGATE:
                self.goal_purpose[c.robot] = c.value or '이동'
                goal = (c.pose, c.task, c.value or '')
                if self.yielding(c.robot):
                    self.held_goal = goal                # 양보가 끝나면 출발
                    self.event(c.robot, 'info', f'{c.value or "이동"} → {self.place(c.pose)} (대기 해제되면 출발)')
                    continue
                self.event(c.robot, 'state', f'{c.value or "이동"} → {self.place(c.pose)}')
                self.active_goal[c.robot] = goal
                self.send_goal(c.robot, *goal)
            elif c.kind == ml.CANCEL:
                if self.goal_handles[c.robot] is not None and not self.yielding(c.robot):
                    self.event(c.robot, 'warn', f'{self.goal_purpose[c.robot]} 이동 취소')
                self.active_goal[c.robot] = None
                if self.yielding(c.robot):
                    self.held_goal = None                # 양보 끝나도 다시 갈 곳 없음
                    self.side_token[c.robot] = None
                self.cancel_goal(c.robot)
            elif c.kind == ml.REPORT:
                self.send_report(c.value)
            elif c.kind == ml.SAVE:
                reason = c.value['end_reason']
                self.record('MISSION_END', c.value['mission_id'], record=c.value)
                try:
                    path = save_record(c.value, self.log_dir)
                    self.event('', 'ok' if reason == 'COMPLETED' else 'warn',
                               f'임무 종료 ({reason}), 결과 저장: {path}')
                except OSError as e:
                    self.event('', 'error', f'임무 종료 ({reason}), 결과 저장 실패: {e}')
        if self.core.running and self.core.run.r2 == 'DELIVERING' and not self.delivering:
            self.start_delivery()
        if cmds:
            self.publish_robot_status()

    # ================================================== 1. 시작 · 초기화
    def on_start(self, _req, res):
        """출동 요청. success=True 는 '접수'(INITIALIZING 시작)이고, 준비 완료는 /mission/state 로 알린다."""
        if self.core.running or self.core.preparing:
            res.success, res.message = False, f'이미 진행 중입니다 ({self.core.state})'
            return res
        missing = [name for name, ok in self.readiness() if not ok]
        if missing:
            res.success, res.message = False, '출동 불가 — 준비 안 됨: ' + ', '.join(missing)
            self.event('', 'error', res.message)
            self.publish_readiness()
            return res
        self.run_token += 1
        self.apply(self.core.prepare())
        self.event('', 'info', '출동 요청 접수: 초기화 중'
                   + (f' (서비스 {len(self.reset_names)}개)' if self.reset_names else ''))
        self.reset_step(0, self.run_token, self.begin_mission, self.abort_start)
        res.success = True
        res.message = '출동 요청 접수: 초기화 중 (끝나면 상태가 정찰로봇 출동으로, 실패하면 오류로 바뀝니다)'
        return res

    def reset_step(self, i, token, on_ok, on_fail):
        """초기화 서비스를 하나씩 순서대로 부른다. 모두 성공하면 on_ok(token), 실패하면 on_fail(이유)."""
        if token != self.run_token:
            return
        if i >= len(self.reset_names):
            on_ok(token)
            return
        name = self.reset_names[i]
        client = self.reset_clients[name]
        if not client.service_is_ready():
            on_fail(f'초기화 서비스 {name} 없음')
            return
        future = client.call_async(Trigger.Request())
        timer = None

        def on_timeout():
            self.destroy_timer(timer)
            if not future.done():
                future.cancel()
                on_fail(f'초기화 서비스 {name} 응답 없음 ({self.reset_timeout_s:.0f} s)')

        def on_done(f):
            self.destroy_timer(timer)
            if f.cancelled() or token != self.run_token:
                return
            r = f.result()
            if r is None or not r.success:
                on_fail(f'초기화 실패 {name}: {getattr(r, "message", "")}')
            else:
                self.reset_step(i + 1, token, on_ok, on_fail)

        timer = self.create_timer(self.reset_timeout_s, on_timeout)
        future.add_done_callback(on_done)

    def abort_start(self, reason):
        self.event('', 'error', f'출동 준비 실패: {reason}')
        self.apply(self.core.prepare_failed(reason))

    def begin_mission(self, token):
        if token != self.run_token or not self.core.preparing:
            return
        self.known_victims = []
        mission_id = make_mission_id()
        order, total = self.explore_order()
        how = ('랜덤 첫 방 + 최단 동선' if self.explore_random else '최단 동선') if self.explore_optimize \
            else ('랜덤' if self.explore_random else '')
        self.record('MISSION_START', mission_id, time_limit_s=self.core.cfg.time_limit_s,
                    estimated_tour_m=None if total is None else round(total, 1),
                    explore_order=[self.place_names.get((w.x, w.y), f'({w.x:.1f}, {w.y:.1f})') for w in order])
        self.event('', 'state', f'임무 시작 {mission_id}, 제한 {self.core.cfg.time_limit_s:.0f} s')
        self.event(ml.ROBOT1, 'info', f'탐색 순서{f" ({how})" if how else ""}: '
                   + ' → '.join(self.place_names.get((w.x, w.y), f'({w.x:.1f}, {w.y:.1f})')
                                for w in order))
        if total is not None:
            self.event(ml.ROBOT1, 'info', f'예상 탐색 동선 {total:.0f} m (기지 출발 · 복귀 포함)')
        self.apply(self.core.start(self.now(), mission_id, order))

    def explore_order(self):
        """이번 임무의 탐색 순서. explore_optimize 면 첫 방만 고르고 나머지는 기지 복귀까지 최단 동선."""
        wps = list(self.core.cfg.waypoints)
        if not self.explore_optimize or len(wps) < 2:
            if self.explore_random:
                self.rng.shuffle(wps)
            return wps, None
        first = self.rng.randrange(len(wps)) if self.explore_random else 0
        d = self.distance_table()
        idx = tour.best_order(first, len(wps), d, len(wps))
        total = d[len(wps)][first] + tour.tour_length(idx, d, len(wps))
        return [wps[i] for i in idx], total

    def distance_table(self):
        """탐색 지점 + 정찰로봇 기지 사이 지도 경로 거리표. 지도가 바뀌었을 때만 다시 계산한다 (병원 지도 약 3 s)."""
        grid = self.grid
        if self.tour_cache is not None and self.tour_cache[0] is grid:
            return self.tour_cache[1]
        t0 = time.perf_counter()
        home = self.core.cfg.robot1_home
        pts = [(w.x, w.y) for w in self.core.cfg.waypoints] + [(home.x, home.y)]
        dist = tour.straight
        if grid is not None:
            try:
                dist = tour.path_distance(grid, self.explore_inflation)
            except Exception as e:          # noqa: BLE001  지도 문제면 직선 거리로라도 돈다
                self.get_logger().warn(f'경로 거리 계산 실패, 직선 거리 사용: {e}')
        self.tour_cache = (grid, tour.distance_matrix(pts, dist))
        self.get_logger().info(f'탐색 동선 거리표 계산 {(time.perf_counter() - t0) * 1000:.0f} ms'
                               f' ({"지도 경로" if grid is not None else "직선"})')
        return self.tour_cache[1]

    def on_stop(self, _req, res):
        self.run_token += 1
        if self.core.preparing:
            self.event('', 'warn', '관제 정지: 출동 준비 취소')
            self.apply(self.core.cancel_prepare())
            res.success, res.message = True, '출동 준비(초기화)를 취소했습니다'
            return res
        if not self.core.running:
            res.success, res.message = False, '진행 중인 임무가 없습니다'
            return res
        self.event('', 'warn', '관제 정지: 전체 임무 정지')
        self.apply(self.core.stop(self.now()))
        res.success, res.message = True, '임무를 정지했습니다'
        return res

    def on_reset(self, _req, res):
        """테스트용 초기화: 임무를 멈추고(진행 중이면 기록 저장) IDLE, 로봇을 시작 위치로 되돌린다."""
        self.run_token += 1          # 초기화 중이던 출동, 늦게 오는 결과 모두 무시
        self.delivering = False
        self.known_victims = []
        was = self.core.state
        self.event('', 'warn', f'초기화: {was} → IDLE')
        self.apply(self.core.reset(self.now()))
        self.publish_state()
        self.reset_step(
            0, self.run_token,
            lambda _t: self.event('', 'ok', '초기화 완료: 로봇 시작 위치 복귀'),
            lambda why: self.event('', 'error', f'초기화 중 로봇 복귀 실패: {why}'))
        res.success = True
        res.message = (f'초기화: {was} → IDLE'
                       + (f', 로봇 복귀 {len(self.reset_names)}건 요청' if self.reset_names else ''))
        return res

    def on_robot_start(self, robot, req, res):
        """로봇별 출동. 임무 전이면 정찰로봇 출동 = 임무 시작. 정지했던 로봇은 하던 일을 이어서 한다."""
        if robot == ml.ROBOT1 and not self.core.running:
            return self.on_start(req, res)
        res.success, res.message, cmds = self.core.resume_robot(robot, self.now())
        if not self.core.running and robot == ml.ROBOT2:
            res.message = '임무 진행 중이 아닙니다 (정찰로봇 출동 먼저)'
        self.event(robot, 'info' if res.success else 'warn', f'출동 요청: {res.message}')
        self.apply(cmds)
        self.publish_robot_status()
        return res

    def on_robot_stop(self, robot, res):
        res.success, res.message, cmds = self.core.pause_robot(robot, self.now())
        self.event(robot, 'warn' if res.success else 'info', f'정지 요청: {res.message}')
        self.apply(cmds)
        self.publish_robot_status()
        return res

    # ======================================================== 11. 시간 제한
    def on_tick(self):
        if self.core.running:
            was_up = self.core.time_up
            cmds = self.core.tick(self.now())
            if was_up and not self.core.running:
                self.event('', 'error', f'복귀 제한 {self.core.cfg.return_timeout_s:.0f} s 초과 → '
                                        '기지에 못 온 로봇은 그 자리 정지, 결과 저장')
            if self.core.time_up and not was_up:
                self.event('', 'warn', f'제한 시간 {self.core.cfg.time_limit_s:.0f} s 경과 → 새 후보 · 지원은 받지 않고 '
                                       '두 로봇 모두 기지로 복귀 (도착하면 임무 종료 · 저장)')
            self.apply(cmds)

    # ============================================ ③④⑨⑩ 후보 → 사람 확정 → 보고
    def path_distance(self, x, y):
        home = self.core.cfg.robot1_home
        return math.hypot(x - home.x, y - home.y)   # TODO: 6번(승훈님) 경로 거리로 교체

    def on_candidate(self, msg):
        """③ /victim/candidate. 같은 id 는 한 번만 받는다 (core 가 거른다)."""
        if not self.core.running:
            self.get_logger().warn(f'후보 {msg.id} 수신: 임무 진행 중이 아니라 무시 ({self.core.state})',
                                   throttle_duration_sec=5.0)
            return
        if msg.pose.header.frame_id not in ('', 'map'):
            self.get_logger().warn(f'후보 {msg.id}: frame_id {msg.pose.header.frame_id} 무시 (map 기대)',
                                   throttle_duration_sec=5.0)
            return
        x, y = msg.pose.pose.position.x, msg.pose.pose.position.y
        dist = self.path_distance(x, y)
        cmds = self.core.on_candidate(msg.id, x, y, float(msg.confidence), dist, self.now())
        if not cmds:
            return                                   # 이미 아는 후보
        self.record('CANDIDATE', id=int(msg.id), x=x, y=y, confidence=float(msg.confidence),
                    source=msg.source, path_distance=dist)
        t = self.core.cfg.confirm_timeout_s
        auto = (f', {t:.0f}초 안에 판단 없으면 {"자동 지원" if self.core.cfg.confirm_timeout_action == ml.SUPPORT else "자동 취소"}'
                if t > 0 else '')
        self.event(ml.ROBOT1, 'victim',
                   f'후보 {msg.id} 발견 ({x:.1f}, {y:.1f}), 신뢰도 {msg.confidence:.2f}'
                   f'{" · " + msg.source if msg.source else ""} → 관제 판단 대기 (지원/취소){auto}')
        if self.core.r1_held():
            self.event(ml.ROBOT1, 'warn', '후보 확인을 위해 탐색 정지')
        self.apply(cmds)

    DECISION_CODES = {ConfirmVictim.Request.SUPPORT: ml.SUPPORT, ConfirmVictim.Request.CANCEL: ml.CANCEL_VICTIM}

    def on_confirm(self, req, res):
        """④ /confirm_victim: 관제사 판단."""
        decision = self.DECISION_CODES.get(req.decision)
        if decision is None:
            res.success, res.message = False, f'decision 은 0(지원)·1(취소): {req.decision}'
            return res
        res.success, res.message, cmds = self.core.confirm(req.id, decision, self.now())
        self.event('', 'state' if res.success else 'warn', f'관제 판단: {res.message}')
        self.apply(cmds)
        return res

    def send_report(self, rep):
        """⑨ /report_victim → 관제 UI. 답(또는 시간 초과)이 오면 report_acked → ⑩ 탐색 재개."""
        cid, run = rep['id'], self.run_token
        self.record('REPORT', report=rep)
        kind = 'ok' if rep['support'] else 'info'
        self.event(ml.ROBOT2 if rep['support'] else '', kind,
                   f'보고: 후보 {cid} {rep["decision"]} — {rep["support_reason"]}')
        done = {'v': False}

        def ack(note):
            if done['v'] or run != self.run_token:
                return
            done['v'] = True
            if note:
                self.event('', 'warn', f'보고 {cid}: {note} → 그대로 진행')
            if self.core.r1_held() and cid in self.core.run.holds and len(self.core.run.holds) == 1:
                self.event(ml.ROBOT1, 'info', '탐색 재개')
            self.apply(self.core.report_acked(cid, self.now()))

        if not self.report_client.service_is_ready():
            ack('관제 UI 의 /report_victim 서버 없음')
            return
        req = ReportVictim.Request()
        req.id = cid
        req.position.x, req.position.y = float(rep['x']), float(rep['y'])
        req.path_distance = float(rep['path_distance'] or 0.0)
        req.decision = rep['decision']
        req.support = bool(rep['support'])
        req.support_reason = rep['support_reason']
        req.found_at = self.to_time_msg(rep['found_at'])
        req.decided_at = self.to_time_msg(rep['decided_at'])
        timer = None

        def on_timeout():
            self.destroy_timer(timer)
            ack(f'관제 UI 응답 없음 ({self.report_timeout_s:.0f} s)')

        def on_done(f):
            self.destroy_timer(timer)
            r = f.result()
            ack('' if r is not None and r.ok else f'관제 UI 가 거절: {getattr(r, "message", "")}')

        timer = self.create_timer(self.report_timeout_s, on_timeout)
        self.report_client.call_async(req).add_done_callback(on_done)

    @staticmethod
    def to_time_msg(t):
        msg = TimeMsg()
        msg.sec = int(t)
        msg.nanosec = int((t - int(t)) * 1e9)
        return msg

    # =================================================== 7. 신규 조난자 → 판단
    def on_victims(self, msg):
        if not self.core.running:
            if msg.poses:
                self.get_logger().warn(
                    f'/victims {len(msg.poses)}명 수신했지만 임무 진행 중이 아니라 무시합니다 '
                    f'(상태 {self.core.state}, 출동 후에 보내야 함)', throttle_duration_sec=5.0)
            return
        if msg.header.frame_id not in ('', 'map'):
            self.get_logger().warn(f'/victims frame_id {msg.header.frame_id} 무시 (map 기대)',
                                   throttle_duration_sec=5.0)
            return
        home = self.core.cfg.robot1_home
        for pose in msg.poses:
            x, y = pose.position.x, pose.position.y
            if any(math.hypot(x - vx, y - vy) < self.merge_radius for _, vx, vy in self.known_victims):
                continue
            vid = len(self.known_victims) + 1
            self.known_victims.append((vid, x, y))
            distance = math.hypot(x - home.x, y - home.y)   # TODO: 6번 경로 거리로 교체
            self.get_logger().info(f'신규 요구조자 {vid}: ({x:.1f}, {y:.1f}), 거리 {distance:.1f} m')
            cmds = self.core.on_victim(vid, x, y, distance, self.now())
            v = self.core.run.victims.get(vid) if self.core.run else None
            if v is not None:
                self.event(ml.ROBOT1, 'victim',
                           f'요구조자 {vid} 발견 ({x:.1f}, {y:.1f}), 거리 {distance:.1f} m → 보급로봇 지원')
                if v.decision == 'SUPPORT' and v in self.core.run.queue:
                    self.event(ml.ROBOT2, 'info',
                               f'요구조자 {vid} 대기열에 추가 (대기 {len(self.core.run.queue)}명)')
            self.apply(cmds)

    # ==================================================== 8. 출동 · 이동 제어 (/robot_task)
    TASK_CODES = {ml.EXPLORE: RobotTask.Goal.EXPLORE, ml.SUPPORT_TASK: RobotTask.Goal.SUPPORT,
                  ml.RETURN: RobotTask.Goal.RETURN}

    def send_goal(self, robot, pose, task=None, label=''):
        self.goal_tokens[robot] += 1
        token = self.goal_tokens[robot]
        run = self.run_token
        args = (robot, pose, task, label, token, run)
        if self.task_client.server_is_ready():
            self._send(*args)
        else:
            self.wait_then_send(*args)

    def wait_then_send(self, robot, pose, task, label, token, run):
        deadline = self.now() + self.server_wait_s
        timer = None

        def poll():
            if token != self.goal_tokens[robot] or run != self.run_token:
                self.destroy_timer(timer)
            elif self.task_client.server_is_ready():
                self.destroy_timer(timer)
                self._send(robot, pose, task, label, token, run)
            elif self.now() > deadline:
                self.destroy_timer(timer)
                self.apply(self.core.fail(self.now(), '로봇 작업 서버(/robot_task) 응답 없음'))

        timer = self.create_timer(0.2, poll)

    def _send(self, robot, pose, task, label, token, run):
        goal = RobotTask.Goal()
        goal.robot = robot
        goal.task = self.TASK_CODES.get(task, RobotTask.Goal.EXPLORE)
        goal.label = label
        goal.target.header.frame_id = 'map'
        goal.target.header.stamp = self.get_clock().now().to_msg()
        goal.target.pose.position.x = pose.x
        goal.target.pose.position.y = pose.y
        goal.target.pose.orientation.z = math.sin(pose.yaw / 2.0)
        goal.target.pose.orientation.w = math.cos(pose.yaw / 2.0)

        def stale():
            return token != self.goal_tokens[robot] or run != self.run_token

        def on_accept(f):
            handle = f.result()
            if stale():
                if handle.accepted:
                    handle.cancel_goal_async()    # 수락 전에 취소된 목표: 서버에서도 멈춤
                return
            if not handle.accepted:
                self.route_result(robot, token, False, '로봇 작업 서버가 거절')
                return
            self.goal_handles[robot] = handle
            handle.get_result_async().add_done_callback(on_done)

        def on_done(f):
            if stale():
                return
            self.goal_handles[robot] = None
            r = f.result()
            ok = r.status == GoalStatus.STATUS_SUCCEEDED and r.result.success
            self.route_result(robot, token, ok, r.result.message,
                           f'{r.result.distance_traveled:.1f} m, {r.result.elapsed_s:.0f} s')

        self.task_client.send_goal_async(goal).add_done_callback(on_accept)

    def yielding(self, robot):
        return self.traffic.holder == robot

    def route_result(self, robot, token, success, why='', moved=''):
        """비켜서기 이동의 결과는 관제 로직에 넘기지 않는다 (그 자리에서 양보 끝을 기다림)."""
        if token == self.side_token[robot]:
            self.side_token[robot] = None
            self.event(robot, 'info' if success else 'warn',
                       '비켜서기 완료, 대기 중' if success else f'비켜서기 실패 ({why}) → 그 자리에서 대기')
            return
        self.active_goal[robot] = None
        self.on_result(robot, success, why, moved)

    def on_result(self, robot, success, why='', moved=''):
        purpose = self.goal_purpose[robot]
        extra = f' ({moved})' if moved else ''
        if success:
            self.event(robot, 'ok', f'{purpose} 도착{extra}')
        else:
            self.event(robot, 'warn', f'{purpose} 이동 실패: {why or "막힘 · 경로 없음"}{extra}')
        if robot == ml.ROBOT1:
            self.apply(self.core.on_robot1_result(success, self.now()))
        else:
            self.apply(self.core.on_robot2_result(success, self.now()))
            if self.core.running and self.core.run.r2 == 'RETURN_FAILED':
                waiting = len(self.core.run.queue)
                self.event(ml.ROBOT2, 'error', '기지 복귀 실패 (재시도 포함) → 물자를 못 받아 다음 지원은 보류'
                           + (f' (대기 {waiting}명)' if waiting else '') + '. 보급로봇 출동을 누르면 복귀 재시도')

    def cancel_goal(self, robot):
        self.goal_tokens[robot] += 1
        handle = self.goal_handles[robot]
        self.goal_handles[robot] = None
        if handle is not None:
            handle.cancel_goal_async()

    def start_delivery(self):
        """보급로봇 도착 → 물자 내려놓기. 서비스가 없으면 delivery_wait_s 만큼 기다린 것으로 대신."""
        self.delivering = True
        run = self.run_token
        finished = {'v': False}

        def done(success, note=''):
            # 이전 임무(초기화 · 정지 전)의 늦은 응답은 지금 임무의 전달 상태를 건드리지 않는다
            if finished['v'] or run != self.run_token:
                return
            finished['v'] = True
            self.delivering = False
            self.event(ml.ROBOT2, 'ok' if success else 'error',
                       f'물자 전달 {"완료" if success else "실패"}{note}')
            self.apply(self.core.on_delivery_done(success, self.now()))

        if self.drop_client is not None and self.drop_client.service_is_ready():
            limit = None

            def on_limit():
                self.destroy_timer(limit)
                done(False, f' (응답 없음 {self.delivery_timeout_s:.0f} s)')

            def on_resp(f):
                self.destroy_timer(limit)
                done(bool(f.result() and f.result().success))

            limit = self.create_timer(self.delivery_timeout_s, on_limit)
            self.drop_client.call_async(Trigger.Request()).add_done_callback(on_resp)
            return
        timer = None

        def after_wait():
            self.destroy_timer(timer)
            done(True)

        timer = self.create_timer(self.delivery_wait_s, after_wait)


def main():
    rclpy.init()
    node = MissionFsmNode()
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
