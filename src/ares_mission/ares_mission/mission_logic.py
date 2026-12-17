"""임무 상태 머신 핵심 (ROS 없음). 담당 기능: 1 시작, 7 지원 판단, 8 출동/대기, 11 시간 제한 종료.

사용법
    core = MissionCore(config)
    cmds = core.start(now, mission_id)          # 이벤트를 넣으면
    for c in cmds: ...                          # 해야 할 일(Command) 목록이 나온다

이벤트: start · stop · reset · fail · tick(시간) · on_robot1_result · on_robot2_result
        · on_delivery_done · on_candidate · confirm · report_acked (후보 → 사람 확정 → 보고)
        · on_victim (확정 없이 바로 판단, 테스트·호환용) · pause_robot · resume_robot
명령:   STATE(상태 발행) · NAVIGATE(로봇 이동, task: EXPLORE/SUPPORT/RETURN) · CANCEL(이동 취소)
        · SAVE(결과 저장) · REPORT(⑨ 최종 보고 → 관제 UI, 답을 받으면 report_acked)

후보 흐름 (아키텍처 ③④⑨⑩)
    on_candidate → 확정 대기 목록 + 정찰로봇 탐색 멈춤(hold) → confirm(지원·취소, 또는 시간 초과 자동)
    → 관제사 지원(보급로봇 출동) · 취소 → REPORT → report_acked → 대기 중인 후보가 없으면 정찰로봇 탐색 재개

시간(now)은 초 단위 숫자다. ROS 노드는 시뮬레이션 시간(/clock)을 넣는다.
상태 값은 ares_mission.mission_states 를 그대로 쓴다 (관제 웹과 같은 정의).
"""

import math
from collections import deque
from dataclasses import dataclass, field

from ares_mission import mission_states as ms


# ---------------------------------------------------------------- 명령 종류
STATE = 'STATE'          # value: 새 임무 상태
NAVIGATE = 'NAVIGATE'    # robot, pose
CANCEL = 'CANCEL'        # robot
SAVE = 'SAVE'            # value: 결과 기록(dict)
REPORT = 'REPORT'        # value: 최종 보고(dict) → /report_victim

# NAVIGATE 의 작업 종류 (ares_interfaces/action/RobotTask 와 같은 이름)
EXPLORE = 'EXPLORE'
SUPPORT_TASK = 'SUPPORT'
RETURN = 'RETURN'

# 관제사 판단 (ares_interfaces/srv/ConfirmVictim): 지원 → 보급로봇 출동, 취소 → 기록만.
# (거리 기준 자동 판단은 쓰지 않는다: 보급로봇 출동은 사람이 정한다)
SUPPORT = 'SUPPORT'
CANCEL_VICTIM = 'CANCEL'
DECISIONS = (SUPPORT, CANCEL_VICTIM)
_DECISION_LABEL = {SUPPORT: 'SUPPORT', CANCEL_VICTIM: 'CANCELLED'}

ROBOT1 = 'robot1'
ROBOT2 = 'robot2'
LABEL = {ROBOT1: '정찰로봇', ROBOT2: '보급로봇'}

# 끝난 상태: 이벤트를 무시하고 start 만 받는다
TERMINAL = (ms.IDLE, ms.DONE, ms.ERROR)
# 임무가 아직 시작되지 않은 상태 (끝난 상태 + 출동 준비 중)
NOT_RUNNING = TERMINAL + (ms.INITIALIZING,)


@dataclass(frozen=True)
class Pose2D:
    x: float
    y: float
    yaw: float = 0.0


@dataclass(frozen=True)
class Command:
    kind: str
    robot: str = None
    pose: Pose2D = None
    value: object = None
    task: str = None         # NAVIGATE 일 때 EXPLORE / SUPPORT / RETURN


@dataclass
class MissionConfig:
    waypoints: list                      # 정찰로봇 탐색 좌표 [Pose2D]
    robot1_home: Pose2D
    robot2_home: Pose2D
    time_limit_s: float = 180.0          # 11번 제한 시간 [s]
    approach_distance: float = 0.8       # 요구조자 앞 몇 m 에서 멈출지
    max_retries: int = 1                 # 이동 실패 시 재시도 횟수
    confirm_timeout_s: float = 15.0      # 이 시간 안에 사람 판단이 없으면 자동 처리 (0 이하: 끝까지 기다림)
    confirm_timeout_action: str = SUPPORT   # 자동 처리: SUPPORT(자동 지원) 또는 CANCEL(자동 취소)
    pause_search_on_candidate: bool = True  # 후보가 나오면 정찰로봇 탐색을 멈추고 보고 후 재개 (⑩)
    return_timeout_s: float = 120.0      # 제한 시간 뒤 기지 복귀를 기다리는 최대 시간. 넘으면 그 자리 정지 + 저장
    robot2_enabled: bool = True          # False: 보급로봇 없이 (정찰로봇 1대 시험). 지원 판단은 기록만, 출동 없음


@dataclass
class Victim:
    victim_id: int
    x: float
    y: float
    path_distance: float
    decision: str
    found_at: float
    result: str = 'PENDING'   # PENDING · DELIVERED · FAILED · CANCELLED(관제 취소) · EXPIRED(판단 전 임무 종료) · NO_ROBOT2(보급로봇 없이 시험)
    confirm: str = None       # 관제 판단: SUPPORT · CANCELLED · AUTO_SUPPORT · AUTO_CANCELLED · EXPIRED (None: 판단 없이 지원)
    confidence: float = None
    decided_at: float = None
    victim_no: int = None     # 사람이 승인(지원)한 요구조자 순번 (1, 2, 3, ...; 취소/만료는 None)

    def to_dict(self):
        return {
            'id': self.victim_id, 'victim_no': self.victim_no, 'x': self.x, 'y': self.y,
            'path_distance': self.path_distance, 'decision': self.decision,
            'found_at': self.found_at, 'result': self.result,
            'confirm': self.confirm, 'confidence': self.confidence, 'decided_at': self.decided_at,
        }


@dataclass
class Candidate:
    """확정을 기다리는 후보 (VictimCandidate)."""
    cid: int
    x: float
    y: float
    confidence: float
    path_distance: float
    found_at: float


def approach_goal(victim, from_pose, distance):
    """from_pose 에서 요구조자 쪽으로 가되 distance(m) 앞에서 멈추고, 요구조자를 바라보는 자세."""
    dx, dy = victim.x - from_pose.x, victim.y - from_pose.y
    d = math.hypot(dx, dy)
    if d < 1e-6:
        return Pose2D(from_pose.x, from_pose.y, from_pose.yaw)
    yaw = math.atan2(dy, dx)
    if d <= distance:
        return Pose2D(from_pose.x, from_pose.y, yaw)
    r = (d - distance) / d
    return Pose2D(from_pose.x + dx * r, from_pose.y + dy * r, yaw)


@dataclass
class _Run:
    """임무 1회분의 상태. start 때마다 새로 만든다 (1번 초기화)."""
    mission_id: str
    start_time: float
    wp_index: int = 0
    wp_retries: int = 0
    reached_any: bool = False
    r1: str = 'EXPLORING'        # EXPLORING · RETURNING · HOME
    r2: str = 'HOME'             # HOME · IDLE · DISPATCHING · DELIVERING · RETURNING · RETURN_FAILED
    r2_pose: Pose2D = None
    waypoints: list = field(default_factory=list)   # 이번 임무의 탐색 순서
    return_failed: dict = field(default_factory=lambda: {ROBOT1: False, ROBOT2: False})
    pending: dict = field(default_factory=dict)     # cid → Candidate (확정 대기)
    holds: set = field(default_factory=set)         # 정찰로봇 탐색을 멈추게 하는 후보 (확정·보고 대기)
    paused: dict = field(default_factory=lambda: {ROBOT1: False, ROBOT2: False})   # 로봇별 정지
    r2_retries: int = 0
    current: Victim = None
    queue: deque = field(default_factory=deque)
    victims: dict = field(default_factory=dict)
    approved_seq: int = 0        # 승인(지원)된 요구조자 순번 카운터 (1부터 시작)
    end_time: float = None
    end_reason: str = None
    time_up_at: float = None     # 11번 제한 시간이 된 시각. 이후엔 새 일을 받지 않고 두 로봇 모두 기지로 복귀만


class MissionCore:

    def __init__(self, config):
        if config.time_limit_s <= 0:
            raise ValueError('time_limit_s 는 0보다 커야 합니다')
        self.cfg = config
        self.state = ms.IDLE
        self.run = None
        self.error_reason = None

    @property
    def running(self):
        return self.state not in NOT_RUNNING

    @property
    def preparing(self):
        return self.state == ms.INITIALIZING

    # ====================================================== 1. 출동 준비 (초기화)
    def prepare(self):
        """출동 요청 접수 → INITIALIZING. 초기화가 끝나면 start, 실패하면 prepare_failed."""
        if self.running or self.preparing:
            return []
        self.state = ms.INITIALIZING
        return [Command(STATE, value=ms.INITIALIZING)]

    def prepare_failed(self, reason):
        """초기화 실패 → ERROR (다시 출동할 수 있다). 임무가 시작되지 않았으므로 기록은 없다."""
        if not self.preparing:
            return []
        self.state = ms.ERROR
        self.error_reason = reason
        return [Command(STATE, value=ms.ERROR)]

    def cancel_prepare(self):
        """초기화 중 정지·초기화 버튼 → IDLE."""
        if not self.preparing:
            return []
        self.state = ms.IDLE
        return [Command(STATE, value=ms.IDLE)]

    # ============================================================ 1. 시작
    def start(self, now, mission_id, waypoints=None):
        """waypoints: 이번 임무의 탐색 순서 (노드가 섞어서 넘긴다). 없으면 설정 순서 그대로."""
        if self.running:
            return []
        self.error_reason = None
        wps = list(self.cfg.waypoints if waypoints is None else waypoints)
        self.run = _Run(mission_id=mission_id, start_time=now, r2_pose=self.cfg.robot2_home,
                        waypoints=wps)
        cmds = [Command(STATE, value=ms.DISPATCH_R1)]
        self.state = ms.DISPATCH_R1
        if wps:
            cmds.append(self._nav_explore())
        else:
            self.run.r1 = 'HOME'
            cmds += self._maybe_finish(now)
        return cmds

    # ============================================== 정지 · 오류 · 11. 시간 제한
    def stop(self, now):
        """관제 정지 버튼: 모두 멈추고 IDLE."""
        return self._end(now, ms.IDLE, 'STOPPED') if self.running else []

    def reset(self, now):
        """테스트용 초기화: 진행 중이면 정지(기록 저장) 후, 끝난 임무도 지우고 IDLE 로 되돌린다."""
        cmds = self.stop(now)
        self.run = None
        self.error_reason = None
        if self.state != ms.IDLE:
            self.state = ms.IDLE
            cmds.append(Command(STATE, value=ms.IDLE))
        return cmds

    # ============================================== 로봇별 정지 · 출동 (8번)
    def pause_robot(self, robot, now):
        """한 로봇만 그 자리에 멈춘다. 임무와 시간은 계속 간다. 반환 (성공, 메시지, 명령)."""
        if not self.running:
            return False, '진행 중인 임무가 없습니다', []
        if self.run.paused[robot]:
            return False, f'{LABEL[robot]}는 이미 정지 상태입니다', []
        self.run.paused[robot] = True
        what = self.run.r1 if robot == ROBOT1 else self.run.r2
        if robot == ROBOT2 and what == 'DELIVERING':
            return True, '보급로봇: 물자 전달을 마친 뒤 대기합니다', []
        return True, f'{LABEL[robot]} 정지 ({what})', [Command(CANCEL, robot)]

    def resume_robot(self, robot, now):
        """정지했던 로봇이 하던 일을 이어서 한다. 반환 (성공, 메시지, 명령)."""
        if not self.running:
            return False, '진행 중인 임무가 없습니다', []
        run = self.run
        if robot == ROBOT2 and run.r2 == 'RETURN_FAILED' and not run.paused[robot]:
            run.r2 = 'RETURNING'
            run.r2_retries = 0
            return True, '보급로봇: 기지 복귀를 다시 시도합니다', [self._nav_home(ROBOT2)] + self._refresh_state()
        if not run.paused[robot]:
            if robot == ROBOT2 and run.r2 in ('HOME', 'IDLE') and not run.queue:
                return False, '보급로봇: 대기 중인 지원 요청이 없습니다', []
            return False, f'{LABEL[robot]}는 이미 움직이는 중입니다', []
        run.paused[robot] = False
        cmds = []
        if robot == ROBOT1:
            if run.r1 == 'EXPLORING' and run.holds:
                return True, '정찰로봇: 후보 확인·보고가 끝나면 탐색을 다시 시작합니다', self._refresh_state()
            if run.r1 == 'EXPLORING':
                cmds.append(self._nav_explore())
            elif run.r1 == 'RETURNING':
                cmds.append(self._nav_home(ROBOT1))
            what = run.r1
        else:
            if run.r2 == 'DISPATCHING':
                cmds.append(self._nav_victim())
            elif run.r2 in ('RETURNING', 'RETURN_FAILED'):
                run.r2 = 'RETURNING'
                run.r2_retries = 0
                cmds.append(self._nav_home(ROBOT2))
            else:
                cmds += self._dispatch_next()
            what = run.r2
        cmds += self._maybe_finish(now)
        cmds += self._refresh_state()
        return True, f'{LABEL[robot]} 재출동 ({what})', cmds

    def is_paused(self, robot):
        return bool(self.running and self.run.paused[robot])

    def fail(self, now, reason):
        """로봇 서버 응답 없음 등 진행 불가."""
        return self._end(now, ms.ERROR, f'ERROR: {reason}') if self.running else []

    def tick(self, now):
        if not self.running:
            return []
        if self.run.time_up_at is not None:      # 시간 초과 후 복귀 중
            if now - self.run.time_up_at >= self.cfg.return_timeout_s:
                return self._return_timeout(now)
            return []
        if now - self.run.start_time >= self.cfg.time_limit_s:
            return self._time_up(now)
        return self._auto_decide(now)

    def _past_limit(self, now):
        """타이머(tick)가 아직 안 돌았어도 실제 경과 시간으로 제한 시간을 본다."""
        return self.run.time_up_at is None and now - self.run.start_time >= self.cfg.time_limit_s

    def _time_up(self, now):
        """제한 시간: 새 일(후보 · 지원)은 받지 않고 두 로봇 모두 기지로 복귀. 둘 다 도착하면 DONE + 저장.
        물자를 내려놓는 중이면 마저 내려놓고 복귀한다. 정지(일시정지)된 로봇은 재출동하면 복귀한다."""
        run = self.run
        run.time_up_at = now
        run.end_reason = 'TIMEOUT'
        for c in run.pending.values():          # 판단 못 받은 후보도 기록에 남긴다
            run.victims[c.cid] = Victim(c.cid, c.x, c.y, c.path_distance, 'NONE', c.found_at,
                                        result='EXPIRED', confirm='EXPIRED', confidence=c.confidence)
        run.pending.clear()
        run.holds.clear()
        for v in run.queue:                     # 아직 출발 못 한 지원
            v.result = 'CANCELLED'
        run.queue.clear()
        cmds = []
        if run.r1 in ('EXPLORING', 'IDLE'):
            run.r1 = 'RETURNING'
            run.wp_retries = 0
            if not run.paused[ROBOT1]:
                cmds.append(self._nav_home(ROBOT1))
        if run.r2 in ('DISPATCHING', 'IDLE', 'RETURN_FAILED'):
            if run.current is not None:
                run.current.result = 'CANCELLED'    # 가던 길 중단
                run.current = None
            run.r2 = 'RETURNING'
            run.r2_retries = 0
            if not run.paused[ROBOT2]:
                cmds.append(self._nav_home(ROBOT2))
        cmds += self._maybe_finish(now)
        cmds += self._refresh_state(force=True)
        return cmds

    def _return_timeout(self, now):
        """제한 시간 뒤 복귀가 return_timeout_s 안에 안 끝남 (정지된 로봇 · 막힘): 그 자리 정지 + 저장."""
        run = self.run
        if run.r1 != 'HOME':
            run.return_failed[ROBOT1] = True
        if run.r2 != 'HOME':
            run.return_failed[ROBOT2] = True
        return self._end(now, ms.DONE, 'RETURN_TIMEOUT')

    @property
    def time_up(self):
        return bool(self.running and self.run.time_up_at is not None)

    def remaining_time(self, now):
        if not self.running:
            return None
        return max(0.0, self.cfg.time_limit_s - (now - self.run.start_time))

    def _end(self, now, state, reason):
        run = self.run
        cmds = [Command(CANCEL, ROBOT1), Command(CANCEL, ROBOT2)]
        for c in run.pending.values():          # 확정 못 받은 후보도 기록에 남긴다
            run.victims[c.cid] = Victim(c.cid, c.x, c.y, c.path_distance, 'NONE', c.found_at,
                                        result='EXPIRED', confirm='EXPIRED', confidence=c.confidence)
        run.pending.clear()
        run.holds.clear()
        for v in run.victims.values():
            if v.result == 'PENDING':
                v.result = 'CANCELLED'
        run.queue.clear()
        run.current = None
        run.end_time = now
        run.end_reason = reason if run.time_up_at is None else f'TIMEOUT+{reason}'   # 복귀 중 정지 등
        self.state = state
        cmds.append(Command(STATE, value=state))
        cmds.append(Command(SAVE, value=self.record()))
        return cmds

    # ======================================================== 정찰로봇 탐색 결과
    def on_robot1_result(self, success, now):
        if not self.running or self.run.paused[ROBOT1] or self.r1_held():
            return []
        run = self.run
        cmds = []
        if run.r1 == 'EXPLORING':
            if success:
                run.wp_index += 1
                run.wp_retries = 0
                run.reached_any = True
            elif run.wp_retries < self.cfg.max_retries:
                run.wp_retries += 1
            else:
                run.wp_index += 1          # 이 좌표는 건너뛴다
                run.wp_retries = 0
            if run.wp_index < len(run.waypoints):
                cmds.append(self._nav_explore())
            else:
                run.r1 = 'IDLE'
        elif run.r1 == 'RETURNING':
            if not success and run.wp_retries < self.cfg.max_retries:
                run.wp_retries += 1        # 복귀 실패: 지금 위치에서 다시 경로를 짜서 재시도
                cmds.append(self._nav_home(ROBOT1))
            else:
                run.r1 = 'HOME'
                run.return_failed[ROBOT1] = not success
        cmds += self._maybe_finish(now)
        cmds += self._refresh_state()
        return cmds

    # ============================================ 7. 지원 (신규 요구조자)
    def on_victim(self, victim_id, x, y, path_distance, now):
        """관제 판단 없이 바로 보급로봇 지원 (테스트 · 후보 기능이 없는 탐지기 호환용)."""
        if not self.running or self.time_up or self._known(victim_id):
            return []
        if self._past_limit(now):
            return self._time_up(now)
        cmds = [Command(STATE, value=ms.VICTIM_FOUND)]
        self.state = ms.VICTIM_FOUND
        self._support(victim_id, x, y, path_distance, now, now, None, None)
        cmds += self._dispatch_next()
        cmds += self._maybe_finish(now)
        cmds += self._refresh_state(force=True)
        return cmds

    def _known(self, cid):
        return cid in self.run.victims or cid in self.run.pending

    def _support(self, cid, x, y, path_distance, found_at, now, confirm, confidence):
        """Victim 기록 + 보급로봇 대기열에 넣는다 (출동은 부르는 쪽이 _dispatch_next)."""
        self.run.approved_seq += 1
        v = Victim(cid, x, y, path_distance, SUPPORT, found_at,
                   confirm=confirm, confidence=confidence, decided_at=now,
                   victim_no=self.run.approved_seq)
        self.run.victims[cid] = v
        self.run.queue.append(v)
        return v

    # ======================================= ③④⑨⑩ 후보 → 사람 확정 → 보고 → 탐색 재개
    def on_candidate(self, cid, x, y, confidence, path_distance, now):
        """③ AI 후보 (VictimCandidate). 확정 대기 목록에 넣고, 설정에 따라 정찰로봇 탐색을 멈춘다."""
        if not self.running or self.time_up or self._known(cid):
            return []
        if self._past_limit(now):
            return self._time_up(now)
        run = self.run
        run.pending[cid] = Candidate(cid, x, y, confidence, path_distance, now)
        cmds = [Command(STATE, value=ms.VICTIM_FOUND)]
        self.state = ms.VICTIM_FOUND
        if self.cfg.pause_search_on_candidate:
            was_moving = self._r1_exploring_now()
            run.holds.add(cid)
            if was_moving:
                cmds.append(Command(CANCEL, ROBOT1))
        cmds += self._refresh_state()
        return cmds

    def confirm(self, cid, decision, now, auto=False):
        """④ 관제사 판단 (SUPPORT · CANCEL). 반환 (성공, 메시지, 명령)."""
        if decision not in DECISIONS:
            return False, f'알 수 없는 판단: {decision}', []
        if not self.running:
            return False, '진행 중인 임무가 없습니다', []
        if self.time_up:
            return False, '제한 시간이 지나 복귀 중입니다', []
        if self._past_limit(now):
            return False, '제한 시간이 지나 복귀 중입니다', self._time_up(now)
        run = self.run
        c = run.pending.pop(cid, None)
        if c is None:
            if cid in run.victims:
                return False, f'후보 {cid} 는 이미 처리됐습니다 ({run.victims[cid].confirm})', []
            return False, f'후보 {cid} 가 없습니다', []
        label = ('AUTO_' if auto else '') + _DECISION_LABEL[decision]
        cmds = []
        who = f'{self.cfg.confirm_timeout_s:g}초 판단 없음' if auto else '관제'
        if decision == CANCEL_VICTIM:
            run.victims[cid] = Victim(cid, c.x, c.y, c.path_distance, 'NONE', c.found_at,
                                      result='CANCELLED', confirm=label, confidence=c.confidence,
                                      decided_at=now)
            support, reason = False, f'{who} → 지원 취소'
        elif not self.cfg.robot2_enabled:
            run.approved_seq += 1
            run.victims[cid] = Victim(cid, c.x, c.y, c.path_distance, SUPPORT, c.found_at,
                                      result='NO_ROBOT2', confirm=label, confidence=c.confidence,
                                      decided_at=now, victim_no=run.approved_seq)
            support, reason = False, f'{who} 지원 요청 → 보급로봇 없음 (기록만)'
        else:
            self._support(cid, c.x, c.y, c.path_distance, c.found_at, now, label, c.confidence)
            ahead = len(run.queue) - 1
            support = True
            if run.r2 == 'HOME' and not run.paused[ROBOT2]:
                after = '출동'
            elif run.paused[ROBOT2]:
                after = '정지 중 → 재출동하면 출동'
            elif run.r2 == 'RETURNING':
                after = '기지에서 물자 받은 뒤 출동' + (f' (앞에 {ahead}명)' if ahead else '')
            else:
                after = f'지금 지원 마치고 기지에서 물자 받은 뒤 출동 (앞에 {ahead}명)' if ahead else \
                    '지금 지원 마치고 기지에서 물자 받은 뒤 출동'
            reason = f'{who} 지원 요청 → 보급로봇 {after}'
            cmds += self._dispatch_next()
        cmds.append(Command(REPORT, value={
            'id': cid, 'x': c.x, 'y': c.y,
            'path_distance': c.path_distance,
            'decision': label, 'support': support, 'support_reason': reason,
            'found_at': c.found_at, 'decided_at': now,
        }))
        cmds += self._maybe_finish(now)
        cmds += self._refresh_state(force=True)
        return True, f'후보 {cid}: {label} — {reason}', cmds

    def report_acked(self, cid, now):
        """⑨ 보고에 관제 UI 가 답함 (또는 답 대기 시간 초과) → 멈춘 이유가 없으면 ⑩ 탐색 재개."""
        if not self.running or cid not in self.run.holds or cid in self.run.pending:
            return []
        self.run.holds.discard(cid)
        cmds = []
        if self._r1_exploring_now():
            cmds.append(self._nav_explore())
        cmds += self._maybe_finish(now)
        cmds += self._refresh_state()
        return cmds

    def _r1_exploring_now(self):
        """정찰로봇이 지금 탐색 이동 중인가 (탐색 중 + 사용자 정지 아님 + 후보 대기 아님)."""
        run = self.run
        return run.r1 == 'EXPLORING' and not run.paused[ROBOT1] and not run.holds

    def r1_held(self):
        """후보 확인·보고 때문에 정찰로봇 탐색이 멈춰 있는가."""
        return bool(self.running and self.run.holds and self.run.r1 == 'EXPLORING')

    def _auto_decide(self, now):
        t = self.cfg.confirm_timeout_s
        if t <= 0 or not self.run.pending:
            return []
        cmds = []
        for cid, c in list(self.run.pending.items()):
            if now - c.found_at >= t:
                cmds += self.confirm(cid, self.cfg.confirm_timeout_action, now, auto=True)[2]
        return cmds

    # ============================================ 8. 지원 로봇 출동 / 대기
    def _dispatch_next(self):
        run = self.run
        if run.r2 != 'HOME' or not run.queue or run.paused[ROBOT2]:
            return []                      # 보급로봇은 기지에서 물자를 받아야 출발: 기지에 없거나 정지 중이면 대기열
        run.current = run.queue.popleft()
        run.r2 = 'DISPATCHING'
        run.r2_retries = 0
        return [self._nav_victim()]

    def _r2_goal(self):
        return approach_goal(self.run.current, self.run.r2_pose, self.cfg.approach_distance)

    def on_robot2_result(self, success, now):
        if not self.running or self.run.paused[ROBOT2]:
            return []
        run = self.run
        cmds = []
        if run.r2 == 'DISPATCHING':
            if success:
                run.r2_pose = self._r2_goal()
                run.r2 = 'DELIVERING'      # 노드가 물자 내려놓기를 요청하고 on_delivery_done 을 부른다
            elif run.r2_retries < self.cfg.max_retries:
                run.r2_retries += 1
                cmds.append(self._nav_victim())
            else:
                run.current.result = 'FAILED'
                run.current = None
                cmds += self._r2_go_home()
        elif run.r2 == 'RETURNING':
            if not success and run.r2_retries < self.cfg.max_retries:
                run.r2_retries += 1        # 복귀 실패: 지금 위치에서 다시 경로를 짜서 재시도
                cmds.append(self._nav_home(ROBOT2))
            elif not success:
                # 재시도까지 실패: 기지에 없으니 물자도 못 받았다 → 다음 지원은 출발시키지 않는다.
                # 관제가 보급로봇 출동(재출동)을 누르면 다시 복귀를 시도한다.
                run.r2 = 'RETURN_FAILED'
                run.return_failed[ROBOT2] = True
            else:
                run.r2 = 'HOME'
                run.r2_pose = self.cfg.robot2_home
                run.return_failed[ROBOT2] = False
                cmds += self._dispatch_next()  # 복귀 중에 들어온 지원 요청
        cmds += self._maybe_finish(now)
        cmds += self._refresh_state()
        return cmds

    def on_delivery_done(self, success, now):
        if not self.running or self.run.r2 != 'DELIVERING':
            return []
        run = self.run
        run.current.result = 'DELIVERED' if success else 'FAILED'
        run.current = None
        cmds = self._r2_go_home()          # 다음 지원 전에 기지에서 물자를 다시 받는다
        cmds += self._maybe_finish(now)
        cmds += self._refresh_state()
        return cmds

    def _r2_go_home(self):
        """보급로봇 지원 1건이 끝남 (전달 · 실패) → 기지로 복귀. 정지 중이면 재출동 때 복귀."""
        run = self.run
        run.r2 = 'RETURNING'
        run.r2_retries = 0
        return [] if run.paused[ROBOT2] else [self._nav_home(ROBOT2)]

    # ======================================================== 이동 명령 (value: 목적 설명)
    def _nav_explore(self):
        run = self.run
        return Command(NAVIGATE, ROBOT1, run.waypoints[run.wp_index],
                       f'탐색 {run.wp_index + 1}/{len(run.waypoints)}', EXPLORE)

    def _nav_home(self, robot):
        home = self.cfg.robot1_home if robot == ROBOT1 else self.cfg.robot2_home
        return Command(NAVIGATE, robot, home, '기지 복귀', RETURN)

    def _nav_victim(self):
        v = self.run.current
        return Command(NAVIGATE, ROBOT2, self._r2_goal(),
                       f'요구조자 {v.victim_no or v.victim_id} 물자 지원', SUPPORT_TASK)

    # ===================================================== 마무리 · 상태 계산
    def _maybe_finish(self, now):
        """정찰로봇은 탐색을 마치면 바로 복귀. 보급로봇은 탐색이 끝났고 할 일이 없으면 복귀. 둘 다 기지면 DONE."""
        run = self.run
        if not self.running:
            return []
        cmds = []
        if run.r1 == 'IDLE' and not run.paused[ROBOT1]:
            run.r1 = 'RETURNING'
            run.wp_retries = 0
            cmds.append(self._nav_home(ROBOT1))
        r2_done = run.r1 != 'EXPLORING' and not run.queue and not run.pending
        # (보급로봇 IDLE: 예전 경로 호환. 지금은 지원이 끝나면 바로 RETURNING)
        if r2_done and run.r2 == 'IDLE' and not run.paused[ROBOT2]:
            run.r2 = 'RETURNING'
            run.r2_retries = 0
            cmds.append(self._nav_home(ROBOT2))
        if (run.r1 == 'HOME' and run.r2 in ('HOME', 'RETURN_FAILED') and not run.queue and not run.pending
                and not any(run.paused.values())):          # RETURN_FAILED: 기록에 return_failed 로 남는다
            run.end_time = now
            run.end_reason = 'TIMEOUT' if run.time_up_at is not None else 'COMPLETED'
            self.state = ms.DONE
            cmds += [Command(STATE, value=ms.DONE), Command(SAVE, value=self.record())]
        return cmds

    def _derived_state(self):
        run = self.run
        if run.r2 == 'DELIVERING':
            return ms.DELIVERING
        if run.r2 == 'DISPATCHING':
            return ms.DISPATCH_R2
        if run.pending:
            return ms.VICTIM_FOUND         # 사람 확정 대기
        if run.r1 == 'EXPLORING':          # 보급로봇이 물자 받으러 복귀 중이어도 임무는 탐색 단계
            return ms.SEARCHING if run.reached_any else ms.DISPATCH_R1
        if run.r1 == 'RETURNING' or run.r2 == 'RETURNING' or run.time_up_at is not None:
            return ms.RETURNING
        return ms.SEARCHING if run.reached_any else ms.DISPATCH_R1

    def _refresh_state(self, force=False):
        if not self.running:
            return []
        new = self._derived_state()
        if new == self.state and not force:
            return []
        self.state = new
        return [Command(STATE, value=new)]

    # ============================================================ 11. 기록
    def record(self):
        run = self.run
        if run is None:
            return None
        end = run.end_time
        return {
            'mission_id': run.mission_id,
            'start_time': run.start_time,
            'end_time': end,
            'elapsed_s': None if end is None else round(end - run.start_time, 3),
            'end_reason': run.end_reason,
            'final_state': self.state,
            'time_limit_s': self.cfg.time_limit_s,
            'time_up_s': None if run.time_up_at is None else round(run.time_up_at - run.start_time, 3),
            'waypoints_total': len(run.waypoints),
            'waypoints_done': min(run.wp_index, len(run.waypoints)),
            'explore_order': [[w.x, w.y] for w in run.waypoints],
            'return_failed': [r for r, f in run.return_failed.items() if f],   # 재시도 후에도 복귀 못 한 로봇
            'victims': [v.to_dict() for v in run.victims.values()],
        }
