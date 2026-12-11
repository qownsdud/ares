"""임무 상태 머신 시나리오 (1 시작, 7 지원(관제 판단), 8 출동/대기, 11 시간 제한)."""
import os
import sys

import pytest

HERE = os.path.dirname(__file__)
sys.path.insert(0, os.path.join(HERE, '..'))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'ares_ui'))   # 공용 mission_states
from ares_mission.mission_logic import (  # noqa: E402
    CANCEL, CANCEL_VICTIM, NAVIGATE, REPORT, ROBOT1, ROBOT2, SAVE, STATE,
    SUPPORT, MissionConfig, MissionCore, Pose2D, approach_goal)
from ares_ui import mission_states as ms  # noqa: E402

WPS = [Pose2D(5, 0), Pose2D(10, 0), Pose2D(10, 5)]
HOME1, HOME2 = Pose2D(0, 0), Pose2D(0, 1)


def make(**kw):
    cfg = dict(waypoints=WPS, robot1_home=HOME1, robot2_home=HOME2, time_limit_s=180.0)
    cfg.update(kw)
    return MissionCore(MissionConfig(**cfg))


def states(cmds):
    return [c.value for c in cmds if c.kind == STATE]


def navs(cmds, robot):
    return [c.pose for c in cmds if c.kind == NAVIGATE and c.robot == robot]


def saved(cmds):
    rec = [c.value for c in cmds if c.kind == SAVE]
    return rec[0] if rec else None


# ------------------------------------------------------------------ 1. 시작
def test_start_sends_first_waypoint():
    core = make()
    cmds = core.start(0.0, 'm1')
    assert states(cmds) == [ms.DISPATCH_R1]
    assert navs(cmds, ROBOT1) == [WPS[0]]


def test_start_ignored_while_running():
    core = make()
    core.start(0.0, 'm1')
    assert core.start(1.0, 'm2') == []
    assert core.record()['mission_id'] == 'm1'


def test_reset_while_running_stops_saves_and_goes_idle():
    core = make()
    core.start(0.0, 'm1')
    cmds = core.reset(5.0)
    assert [c.robot for c in cmds if c.kind == CANCEL] == [ROBOT1, ROBOT2]
    assert saved(cmds)['end_reason'] == 'STOPPED'
    assert core.state == ms.IDLE and core.record() is None


def test_reset_after_done_goes_idle_without_save():
    core = make(waypoints=[])
    core.start(0.0, 'm1')
    core.on_robot2_result(True, 0.0)
    assert core.state == ms.DONE
    cmds = core.reset(1.0)
    assert states(cmds) == [ms.IDLE] and saved(cmds) is None
    assert core.state == ms.IDLE and core.record() is None
    assert core.reset(2.0) == []                     # 이미 IDLE 이면 할 일 없음
    assert states(core.start(3.0, 'm2'))[0] == ms.DISPATCH_R1   # 다시 출동 가능


def test_restart_after_done_resets_everything():
    core = make(waypoints=[Pose2D(5, 0)])
    core.start(0.0, 'm1')
    core.on_candidate(1, 30, 0, 0.5, 5.0, 1.0)
    core.confirm(1, CANCEL_VICTIM, 1.2)            # 관제 취소 → 지원 없음
    core.report_acked(1, 1.3)
    core.on_robot1_result(True, 2.0)               # 탐색 끝 → 복귀
    core.on_robot1_result(True, 3.0)               # 복귀 완료 → DONE
    assert core.state == ms.DONE
    core.start(10.0, 'm2')
    rec = core.record()
    assert rec['mission_id'] == 'm2' and rec['victims'] == [] and rec['waypoints_done'] == 0


# ------------------------------------------------------------ 탐색 진행
def test_exploration_then_return_then_done():
    core = make()
    core.start(0.0, 'm1')
    c = core.on_robot1_result(True, 1.0)
    assert states(c) == [ms.SEARCHING] and navs(c, ROBOT1) == [WPS[1]]
    core.on_robot1_result(True, 2.0)
    c = core.on_robot1_result(True, 3.0)           # 마지막 좌표 도착
    assert navs(c, ROBOT1) == [HOME1] and states(c) == [ms.RETURNING]
    c = core.on_robot1_result(True, 4.0)           # 복귀 도착
    assert states(c) == [ms.DONE]
    rec = saved(c)
    assert rec['end_reason'] == 'COMPLETED' and rec['waypoints_done'] == 3


def test_failed_waypoint_retried_once_then_skipped():
    core = make(max_retries=1)
    core.start(0.0, 'm1')
    c = core.on_robot1_result(False, 1.0)
    assert navs(c, ROBOT1) == [WPS[0]]             # 재시도
    c = core.on_robot1_result(False, 2.0)
    assert navs(c, ROBOT1) == [WPS[1]]             # 건너뜀


# ---------------------------------------------------------- 7. 지원 판단
def test_far_victim_dispatches_robot2():
    core = make()
    core.start(0.0, 'm1')
    c = core.on_victim(1, 25.0, 0.0, path_distance=25.0, now=5.0)
    assert states(c) == [ms.VICTIM_FOUND, ms.DISPATCH_R2]
    assert navs(c, ROBOT2) == [approach_goal(Pose2D(25, 0), HOME2, 0.8)]


def test_near_victim_is_still_supported():
    """거리 기준은 쓰지 않는다: 가까워도 보급로봇 지원."""
    core = make()
    core.start(0.0, 'm1')
    c = core.on_victim(1, 1.0, 0.0, path_distance=1.0, now=5.0)
    assert navs(c, ROBOT2)
    c = make()
    c.start(0.0, 'm1')
    assert navs(c.on_victim(1, 9, 9, path_distance=None, now=1.0), ROBOT2)   # 거리 몰라도 지원


def test_duplicate_victim_id_ignored():
    core = make()
    core.start(0.0, 'm1')
    core.on_victim(1, 25, 0, 25.0, 1.0)
    assert core.on_victim(1, 25.2, 0.1, 25.0, 2.0) == []


# -------------------------------------------------------- 8. 출동 / 대기
def test_delivery_flow_and_queue():
    core = make()
    core.start(0.0, 'm1')
    core.on_victim(1, 25, 0, 25.0, 1.0)
    c = core.on_victim(2, 30, 5, 30.0, 2.0)        # 보급로봇 출동 중 → 대기
    assert navs(c, ROBOT2) == []
    c = core.on_robot2_result(True, 3.0)           # 1번 도착
    assert states(c) == [ms.DELIVERING]
    c = core.on_delivery_done(True, 4.0)           # 1번 전달 → 물자 받으러 기지 복귀 (바로 2번으로 안 감)
    assert navs(c, ROBOT2) == [HOME2] and core.run.r2 == 'RETURNING'
    assert states(c) == [ms.SEARCHING] or states(c) == [ms.DISPATCH_R1]   # 정찰로봇은 아직 탐색 중
    c = core.on_robot2_result(True, 4.5)           # 기지 도착 → 2번 출동 (기지에서 출발)
    assert states(c) == [ms.DISPATCH_R2]
    assert navs(c, ROBOT2) == [approach_goal(Pose2D(30, 5), HOME2, 0.8)]
    core.on_robot2_result(True, 5.0)
    c = core.on_delivery_done(True, 6.0)
    assert navs(c, ROBOT2) == [HOME2]              # 마지막 지원 뒤에도 기지로
    results = [v['result'] for v in core.record()['victims']]
    assert results == ['DELIVERED', 'DELIVERED']


def test_robot2_returns_home_after_failed_support_then_takes_next():
    core = make(max_retries=0)
    core.start(0.0, 'm1')
    core.on_victim(1, 25, 0, 25.0, 1.0)
    core.on_victim(2, 30, 5, 30.0, 1.5)
    c = core.on_robot2_result(False, 2.0)          # 1번 실패 → 기지로
    assert navs(c, ROBOT2) == [HOME2]
    c = core.on_robot2_result(True, 3.0)           # 기지 도착 → 2번 출동
    assert navs(c, ROBOT2) == [approach_goal(Pose2D(30, 5), HOME2, 0.8)]


def test_robot2_paused_while_delivering_returns_on_resume():
    core = make()
    core.start(0.0, 'm1')
    core.on_victim(1, 25, 0, 25.0, 1.0)
    core.on_robot2_result(True, 2.0)
    core.pause_robot(ROBOT2, 2.5)                  # 전달 중 정지 → 전달은 마침
    assert navs(core.on_delivery_done(True, 3.0), ROBOT2) == []   # 정지 중이라 안 움직임
    _, _, c = core.resume_robot(ROBOT2, 4.0)
    assert navs(c, ROBOT2) == [HOME2]


def test_robot2_failure_retry_then_give_up():
    core = make(max_retries=1)
    core.start(0.0, 'm1')
    core.on_victim(1, 25, 0, 25.0, 1.0)
    c = core.on_robot2_result(False, 2.0)
    assert navs(c, ROBOT2)                         # 재시도
    core.on_robot2_result(False, 3.0)
    assert core.record()['victims'][0]['result'] == 'FAILED'


def test_robot1_returns_right_away_robot2_after_delivery():
    core = make(waypoints=[Pose2D(5, 0)])
    core.start(0.0, 'm1')
    core.on_victim(1, 25, 0, 25.0, 1.0)
    c = core.on_robot1_result(True, 2.0)           # 탐색 끝 → 정찰로봇은 바로 복귀
    assert navs(c, ROBOT1) == [HOME1] and navs(c, ROBOT2) == []
    assert core.state == ms.DISPATCH_R2            # 보급로봇 출동 중이 더 중요한 상태
    c = core.on_robot1_result(True, 2.5)           # 정찰로봇 기지 도착, 보급로봇은 아직
    assert core.state != ms.DONE
    core.on_robot2_result(True, 3.0)
    c = core.on_delivery_done(True, 4.0)           # 전달 끝 → 보급로봇 복귀
    assert navs(c, ROBOT2) == [HOME2] and states(c) == [ms.RETURNING]
    c = core.on_robot2_result(True, 6.0)
    assert states(c) == [ms.DONE]


def test_victim_during_return_dispatches_after_robot2_home():
    core = make(waypoints=[Pose2D(5, 0)])
    core.start(0.0, 'm1')
    core.on_victim(1, 25, 0, 25.0, 1.0)
    core.on_robot1_result(True, 2.0)
    core.on_robot2_result(True, 3.0)
    core.on_delivery_done(True, 4.0)               # 둘 다 복귀 시작
    core.on_victim(2, 40, 0, 40.0, 4.5)            # 복귀 중 새 요구조자 → 대기열
    c = core.on_robot2_result(True, 5.0)           # 보급로봇 복귀 완료 → 바로 출동
    assert navs(c, ROBOT2) == [approach_goal(Pose2D(40, 0), HOME2, 0.8)]


# -------------------------------------------------------- 11. 시간 제한
def test_timeout_at_180s_both_return_home_then_done():
    core = make()
    core.start(100.0, 'm1')
    core.on_victim(1, 25, 0, 25.0, 110.0)          # 보급로봇 지원 가는 중
    assert core.tick(279.9) == []
    c = core.tick(280.0)
    assert navs(c, ROBOT1) == [HOME1] and navs(c, ROBOT2) == [HOME2]   # 그 자리 정지가 아니라 복귀
    assert states(c) == [ms.RETURNING] and not saved(c)
    assert core.tick(281.0) == []                  # 한 번만
    assert core.on_candidate(5, 1, 1, 0.9, 1.0, 282.0) == []    # 새 후보 · 지원은 받지 않음
    assert core.on_victim(6, 1, 1, 1.0, 282.0) == []
    core.on_robot1_result(True, 290.0)             # 정찰로봇 기지
    assert core.state == ms.RETURNING
    c = core.on_robot2_result(True, 300.0)         # 보급로봇 기지 → DONE + 저장
    assert states(c) == [ms.DONE]
    rec = saved(c)
    assert rec['end_reason'] == 'TIMEOUT' and rec['time_up_s'] == 180.0 and rec['elapsed_s'] == 200.0
    assert rec['victims'][0]['result'] == 'CANCELLED'      # 가던 지원은 중단
    assert core.on_robot1_result(True, 301.0) == []    # 끝난 뒤 이벤트 무시


def test_timeout_while_delivering_finishes_drop_then_returns():
    core = make()
    core.start(0.0, 'm1')
    core.on_victim(1, 25, 0, 25.0, 1.0)
    core.on_robot2_result(True, 100.0)             # 도착 → 전달 중
    c = core.tick(180.0)
    assert navs(c, ROBOT2) == []                   # 전달 마저
    c = core.on_delivery_done(True, 182.0)
    assert navs(c, ROBOT2) == [HOME2]
    assert core.record()['victims'][0]['result'] == 'DELIVERED'


def test_timeout_expires_pending_and_queue_and_stop_during_return():
    core = make()
    core.start(0.0, 'm1')
    core.on_victim(1, 25, 0, 25.0, 1.0)
    core.on_victim(2, 30, 0, 30.0, 1.5)            # 대기열
    core.on_candidate(3, 5, 5, 0.9, 7.0, 2.0)      # 판단 대기
    core.tick(180.0)
    assert core.confirm(3, SUPPORT, 181.0)[0] is False
    vs = {v['id']: v['result'] for v in core.record()['victims']}
    assert vs == {1: 'CANCELLED', 2: 'CANCELLED', 3: 'EXPIRED'}
    rec = saved(core.stop(185.0))                  # 복귀 중 정지 버튼
    assert rec['end_reason'] == 'TIMEOUT+STOPPED'


def test_remaining_time():
    core = make()
    assert core.remaining_time(0.0) is None
    core.start(10.0, 'm1')
    assert core.remaining_time(70.0) == pytest.approx(120.0)


def test_stop_goes_idle_and_saves():
    core = make()
    core.start(0.0, 'm1')
    c = core.stop(5.0)
    assert states(c) == [ms.IDLE] and saved(c)['end_reason'] == 'STOPPED'


def test_fail_goes_error():
    core = make()
    core.start(0.0, 'm1')
    c = core.fail(1.0, 'robot1 navigate 서버 없음')
    assert states(c) == [ms.ERROR]


def test_all_states_are_shared_definitions():
    core = make()
    seen = states(core.start(0.0, 'm1'))
    seen += states(core.on_victim(1, 25, 0, 25.0, 1.0))
    seen += states(core.on_robot2_result(True, 2.0))
    seen += states(core.tick(999.0))
    assert all(ms.is_valid(s) for s in seen)


def test_bad_config_rejected():
    with pytest.raises(ValueError):
        make(time_limit_s=0)


# ------------------------------------------------- 로봇별 정지 · 출동
def test_pause_robot1_cancels_and_resume_resends_same_waypoint():
    core = make()
    core.start(0.0, 'm1')
    core.on_robot1_result(True, 1.0)                 # 다음 목표 WPS[1]
    ok, _, cmds = core.pause_robot(ROBOT1, 2.0)
    assert ok and [c.kind for c in cmds] == [CANCEL]
    assert core.on_robot1_result(False, 2.5) == []   # 취소된 이동 결과는 무시
    assert core.pause_robot(ROBOT1, 3.0)[0] is False # 이미 정지
    ok, _, cmds = core.resume_robot(ROBOT1, 4.0)
    assert ok and navs(cmds, ROBOT1) == [WPS[1]]
    assert core.resume_robot(ROBOT1, 5.0)[0] is False


def test_paused_robot2_keeps_victims_queued_until_resumed():
    core = make()
    core.start(0.0, 'm1')
    core.pause_robot(ROBOT2, 1.0)
    cmds = core.on_victim(1, 30, 0, 30.0, 2.0)       # 지원 대상이지만 보급로봇 정지 중
    assert navs(cmds, ROBOT2) == []
    ok, _, cmds = core.resume_robot(ROBOT2, 3.0)
    assert ok and len(navs(cmds, ROBOT2)) == 1
    assert core.state == ms.DISPATCH_R2


def test_pause_robot2_mid_dispatch_then_resume_same_target():
    core = make()
    core.start(0.0, 'm1')
    first = navs(core.on_victim(1, 30, 0, 30.0, 1.0), ROBOT2)
    core.pause_robot(ROBOT2, 2.0)
    assert core.on_robot2_result(True, 2.5) == []    # 정지 후 도착 보고 무시
    assert navs(core.resume_robot(ROBOT2, 3.0)[2], ROBOT2) == first


def test_robot2_start_without_request_is_rejected():
    core = make()
    core.start(0.0, 'm1')
    ok, msg, cmds = core.resume_robot(ROBOT2, 1.0)
    assert not ok and cmds == [] and '지원 요청' in msg
    assert core.pause_robot(ROBOT2, 1.0)[0]          # 대기 중 정지도 가능


def test_paused_robot_blocks_finish_until_resumed():
    core = make(waypoints=[Pose2D(5, 0)])
    core.start(0.0, 'm1')
    core.pause_robot(ROBOT2, 0.5)
    assert navs(core.on_robot1_result(True, 1.0), ROBOT1) == [HOME1]   # 탐색 끝 → 정찰로봇 복귀
    core.on_robot1_result(True, 2.0)                 # 정찰로봇 기지 도착
    assert core.state != ms.DONE                     # 보급로봇 정지 중이라 마무리 보류
    core.resume_robot(ROBOT2, 3.0)                   # 보급로봇은 기지에 있고 할 일 없음 → 완료
    assert core.state == ms.DONE


def test_pause_not_running():
    core = make()
    assert core.pause_robot(ROBOT1, 0.0)[0] is False
    assert core.resume_robot(ROBOT2, 0.0)[0] is False


# ------------------------------------------------- 탐색 순서 (랜덤)
def test_start_with_custom_order_visits_that_order():
    core = make()
    order = [WPS[2], WPS[0], WPS[1]]
    assert navs(core.start(0.0, 'm1', order), ROBOT1) == [WPS[2]]
    assert navs(core.on_robot1_result(True, 1.0), ROBOT1) == [WPS[0]]
    assert core.record()['explore_order'] == [[w.x, w.y] for w in order]


def test_failed_return_is_retried_then_recorded():
    core = make(waypoints=[Pose2D(5, 0)], max_retries=1)
    core.start(0.0, 'm1')
    core.on_robot1_result(True, 1.0)                 # 탐색 끝 → 1, 보급로봇 복귀 시작
    core.on_robot2_result(True, 1.5)                 # 보급로봇은 바로 도착
    assert navs(core.on_robot1_result(False, 2.0), ROBOT1) == [HOME1]   # 1회 재시도
    assert core.state == ms.RETURNING
    core.on_robot1_result(False, 3.0)                # 재시도도 실패 → 포기하고 마무리
    assert core.state == ms.DONE
    assert core.record()['return_failed'] == [ROBOT1]


# ------------------------------------------------- 1. 출동 준비 (INITIALIZING)
def test_prepare_then_start():
    core = make()
    assert states(core.prepare()) == [ms.INITIALIZING]
    assert not core.running and core.preparing
    assert core.prepare() == []                       # 중복 출동 요청
    assert core.on_victim(1, 30, 0, 30.0, 0.5) == []  # 준비 중에는 임무 이벤트 무시
    assert core.tick(999.0) == []                     # 시간 제한도 아직 안 셈
    assert states(core.start(1.0, 'm1')) == [ms.DISPATCH_R1]
    assert core.running


def test_prepare_failed_goes_error_and_can_retry():
    core = make()
    core.prepare()
    assert states(core.prepare_failed('정찰로봇 위치 복귀 실패')) == [ms.ERROR]
    assert core.error_reason == '정찰로봇 위치 복귀 실패' and core.record() is None
    assert states(core.prepare()) == [ms.INITIALIZING]   # 다시 출동 가능
    core.start(1.0, 'm1')
    assert core.error_reason is None


def test_cancel_prepare_and_reset_during_prepare():
    core = make()
    core.prepare()
    assert states(core.cancel_prepare()) == [ms.IDLE]
    core.prepare()
    assert states(core.reset(0.0)) == [ms.IDLE] and core.state == ms.IDLE



# ------------------------------------------- ③④⑨⑩ 후보 → 확정 → 보고 → 탐색 재개
def reports(cmds):
    return [c.value for c in cmds if c.kind == REPORT]


def test_candidate_holds_robot1_until_report_acked():
    core = make()
    core.start(0.0, 'm1')
    cmds = core.on_candidate(7, 30, 0, 0.9, 30.0, 1.0)
    assert [c.robot for c in cmds if c.kind == CANCEL] == [ROBOT1]     # 탐색 멈춤
    assert core.state == ms.VICTIM_FOUND and core.r1_held()
    assert core.on_robot1_result(True, 1.5) == []                      # 멈춘 동안 결과 무시
    ok, msg, cmds = core.confirm(7, SUPPORT, 2.0)
    assert ok and '보급로봇 출동' in msg
    assert len(navs(cmds, ROBOT2)) == 1                                # 지원 출동
    rep = reports(cmds)[0]
    assert rep['decision'] == 'SUPPORT' and rep['support'] and rep['path_distance'] == 30.0
    assert core.r1_held()                                              # 보고 답 전까지 대기
    cmds = core.report_acked(7, 3.0)
    assert navs(cmds, ROBOT1) == [WPS[0]] and not core.r1_held()       # ⑩ 같은 지점으로 재개


def test_support_near_and_cancel_records():
    core = make()
    core.start(0.0, 'm1')
    core.on_candidate(1, 3, 0, 0.8, 3.0, 1.0)
    core.on_candidate(2, 9, 9, 0.4, 12.0, 1.1)
    _, _, c1 = core.confirm(1, SUPPORT, 2.0)
    assert reports(c1)[0]['support'] is True and len(navs(c1, ROBOT2)) == 1   # 가까워도 지원
    _, _, c2 = core.confirm(2, CANCEL_VICTIM, 2.5)
    rep2 = reports(c2)[0]
    assert rep2['decision'] == 'CANCELLED' and rep2['support'] is False and navs(c2, ROBOT2) == []
    core.report_acked(1, 3.0)
    assert core.r1_held()                         # 2번 보고 답이 아직
    assert navs(core.report_acked(2, 3.5), ROBOT1) == [WPS[0]]
    vs = {v['id']: v for v in core.record()['victims']}
    assert (vs[1]['confirm'], vs[1]['decision']) == ('SUPPORT', 'SUPPORT')
    assert (vs[2]['confirm'], vs[2]['result']) == ('CANCELLED', 'CANCELLED')
    assert vs[2]['confidence'] == 0.4


def test_without_robot2_support_is_recorded_only():
    """정찰로봇 1대 시험 (require_robot2: false): 지원을 골라도 보급로봇 출동 없이 기록만, 탐색은 이어 간다."""
    core = make(robot2_enabled=False)
    core.start(0.0, 'm1')
    core.on_candidate(1, 3, 0, 0.8, 3.0, 1.0)
    ok, msg, cmds = core.confirm(1, SUPPORT, 2.0)
    assert ok and navs(cmds, ROBOT2) == [] and '보급로봇 없음' in msg
    assert reports(cmds)[0]['support'] is False
    assert navs(core.report_acked(1, 3.0), ROBOT1) == [WPS[0]]
    v = core.record()['victims'][0]
    assert (v['confirm'], v['result']) == ('SUPPORT', 'NO_ROBOT2')


def test_support_while_robot2_busy_goes_to_queue():
    core = make()
    core.start(0.0, 'm1')
    core.on_candidate(1, 30, 0, 0.9, 30.0, 1.0)
    core.confirm(1, SUPPORT, 1.5)                 # 보급로봇 출동
    core.on_candidate(2, 40, 0, 0.9, 40.0, 2.0)
    ok, msg, cmds = core.confirm(2, SUPPORT, 2.5)
    assert ok and '물자 받은 뒤 출동' in msg and navs(cmds, ROBOT2) == []
    assert len(core.run.queue) == 1


def test_duplicate_and_unknown_and_double_confirm():
    core = make()
    core.start(0.0, 'm1')
    core.on_candidate(1, 3, 0, 0.8, 3.0, 1.0)
    assert core.on_candidate(1, 3.2, 0, 0.9, 3.0, 1.2) == []     # 같은 id
    assert core.confirm(9, SUPPORT, 2.0)[0] is False
    assert core.confirm(1, 'MAYBE', 2.0)[0] is False
    assert core.confirm(1, SUPPORT, 2.0)[0] is True
    ok, msg, _ = core.confirm(1, CANCEL_VICTIM, 2.5)
    assert not ok and '이미 처리' in msg


def test_auto_support_after_timeout():
    core = make(confirm_timeout_s=15.0)
    core.start(0.0, 'm1')
    core.on_candidate(1, 30, 0, 0.9, 30.0, 10.0)
    assert core.tick(24.0) == []                     # 14 s: 아직
    cmds = core.tick(25.0)
    assert reports(cmds)[0]['decision'] == 'AUTO_SUPPORT'
    assert len(navs(cmds, ROBOT2)) == 1


def test_auto_cancel_and_wait_forever():
    core = make(confirm_timeout_s=5.0, confirm_timeout_action=CANCEL_VICTIM)
    core.start(0.0, 'm1')
    core.on_candidate(1, 30, 0, 0.9, 30.0, 1.0)
    assert reports(core.tick(6.0))[0]['decision'] == 'AUTO_CANCELLED'
    core2 = make(confirm_timeout_s=0.0)
    core2.start(0.0, 'm1')
    core2.on_candidate(1, 30, 0, 0.9, 30.0, 1.0)
    assert core2.tick(170.0) == [] and core2.state == ms.VICTIM_FOUND


def test_no_pause_setting_keeps_exploring():
    core = make(pause_search_on_candidate=False)
    core.start(0.0, 'm1')
    cmds = core.on_candidate(1, 30, 0, 0.9, 30.0, 1.0)
    assert [c for c in cmds if c.kind == CANCEL] == [] and not core.r1_held()
    assert navs(core.on_robot1_result(True, 2.0), ROBOT1) == [WPS[1]]


def test_stop_with_pending_candidate_records_expired():
    core = make()
    core.start(0.0, 'm1')
    core.on_candidate(1, 30, 0, 0.9, 30.0, 1.0)
    rec = saved(core.stop(2.0))
    assert rec['victims'][0]['result'] == 'EXPIRED' and rec['victims'][0]['confirm'] == 'EXPIRED'


def test_pending_candidate_blocks_finish():
    core = make(waypoints=[Pose2D(5, 0)], pause_search_on_candidate=False, confirm_timeout_s=0.0)
    core.start(0.0, 'm1')
    core.on_candidate(1, 3, 0, 0.9, 3.0, 0.5)
    core.on_robot1_result(True, 1.0)              # 탐색 끝 → 정찰로봇 복귀
    core.on_robot1_result(True, 2.0)              # 기지 도착
    assert core.state != ms.DONE                  # 후보 판단 전에는 끝내지 않음
    core.confirm(1, CANCEL_VICTIM, 3.0)
    assert core.state == ms.DONE


def test_user_resume_while_held_waits_for_report():
    core = make()
    core.start(0.0, 'm1')
    core.pause_robot(ROBOT1, 0.5)
    core.on_candidate(1, 30, 0, 0.9, 30.0, 1.0)
    ok, msg, cmds = core.resume_robot(ROBOT1, 1.5)
    assert ok and navs(cmds, ROBOT1) == [] and '후보' in msg
    core.confirm(1, SUPPORT, 2.0)
    assert navs(core.report_acked(1, 2.5), ROBOT1) == [WPS[0]]


def test_navigate_commands_carry_task_type():
    core = make(waypoints=[Pose2D(5, 0)])
    assert [c.task for c in core.start(0.0, 'm1') if c.kind == NAVIGATE] == ['EXPLORE']
    core.on_victim(1, 30, 0, 30.0, 0.5)
    tasks = [c.task for c in core.on_robot1_result(True, 1.0) if c.kind == NAVIGATE]
    assert tasks == ['RETURN']
    assert core.run.current is not None


# ------------------------------------------------- 리뷰 지적 재현 (복귀 실패 · 실제 시간 · 복귀 상한)
def test_robot2_return_failure_blocks_next_support_until_retry():
    core = make(max_retries=0)
    core.start(0.0, 'm1')
    core.on_victim(1, 25, 0, 25.0, 1.0)
    core.on_victim(2, 30, 5, 30.0, 1.5)            # 대기열
    core.on_robot2_result(True, 2.0)
    core.on_delivery_done(True, 3.0)               # → 기지 복귀
    c = core.on_robot2_result(False, 4.0)          # 복귀 실패 (재시도 0)
    assert core.run.r2 == 'RETURN_FAILED' and navs(c, ROBOT2) == []   # 2번으로 출발하지 않음
    assert core.record()['return_failed'] == [ROBOT2]
    ok, msg, c = core.resume_robot(ROBOT2, 5.0)    # 관제 재출동 → 복귀 재시도
    assert ok and navs(c, ROBOT2) == [HOME2]
    c = core.on_robot2_result(True, 6.0)           # 이번엔 기지 도착 → 그제서야 2번 출동
    assert navs(c, ROBOT2) == [approach_goal(Pose2D(30, 5), HOME2, 0.8)]
    assert core.record()['return_failed'] == []


def test_confirm_after_limit_rejected_even_before_tick():
    core = make(time_limit_s=240.0)
    core.start(0.0, 'm1')
    core.on_candidate(1, 30, 0, 0.9, 30.0, 239.95)
    ok, msg, cmds = core.confirm(1, SUPPORT, 240.01)   # 타이머가 아직 안 돌았어도
    assert not ok and navs(cmds, ROBOT2) == [] and navs(cmds, ROBOT1) == [HOME1]
    assert core.time_up and core.state == ms.RETURNING
    assert core.on_candidate(2, 1, 1, 0.9, 1.0, 240.5) == []


def test_candidate_after_limit_starts_return_instead():
    core = make(time_limit_s=240.0)
    core.start(0.0, 'm1')
    cmds = core.on_candidate(1, 30, 0, 0.9, 30.0, 240.2)
    assert navs(cmds, ROBOT1) == [HOME1] and not core.run.pending


def test_return_wait_is_capped_and_saved():
    core = make(time_limit_s=240.0, return_timeout_s=120.0)
    core.start(0.0, 'm1')
    core.pause_robot(ROBOT1, 10.0)                 # 정찰로봇 정지된 채로 시간 초과
    core.tick(240.0)
    assert core.state == ms.RETURNING
    assert core.tick(359.0) == []
    c = core.tick(360.0)
    rec = saved(c)
    assert core.state == ms.DONE and not core.running
    assert rec['end_reason'] == 'TIMEOUT+RETURN_TIMEOUT' and ROBOT1 in rec['return_failed']
    assert [x.robot for x in c if x.kind == CANCEL] == [ROBOT1, ROBOT2]
