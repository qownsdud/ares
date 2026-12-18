"""시간 제한 없음 (version2 기본) 에서도 임무가 끝나는지: 탐색 끝 → 복귀 → 종료.

integration/config/mission_integration.yaml 의 실제 값 (time_limit_s, 탐색 표시 좌표 -50/-51, 기지) 으로 관제 논리를 돌린다.
"""
from pathlib import Path
import sys

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT/'src/ares_mission')]
ml = pytest.importorskip('ares_mission.mission_logic')
ms = pytest.importorskip('ares_mission.mission_states')


def core():
    p = yaml.safe_load((ROOT/'integration/config/mission_integration.yaml').read_text())['mission_fsm']['ros__parameters']
    w = p['explore_waypoints']
    return p, ml.MissionCore(ml.MissionConfig(
        waypoints=[ml.Pose2D(*w[i:i+3]) for i in range(0, len(w), 3)],
        robot1_home=ml.Pose2D(*p['robot1_home']), robot2_home=ml.Pose2D(*p['robot2_home']),
        time_limit_s=float(p['time_limit_s']), max_retries=int(p['max_retries'])))


def states(cmds):
    return [c.value for c in cmds if c.kind == ml.STATE]


def test_no_time_limit_mission_ends_after_exploration_and_return():
    p, c = core()
    assert p['time_limit_s'] >= 1e9
    c.start(0.0, 'v2')
    hours = 10*3600.0
    assert states(c.tick(hours)) == [] and not c.time_up          # 10시간이 지나도 시간 초과가 아니다
    c.on_robot1_result(True, hours+1)                              # -50: 탐색 시작 (1 m 움직임)
    out = c.on_robot1_result(True, hours+2)                        # -51: 탐색기가 다 돌았다 (explore_done)
    assert ms.RETURNING in states(out)
    out = c.on_robot1_result(True, hours+3)                        # 기지 도착
    assert states(out) == [ms.DONE] and not c.running
    rec = [x.value for x in out if x.kind == ml.SAVE][0]
    assert rec['end_reason'] == 'COMPLETED'
