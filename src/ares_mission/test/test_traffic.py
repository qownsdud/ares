"""로봇끼리 양보 규칙."""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from ares_mission.traffic import TrafficConfig, YieldMonitor, side_spot  # noqa: E402

BOTH = {'robot1': True, 'robot2': True}


def corridor_free(x, y, clearance):
    """y = ±1.3 에 벽이 있는 복도."""
    return abs(y) + clearance <= 1.3


def run(mon, steps, moving=BOTH, is_free=corridor_free):
    """steps: [(t, p1, p2)] → 마지막이 아닌 모든 동작 목록."""
    out = []
    for t, p1, p2 in steps:
        a = mon.update(t, {'robot1': p1, 'robot2': p2}, moving, is_free)
        if a:
            out.append((t, a))
    return out


def test_head_on_in_corridor_robot1_steps_aside_then_resumes():
    mon = YieldMonitor()
    acts = run(mon, [(0.0, (0, 0), (3, 0)), (0.1, (0.1, 0), (2.9, 0)), (0.2, (0.3, 0), (1.9, 0))])
    assert len(acts) == 1
    t, (kind, robot, spot, d) = acts[0]
    assert kind == 'yield' and robot == 'robot1' and spot is not None and abs(spot[1]) == 0.8   # 옆으로 0.8 m
    assert mon.update(1.0, {'robot1': spot, 'robot2': (0.8, 0)}, BOTH, corridor_free) is None  # 지나가는 중
    kind, robot, why = mon.update(2.0, {'robot1': spot, 'robot2': (-4.5, 0)}, BOTH, corridor_free)
    assert kind == 'resume' and robot == 'robot1' and '멀어짐' in why


def test_no_yield_when_moving_apart_or_side_by_side():
    mon = YieldMonitor()
    assert run(mon, [(0.0, (0, 0), (1.0, 0)), (0.1, (0, 0), (1.2, 0))]) == []             # 멀어지는 중
    mon = YieldMonitor()                                                                    # 나란히 감 (마주 오지 않음)
    assert run(mon, [(0.0, (0, 0), (2, 3.0)), (0.1, (0.1, 0), (2.1, 2.9)), (0.2, (0.2, 0), (2.2, 2.8))]) == []
    mon = YieldMonitor()                                                                    # 멈춘 로봇이 있지만 멀다
    parked = {'robot1': True, 'robot2': False}
    assert run(mon, [(0.0, (0, 0), (3.0, 0)), (0.1, (0.1, 0), (3.0, 0))], moving=parked) == []


def test_moving_robot_waits_before_parked_one_either_robot():
    for mover, still in (('robot1', 'robot2'), ('robot2', 'robot1')):
        mon = YieldMonitor()
        moving = {mover: True, still: False}
        acts = []
        for t, x in ((0.0, 0.0), (0.1, 0.15), (0.2, 0.3), (0.3, 0.45)):
            poses = {mover: (x, 0.0), still: (1.9, 0.0)}
            a = mon.update(t, poses, moving)
            if a:
                acts.append(a)
        assert acts and acts[0][0] == 'wait' and acts[0][1] == mover        # 움직이던 쪽이 멈춤
        assert mon.update(1.0, {mover: (0.45, 0.0), still: (1.9, 0.0)}, moving) is None
        a = mon.update(2.0, {mover: (0.45, 0.0), still: (2.6, 0.0)}, {mover: True, still: True})
        assert a[0] == 'resume' and a[1] == mover                           # 상대가 비키면 출발


def test_resume_when_other_stops_or_timeout():
    mon = YieldMonitor(TrafficConfig(yield_timeout_s=5.0))
    run(mon, [(0.0, (0, 0), (1.7, 0)), (0.1, (0, 0), (1.5, 0)), (0.2, (0, 0), (1.3, 0))])
    assert mon.yielding
    assert mon.update(1.0, {'robot1': (0, 0), 'robot2': (1.0, 0)}, {'robot1': True, 'robot2': False}) \
        == ('resume', 'robot1', '상대가 멈춤')
    run(mon, [(2.0, (0, 0), (1.7, 0)), (2.1, (0, 0), (1.5, 0)), (2.2, (0, 0), (1.3, 0))])
    assert mon.yielding
    assert mon.update(7.2, {'robot1': (0, 0), 'robot2': (1.4, 0)}, BOTH)[0] == 'resume'


def test_side_spot_none_when_no_room():
    narrow = lambda x, y, c: abs(y) + c <= 0.4      # noqa: E731  아주 좁은 통로
    assert side_spot((0, 0), (2, 0), narrow) is None
    left_only = lambda x, y, c: y >= -0.05 and y + c <= 1.3   # noqa: E731  오른쪽(아래)이 벽
    assert side_spot((0, 0), (2, 0), left_only)[1] > 0


def test_side_spot_away_from_other_path():
    # 상대가 y = +0.5 줄을 따라 -x 로 온다 → 정찰로봇은 아래(-y)로 비켜서야 한다
    spot = side_spot((5, 0), (7, 0.5), corridor_free, other_vel=(-1.5, 0.0))
    assert spot[1] < 0
    spot = side_spot((5, 0), (7, -0.5), corridor_free, other_vel=(-1.5, 0.0))
    assert spot[1] > 0
