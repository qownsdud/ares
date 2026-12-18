"""SCOPE 탐색기 (integration/scope_explorer.py) 의 Nav2 연결 부분만 떼어 확인한다 (ROS · 시뮬 없이).

SCOPE 는 목표만 고르고, 길은 Nav2 (Nav2Planning._plan_to), 이동은 nav2_path_follower 가 맡는다.
"""
import ast
import math
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[2]
SRC = (ROOT/'integration/scope_explorer.py').read_text()


def methods(*names):
    tree = ast.parse(SRC)
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'Explorer')
    return [n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name in names]


class Nav2Base:
    def __init__(self, answers):
        self.answers, self.asked = answers, []

    def _plan_to(self, blocked, soft, ox, oy, res, rx, ry, tx, ty):
        self.asked.append((tx, ty))
        return self.answers.get((tx, ty))


@pytest.fixture
def explorer():
    state = next(n for n in ast.parse(SRC).body if isinstance(n, ast.Assign) and 'STATE' in ast.unparse(n.targets[0]))
    ns = {'np': np, 'M': NS(math=math), 'Nav2Base': Nav2Base, 'DurabilityPolicy': NS(TRANSIENT_LOCAL=1),
          'QoSProfile': lambda **k: None, 'Path': Path, 'os': __import__('os')}
    exec(compile(ast.Module(body=[state], type_ignores=[]), 'state', 'exec'), ns)
    body = methods('_plan_to', '_send')
    mod = ast.Module(body=[ast.ClassDef(name='E', bases=[ast.Name('Nav2Base', ast.Load())], keywords=[],
                                         body=body, decorator_list=[], type_params=[])], type_ignores=[])
    exec(compile(ast.fix_missing_locations(mod), 'scope_explorer_part', 'exec'), ns)
    return ns['E']


def test_scope_never_publishes_velocity():
    assert 'cmd_vel' not in SRC and 'Twist' not in SRC
    assert 'class Explorer(Nav2Planning, M.Go2GlobalPlanner)' in SRC
    assert '"/robot1/explore_gate"' in SRC and '"/robot1/explore_enable"' not in SRC


def test_nav2_path_is_asked_once_per_target_and_filtered_by_skeleton(explorer):
    straight = [(0.0, 0.0), (0.5, 0.0), (1.0, 0.0)]
    e = explorer({(1.0, 0.0): straight}); e.memo = None
    assert e._plan_to(None, 1.0, 0.0) == straight
    inside = np.ones((4, 40), bool)
    assert e._plan_to((inside, -0.5, -0.1, 0.05), 1.0, 0.0) == straight
    outside = np.zeros((4, 40), bool)
    assert e._plan_to((outside, -0.5, -0.1, 0.05), 1.0, 0.0) is None
    assert e.asked == [(1.0, 0.0)]          # 같은 틱 안에서 같은 목표는 Nav2 에 한 번만 묻는다


def test_nav2_detour_to_another_goal_is_not_used(explorer):
    """Nav2 는 목표가 막히면 근처 다른 곳으로 안내한다. 0.45 m 넘게 벗어난 길은 쓰지 않는다"""
    e = explorer({(1.0, 0.0): [(0.0, 0.0), (0.4, 0.6)]}); e.memo = None
    assert e._plan_to(None, 1.0, 0.0) is None


def test_same_path_is_resent_every_two_seconds_for_the_follower(explorer):
    e = explorer({}); e._path_world, e.sent_at, e.t = [], -9.0, 10.0
    sent, states = [], []
    e._now_sec = lambda: e.t
    e._publish_path = lambda: sent.append(list(e._path_world))
    e._publish_state = states.append
    p = [(0, 0), (1, 0)]
    e._send('ACTIVE', p); e.t = 11.0; e._send('ACTIVE', p); e.t = 12.5; e._send('ACTIVE', p)
    assert sent == [p, p] and states == ['ACTIVE']*3
    e._send('TURN_L', p)
    assert sent[-1] == [] and states[-1] == 'DEAD_END_LEFT'
