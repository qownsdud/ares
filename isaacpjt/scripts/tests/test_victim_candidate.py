import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from victim_candidate_node import MIN_HITS, Tracks, judge, step_aside, way_clear  # noqa: E402


def test_judge_needs_steady_and_confident():
    assert judge(15, [0.8] * 13)[0]                  # 계속 잡히는 사람
    assert not judge(15, [0.8] * 4)[0]               # 깜빡이는 오탐
    assert not judge(15, [0.5] * 15)[0]              # 계속 잡히지만 신뢰도가 낮음
    assert not judge(2, [0.9] * 2)[0]                # 본 화면이 너무 적음
    assert not judge(0, [])[0]


def test_way_clear():
    assert way_clear([(0.0, 3.0)], 0.0, 2.0)         # 목표보다 먼 물체
    assert not way_clear([(0.1, 1.5)], 0.0, 2.0)     # 길 위의 물체
    assert way_clear([(math.pi / 2, 0.5), (math.pi, 0.5)], 0.0, 2.0)       # 옆과 뒤


def test_same_person_once():
    t = Tracks(1.5)
    due = [t.add(1.0, 1.0 + 0.1 * k, 0.8, 3.0)[1] for k in range(MIN_HITS)]
    assert due == [False] * (MIN_HITS - 1) + [True]
    t.mark(t.items[0])
    assert not t.add(1.2, 1.0, 0.9, 2.0)[1] and len(t.items) == 1


def test_step_aside_picks_latest_roomy_spot():
    trail = [(0, 0, 2.0), (2, 0, 2.0), (4, 0, 0.4), (6, 0, 2.0)]      # 사람은 (8, 0)
    assert step_aside(trail, (8, 0)) == (2, 0)                         # (6,0) 은 너무 가깝고 (4,0) 은 좁다
    assert step_aside(trail[3:], (8, 0)) is None
