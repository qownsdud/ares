"""E46: SCOPE 탐색 끝 이유 (scope_core.ScopePlanner.status). ROS 없이"""
import sys
import types
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "integration"))
try:
    import skimage.morphology  # noqa: F401
except ImportError:          # status() 는 뼈대를 쓰지 않는다: 시험 PC 에 skimage 가 없어도 돌게
    sk = types.ModuleType("skimage"); sk.morphology = types.ModuleType("skimage.morphology"); sk.morphology.skeletonize = None
    sys.modules.update({"skimage": sk, "skimage.morphology": sk.morphology})
import scope_core as S  # noqa: E402
C = {"visit_max": 2, "retry_unseen": 5.0}


def planner(active=0, left=3.0, black=(), dead=()):
    p = S.ScopePlanner(C, log=lambda m: None)
    p.f = SimpleNamespace(active=np.arange(active), left=left, area=880.0); p.black = list(black)
    p.visits = np.zeros((40, 40), np.uint8)
    for i, j in dead: p.visits[i, j] = 2
    return p


def test_all_seen_only_when_nothing_given_up():
    s = planner().status((-10.0, -5.0, 0.1))
    assert s["reason"] == "all_seen" and s["spots"] == [] and s["dead_m2"] == 0 and s["blacklist_n"] == 0


@pytest.mark.parametrize("kw", [dict(active=2), dict(left=8.8), dict(black=[(-12.0, 2.7)]), dict(dead=[(5, 7), (5, 8)])])
def test_gave_up_otherwise(kw):
    assert planner(**kw).status((-10.0, -5.0, 0.1))["reason"] == "gave_up"


def test_spots_are_blacklist_and_dead_cluster_centres():
    s = planner(black=[(-12.0, 2.7)], dead=[(5, 7), (5, 8), (30, 30)]).status((-10.0, -5.0, 0.1))
    assert s["blacklist_n"] == 1 and s["dead_cells"] == 3 and s["dead_m2"] == pytest.approx(0.03)
    assert s["spots"][0] == [-12.0, 2.7] and len(s["spots"]) == 3
    assert [-9.2, -4.45] in s["spots"] and [-6.95, -1.95] in s["spots"]       # (5, 7.5) 칸 가운데, (30, 30)
