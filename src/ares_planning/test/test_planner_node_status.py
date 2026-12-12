"""path_planner 노드의 plan_status 로그 (rclpy 필요: ROS 를 source 하지 않았으면 건너뜀).

회귀 테스트: 같은 호출 위치에서 info → warn 으로 심각도가 바뀌면 rclpy 가
"Logger severity cannot be changed between calls" 로 노드를 죽였다 (Isaac Go2 의 FAILED 에서 발견).
"""
import os
import sys

import pytest

rclpy = pytest.importorskip("rclpy")
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))


def test_status_sequence_with_mixed_severity_does_not_raise():
    from ares_planning import plan_status as ps
    from ares_planning.path_planner_node import PathPlannerNode

    rclpy.init()
    try:
        node = PathPlannerNode()
        for st in (ps.PLANNING, ps.FOLLOWING, ps.FAILED, ps.PLANNING, ps.NO_PATH, ps.ARRIVED, ps.FAILED):
            node.set_plan_status(st, "test")
        node.destroy_node()
    finally:
        rclpy.try_shutdown()
