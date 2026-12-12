#!/usr/bin/env python3
"""test1 노드를 원본 그대로 불러와 로봇 이름 · 일시정지만 덧붙여 실행한다 (원본 파일은 고치지 않는다).

    t1_nodes.py mapper|planner|controller|people [원본 인자...] --ros-args -r ...
덧붙인 것
  - 저장 위치: 원본은 저장소의 ares_maps/ 를 덮어쓴다 → INT4_OUT/ares_maps (팀 지도 파일을 지키려고)
  - planner, controller: /robot1/explore_enable (Bool) 이 false 면 쉰다. 쉬는 동안 '막힘' · '시간 초과' 시계도 멈춘다
  - planner: 탐색 범위 INT4_BOUNDS (x최소,x최대,y최소,y최대). test1 장면은 먼 벽을 지워 건물 밖으로 나갈 수 있어 남쪽을 -5.5 → -2.2 로 좁혔다
  - planner: 모든 경계를 지도로 만들고 순찰 지점을 한 바퀴 돌면 /planner/explore_done 을 낸다
"""
import os, sys
from pathlib import Path

HERE = Path(__file__).resolve().parent; sys.path.insert(0, str(HERE.parent / "isaacpjt" / "scripts"))
kind = sys.argv.pop(1); OUT = Path(os.path.expanduser(os.environ.get("INT4_OUT", "~/ares_logs/int4"))); OUT.mkdir(parents=True, exist_ok=True)
from rclpy.qos import DurabilityPolicy, QoSProfile  # noqa: E402
from std_msgs.msg import Bool  # noqa: E402
LATCH = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class Pausable:
    """/robot1/explore_enable 을 받아 enabled 를 바꾼다 (처음에는 쉼)"""
    def _gate(self):
        self.enabled = False; self.create_subscription(Bool, "/robot1/explore_enable", self._on_enable, LATCH)

    def _on_enable(self, m):
        if m.data != self.enabled: self.enabled = m.data; self.on_gate(m.data); self.get_logger().info("탐색 " + ("재개" if m.data else "멈춤"))

    def on_gate(self, on): pass


if kind == "mapper":
    import lightweight_depth_mapper as M
elif kind == "people":
    import go2_hospital_person_mapper as M
elif kind == "planner":
    import go2_global_planner as M

    class Planner(Pausable, M.Go2GlobalPlanner):
        def __init__(self, *a, **k):
            b = list(map(float, os.environ.get("INT4_BOUNDS", "-17.5,9.0,-2.2,9.5").split(","))); k.update(explore_x_bounds=tuple(b[:2]), explore_y_bounds=tuple(b[2:]))
            super().__init__(*a, **k); self._gate(); self.lap = 0; self.prev = None; self.done = self.create_publisher(Bool, "/planner/explore_done", LATCH)

        def on_gate(self, on):
            if on:          # 다시 시작: 지금 자리에서 새로 고른다 (쉬는 동안 시간 초과로 목표가 버려지지 않게)
                with self._lock: self._pending_request = None
                self._target = None; self._dead_end_check_until_sim = 0.0

        def _plan_tick(self):
            if not self.enabled: return
            super()._plan_tick()
            if self._in_patrol_mode and self._target not in (None, self.prev):
                self.prev = self._target; self.lap += 1; n = len(self._patrol_waypoints)
                if self.lap == n + 1: self.get_logger().info(f"탐색 끝: 순찰 {n} 곳 한 바퀴"); self.done.publish(Bool(data=True))
    M.Go2GlobalPlanner = Planner
elif kind == "controller":
    import go2_local_controller as M

    class Controller(Pausable, M.Go2LocalController):
        def __init__(self, *a, **k): super().__init__(*a, **k); self._gate()

        def _control_tick(self):
            if not self.enabled:
                self._progress_anchor = None; self._recover_until_sim = 0.0; self._smooth_vx = self._smooth_vy = self._smooth_wz = 0.0; return
            super()._control_tick()
    M.Go2LocalController = Controller
else: raise SystemExit(__doc__)
if hasattr(M, "PROJECT_ROOT"): M.PROJECT_ROOT = OUT
sys.exit(M.main())
