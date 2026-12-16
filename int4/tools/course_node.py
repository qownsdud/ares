#!/usr/bin/env python3
"""DWA 시험 코스 (E36) 의 길 안내 노드: 정해진 출발점으로 robot1 을 옮기고 (시뮬 --teleport), 지점들을 차례로 A* 로 안내한다.

    course_node.py <코스> <결과.json> [--timeout 초]
탐색기 (scope_explorer_dwa.py) 대신 쓴다. 비용 지도 · A* · 경로 다듬기는 원본 Go2GlobalPlanner 그대로 (탐색 목표 고르기만 없음).
단계: teleport (출발점에 세움, INT4_OUT/teleported 를 만든다 → dwa_course.py 가 매퍼 · 컨트롤러를 켠다) → 지도가 오면 3 초 뒤 출발 → 지점마다 0.6 m 안이면 다음 → 끝이면 DONE
"""
import argparse, json, math, os, sys, time
from pathlib import Path

H = Path(__file__).resolve().parent; sys.path[:0] = [str(H.parent), str(H.parent.parent / "isaacpjt/scripts")]
import rclpy  # noqa: E402
import go2_global_planner as M  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data  # noqa: E402
from std_msgs.msg import Bool, String  # noqa: E402

# 출발 (x, y, 방향 도), 지나갈 지점들. 병원 전체 (--area full) 좌표
COURSES = {
    "C1": dict(name="의자 · 잔해 많은 로비 (둥근 의자 옆 → 긴 의자 줄 옆)", start=(-24.0, 3.5, 0.0), goals=[(-14.0, 3.3), (-8.0, 2.1), (-3.0, 3.5)]),
    "C2": dict(name="복도 → 좁은 문 → 방 (90 도 넘게 꺾기) → 되돌아오기", start=(-40.0, 5.0, 90.0), goals=[(-46.0, 9.0), (-40.0, 5.0)]),
    "C3": dict(name="긴 복도 직진 + 옆 잔해 · 카트", start=(-29.0, 10.5, 0.0), goals=[(-3.0, 10.0)]),
    "C4": dict(name="의자 장면 다시 (12/15 PC A 주행 t=213 s 의 방, 둥근 의자 SM_Chair_01a7 둘레를 돈다)", start=(-42.8, 32.0, 180.0),
               goals=[(-46.8, 31.0), (-44.3, 30.3), (-42.8, 32.0)]),
}
LATCH = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class Course(M.Go2GlobalPlanner):
    def __init__(self, course, out, timeout):
        super().__init__(base_frame="robot1/base", explore_x_bounds=(-48.2, 26.8), explore_y_bounds=(-4.2, 36.8))
        self.c = COURSES[course]; self.course = course; self.out = Path(out); self.timeout = timeout
        self.phase = "teleport"; self.odom = None; self.i = 0; self.t0 = None; self.map_t = None; self.res = dict(course=course, goals=[])
        self.tp = self.create_publisher(String, "/sim/teleport", 5); self.en = self.create_publisher(Bool, "/robot1/explore_enable", LATCH)
        self.create_subscription(Odometry, "/robot1/odom", lambda m: setattr(self, "odom", m), qos_profile_sensor_data)
        self.en.publish(Bool(data=False)); self.last_tp = -9.0; self.still = None; self.last_plan = -9.0

    def _plan_tick(self):
        now = self._now_sec()
        if now <= 0: return
        if self.phase == "teleport": return self._teleport(now)
        if self.phase == "wait_map":
            with self._lock: m = self._map_msg
            if m is None or self._get_robot_pose() is None: return
            self.map_t = self.map_t or now
            if now - self.map_t < 3.0: return
            self.phase = "go"; self.t0 = now; self.res.update(t_start=now, wall_start=time.time()); self.en.publish(Bool(data=True))
            self.get_logger().info(f"[COURSE] {self.course} 출발 t={now:.1f}")
        if self.phase != "go": return self._publish_state("DONE")
        pose = self._get_robot_pose()
        if pose is None: return
        rx, ry, _ = pose; self._record_visited(rx, ry)
        gx, gy = self.c["goals"][self.i]
        if math.hypot(gx - rx, gy - ry) < 0.6:
            self.res["goals"].append(dict(goal=[gx, gy], t=now - self.t0)); self.get_logger().info(f"[COURSE] 지점 {self.i + 1} 도착 {now - self.t0:.1f} s")
            self.i += 1
            if self.i == len(self.c["goals"]): return self._finish(now, True, "도착")
            gx, gy = self.c["goals"][self.i]; self.last_plan = -9.0
        if now - self.t0 > self.timeout: return self._finish(now, False, "시간 초과")
        with self._lock: req = self._pending_request; self._pending_request = None
        if req is None and now - self.last_plan < 1.2 and self._path_world: return self._publish_state("GO")
        self.last_plan = now
        with self._lock: m = self._map_msg
        L = self._build_cropped_cost_layers(m, rx, ry, now)
        path = None
        if L is not None:
            grid, blocked, soft, _, ox, oy, res = L
            path = self._plan_to(blocked, soft, ox, oy, res, rx, ry, gx, gy)
            if path is None:                 # 목표가 아직 지도 밖: 아는 빈칸 가운데 목표에 가장 가까운 곳까지 (탐색기도 아는 곳 안에서만 A*)
                import numpy as np
                fy, fx = np.nonzero((grid == 0) & ~blocked)
                if len(fx):
                    k = int(np.argmin((ox + (fx + 0.5) * res - gx) ** 2 + (oy + (fy + 0.5) * res - gy) ** 2))
                    path = self._plan_to(blocked, soft, ox, oy, res, rx, ry, ox + (fx[k] + 0.5) * res, oy + (fy[k] + 0.5) * res)
                    if path is not None: self.res["partial"] = self.res.get("partial", 0) + 1
        if path is None:                     # 지도 밖 · 막힘: 곧은 줄로 (DWA 가 장애물을 피한다)
            n = max(2, int(math.hypot(gx - rx, gy - ry) / 0.2)); path = [(rx + (gx - rx) * k / n, ry + (gy - ry) * k / n) for k in range(n + 1)]
            self.res["straight"] = self.res.get("straight", 0) + 1
        self._path_world = path; self._publish_path(); self._publish_state("GO")
        self.res.setdefault("paths", []).append([round(now - self.t0, 2), [[round(x, 3), round(y, 3)] for x, y in path]])          # A* 길 (받침과의 거리 계산용)

    def _teleport(self, now):
        sx, sy, syaw = self.c["start"]
        if self.odom is None: return
        p = self.odom.pose.pose.position; v = self.odom.twist.twist.linear
        near = math.hypot(p.x - sx, p.y - sy) < 0.3
        if not near:
            if now - self.last_tp > 2.0: self.tp.publish(String(data=f"robot1 {sx} {sy} {syaw}")); self.last_tp = now; self.still = None
            return
        if math.hypot(v.x, v.y) > 0.1: self.still = None; return
        self.still = self.still or now
        if now - self.still < 2.0: return
        self.phase = "wait_map"; (self.out.parent / "teleported").write_text(str(now)); self.get_logger().info(f"[COURSE] {self.course} 출발점에 섬 t={now:.1f}")

    def _finish(self, now, ok, why):
        self.phase = "done"; self._path_world = []; self._publish_path(); self._publish_state("DONE"); self.en.publish(Bool(data=False))
        self.res.update(t_end=now, wall_end=time.time(), arrived=ok, why=why, time=now - self.t0, n_goals=len(self.c["goals"]))
        self.out.write_text(json.dumps(self.res, ensure_ascii=False)); self.get_logger().info(f"[COURSE] 끝: {why} {now - self.t0:.1f} s")


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("course", choices=sorted(COURSES)); ap.add_argument("out"); ap.add_argument("--timeout", type=float, default=180.0)
    a, ros = ap.parse_known_args(); rclpy.init(args=ros); n = Course(a.course, a.out, a.timeout); ex = MultiThreadedExecutor(num_threads=3); ex.add_node(n)
    try:
        while rclpy.ok() and n.phase != "done": ex.spin_once(timeout_sec=0.2)
        for _ in range(10): ex.spin_once(timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException): pass
    finally:
        n.destroy_node(); rclpy.try_shutdown()


if __name__ == "__main__":
    main()
