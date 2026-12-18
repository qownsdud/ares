#!/usr/bin/env python3
"""run.py --drive dwa (기본) 용: Nav2 적용 전 main (135d138) 의 scope_explorer.py 를 그대로 옮겨 둔 것. 길은 원본 A*, 걷기는 dwa_nodes.py controller.
SCOPE 방식 탐색기 노드 (run.py --explorer scope). 지금 탐색기 (t1_nodes.py planner) 와 입출력이 같고 '어디로 갈지' 만 다르다.

받음: /map, TF map→robot1/base, /robot1/explore_enable, /detected_people, /planner/replan_request
냄:   /explorer_path, /planner/state, /planner/explore_done, /planner/retreat_point, /costmap, /frontier_markers
비용 지도 · A* · 경로 다듬기 · 되돌아갈 자리는 원본 Go2GlobalPlanner 것을 그대로 쓴다 (이동은 바꾸지 않는다).
도착 뒤 방향 맞추기는 컨트롤러가 이미 아는 상태로: DEAD_END_LEFT / RIGHT = 그쪽으로 돌기, DONE = 가만히 서기
기록 (INTEGRATION_OUT): scope_ticks.csv (틱당 ms), scope_goals.csv (목표), scope/ (10초마다 지도 + 뼈대 그림)
"""
import argparse, json, os, sys, threading
from pathlib import Path

H = Path(__file__).resolve().parent; sys.path[:0] = [str(H), str(H.parent / "isaac_sim/scripts")]; sys.path.append(os.path.expanduser(os.environ.get("SCOPE_PYLIBS", "~/scope_pylibs")))
import cv2, numpy as np, rclpy, yaml  # noqa: E402
import go2_global_planner as M, scope_core as S  # noqa: E402
from clean_map import clean  # noqa: E402
from geometry_msgs.msg import Point  # noqa: E402
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile  # noqa: E402
from std_msgs.msg import Bool, ColorRGBA, String  # noqa: E402
from visualization_msgs.msg import Marker, MarkerArray  # noqa: E402

LATCH = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL); OUT = Path(os.path.expanduser(os.environ.get("INTEGRATION_OUT", "~/ares_logs/integration"))); STATE = dict(ACTIVE="ACTIVE", TURN_L="DEAD_END_LEFT", TURN_R="DEAD_END_RIGHT", HOLD="DONE", DONE="DONE", SCAN="SCAN")
_astar = M.astar_2d; M.astar_2d = lambda b, c, s, g, max_expansions=400000: _astar(b, c, s, g, max_expansions)      # t1_nodes.py 와 같은 한도


class Explorer(M.Go2GlobalPlanner):
    def __init__(self, cfg, base):
        self.b = tuple(map(float, os.environ.get("INTEGRATION_BOUNDS", "-11.5,9.0,-2.2,9.5").split(","))); self.c = cfg; self.enabled = False; self.eye = None; self.cleaned = None; self.ppl = []; self.said = False; self.last = -9.0; self.shot = -99.0; self.state = ""; self.nev = 0
        super().__init__(base_frame=base, explore_x_bounds=self.b[:2], explore_y_bounds=self.b[2:]); self.sc = S.ScopePlanner(cfg, lambda m: self.get_logger().info(m))
        self.create_subscription(Bool, "/robot1/explore_enable", self._on_enable, LATCH); self.create_subscription(String, "/detected_people", lambda m: setattr(self, "ppl", json.loads(m.data)), LATCH); self.done = self.create_publisher(Bool, "/planner/explore_done", LATCH); self.done_why = self.create_publisher(String, "/planner/explore_status", LATCH)
        self._timer.cancel(); self._timer = self.create_timer(0.1, self._fast, callback_group=self._plan_cb_group); (OUT / "scope").mkdir(parents=True, exist_ok=True)
        self.ft = open(OUT / "scope_ticks.csv", "a"); self.fg = open(OUT / "scope_goals.csv", "a"); self.ft.write("t,plan,astar,map,skeleton,frontier,probe,nodes,active,regions,left_m2,area_m2,dead_cells,blacklist_n\n"); self.fg.write("t,n,event,why,x,y,yaw,kind\n")

    def _on_enable(self, m):
        if m.data == self.enabled: return
        self.enabled = m.data; self.get_logger().info("탐색 " + ("재개" if m.data else "멈춤"))
        if m.data:          # 다시 시작: 지금 자리에서 새로 고른다
            with self._lock: self._pending_request = None
            self.fresh = True

    def _build_cropped_cost_layers(self, m, rx, ry, now):
        """t1_nodes.py 와 같게: 외톨이 벽 점을 지우고, 남쪽 건물 밖 (먼 벽을 지운 장면) 으로 나가지 않게 막는다"""
        if os.environ.get("INTEGRATION_MAP"): self._last_costmap_pub_sim = now      # 병원 전체: RViz 에만 쓰는 /costmap 은 칸이 많아 보내지 않는다
        if m is not self.cleaned: self.cleaned = clean(m)
        L = super()._build_cropped_cost_layers(m, rx, ry, now)
        if L is not None and ry > self.b[2] - 0.2: L[1][:max(0, int((self.b[2] - 0.4 - L[5]) / L[6]))] = True
        return L

    def _fast(self):
        """0.1초마다: 도착해서 도는 중이면 바로바로, 아니면 tick (0.5초) 마다 계획"""
        if not self.enabled: return
        with self._lock: m = self._map_msg
        p = self._get_robot_pose(); t = self._now_sec()
        if m is None or p is None or t <= 0: return
        sc = self.sc
        if getattr(self, "fresh", False): self.fresh = False; sc.reset(); self.last = -9.0
        turning = sc.goal is not None and sc.goal["phase"] != "go"
        if not turning and t - self.last < self.c["tick"] - 0.02: return
        i = m.info; res = i.resolution; org = (i.origin.position.x, i.origin.position.y, res); full = np.asarray(m.data, np.int8).reshape(i.height, i.width)
        if self.eye is None or self.eye.shape != full.shape: self.eye = np.zeros(full.shape, bool)
        S.look(self.eye, full, *org, p, self.c["half_fov"], self.c["cam_range"])
        if turning:
            st, _ = sc.turn(t, p)
            if sc.goal["phase"] == "seen": sc.after_look(t, org)
            else: self._send(st, []); self._events(); return
        self.last = t; self._record_visited(p[0], p[1]); L = self._build_cropped_cost_layers(m, p[0], p[1], t)
        if L is None: self._send("SCAN", []); return
        with self._lock: req = self._pending_request; self._pending_request = None
        grid, blocked, soft, _near, ox, oy, res = L; st, path = sc.tick(t, p, (grid, blocked, ox, oy, res, self.b), self.eye, org, req, lambda x, y, only: self._plan_to(blocked if only is None else blocked | ~only, soft, ox, oy, res, p[0], p[1], x, y)); self._send(st, path); self._events(); f, k = sc.f, sc.ms
        if "plan" in k and f: self.ft.write(f"{t:.2f},{k['plan']:.1f},{k.get('astar', 0):.1f}," + ",".join(f"{k.get(q, 0):.1f}" for q in ("map", "skeleton", "frontier", "probe")) + f",{len(f.nodes)},{len(f.active)},{len(f.order)},{f.left:.1f},{f.area:.1f},{int((sc.visits >= self.c['visit_max']).sum()) if sc.visits is not None else 0},{len(sc.black)}\n"); self.ft.flush()
        if sc.done and not self.said:          # 이유 (E46) 를 먼저, 그다음 done
            self.said = True; why = sc.status(org); self.done_why.publish(String(data=json.dumps(why, ensure_ascii=False))); self.get_logger().info(f"[SCOPE] 탐색 끝 이유 {why['reason']}: 안 본 곳 {why['left_m2']} m2, 활성 {why['active_n']}, 블랙리스트 {why['blacklist_n']}, 포기 칸 {why['dead_m2']} m2, 다시 하기 {why['retry_used']}"); self.done.publish(Bool(data=True))
        if f is not None and "skeleton" in k: self._markers(f, p)
        if f is not None and t - self.shot >= 10: self.shot = t; a = (f, sc.goal and dict(sc.goal), list(sc.path), p, list(self._visited_pts), [(q["map_x"], q["map_y"]) for q in self.ppl]); threading.Thread(target=lambda: cv2.imwrite(str(OUT / f"scope/{t:06.1f}.png"), S.draw(*a)), daemon=True).start()

    def _send(self, st, path):
        if st != "ACTIVE": path = []
        if path != self._path_world: self._path_world = list(path); self._publish_path()
        self._publish_state(STATE[st])

    def _events(self):
        for e in self.sc.events[self.nev:]: self.fg.write(",".join(f"{v:.2f}" if isinstance(v, float) else str(v) for v in e) + "\n")
        self.nev = len(self.sc.events); self.fg.flush()

    def _markers(self, f, p):
        now = self.get_clock().now().to_msg(); out = [Marker(action=Marker.DELETEALL)]; P = lambda q, z=.06: Point(x=float(q[0]), y=float(q[1]), z=z)  # noqa: E731
        def mk(ns, kind, sc, rgba, i=0):
            m = Marker(); m.header.frame_id = "map"; m.header.stamp = now; m.ns, m.id, m.type = ns, i, kind; m.scale.x, m.scale.y, m.scale.z = sc; m.color = ColorRGBA(**dict(zip("rgba", map(float, rgba)))); m.pose.orientation.w = 1.0; out.append(m); return m
        m = mk("skeleton", Marker.LINE_LIST, (.04, 0., 0.), (.2, .5, 1, .9)); m.points = [P(f.nodes[k]) for e in getattr(f, "edges", []) for k in e]
        m = mk("active_nodes", Marker.SPHERE_LIST, (.22,) * 3, (1, 1, 1, 1)); m.points = [P(f.nodes[v], .12) for v in f.active]; m.colors = [ColorRGBA(r=float(f.node_iso[v]), g=.2, b=float(1 - f.node_iso[v]), a=1.) for v in f.active]
        for k, r in enumerate(f.order): m = mk("region_order", Marker.TEXT_VIEW_FACING, (0., 0., .5), (1, .6, .1, 1), k); m.text = str(k + 1); m.pose.position = P(f.nodes[f.region == r].mean(0), .8)
        if self.sc.goal: g = self.sc.goal["view"]; mk("target", Marker.CYLINDER, (.35, .35, .6), (0, .9, 1, .9)).pose.position = P(g, .3); m = mk("view_dir", Marker.ARROW, (.08, .18, .2), (1, .1, .1, 1)); m.points = [P(g, .6), P((g[0] + np.cos(g[2]), g[1] + np.sin(g[2])), .6)]
        self._marker_pub.publish(MarkerArray(markers=out))


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--base-frame", default="robot1/base"); ap.add_argument("--config", default=str(H / "config/scope.yaml")); ap.add_argument("--set", default=os.environ.get("SCOPE_SET", ""), help="설정 바꾸기: use_iso=false,use_region=false"); A, ros = ap.parse_known_args()
    c = yaml.safe_load(open(A.config)); c.update({k: yaml.safe_load(v) for k, v in (q.split("=") for q in A.set.split(",") if q)}); rclpy.init(args=ros); n = Explorer(c, A.base_frame); n.get_logger().info(f"[SCOPE] 준비 {c}"); ex = MultiThreadedExecutor(num_threads=2); ex.add_node(n)
    try: ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException): pass
    finally: ex.shutdown(); n.destroy_node(); rclpy.ok() and rclpy.shutdown()


if __name__ == "__main__": sys.exit(main())
