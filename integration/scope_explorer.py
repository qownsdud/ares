#!/usr/bin/env python3
"""SCOPE 방식 탐색기 노드 (run.py --explorer scope). 지금 탐색기 (t1_nodes.py planner) 와 입출력이 같고 '어디로 갈지' 만 다르다.

받음: /map, TF map→robot1/base, /robot1/explore_enable, /detected_people, /planner/replan_request
냄:   /explorer_path, /planner/state, /planner/explore_done, /planner/retreat_point, /costmap, /frontier_markers
길 찾기와 걷기는 Nav2 (팀원의 nav2_planning.py), 어디로 갈지는 scope_core.py (고치지 않음). 목표를 고를 때 쓰는 비용 지도는 원본 그대로.
도착 뒤 방향 맞추기는 컨트롤러가 이미 아는 상태로: DEAD_END_LEFT / RIGHT = 그쪽으로 돌기, DONE = 가만히 서기
기록 (INTEGRATION_OUT): scope_ticks.csv (틱당 ms), scope_goals.csv (목표), scope/ (10초마다 지도 + 뼈대 그림)
"""
import argparse, json, os, sys, threading
from pathlib import Path

H = Path(__file__).resolve().parent; sys.path[:0] = [str(H), str(H.parent / "isaac_sim/scripts")]; sys.path.append(os.path.expanduser(os.environ.get("SCOPE_PYLIBS", "~/scope_pylibs")))
import cv2, numpy as np, rclpy, yaml  # noqa: E402
import go2_global_planner as M, scope_core as S  # noqa: E402
from nav2_planning import Nav2Planning, NavigationPending  # noqa: E402
from clean_map import clean  # noqa: E402
from geometry_msgs.msg import Point  # noqa: E402
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile  # noqa: E402
from std_msgs.msg import Bool, ColorRGBA, String  # noqa: E402
from visualization_msgs.msg import Marker, MarkerArray  # noqa: E402

LATCH = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL); OUT = Path(os.path.expanduser(os.environ.get("INTEGRATION_OUT", "~/ares_logs/integration"))); STATE = dict(ACTIVE="ACTIVE", TURN_L="DEAD_END_LEFT", TURN_R="DEAD_END_RIGHT", HOLD="DONE", DONE="DONE", SCAN="SCAN")


class Explorer(Nav2Planning, M.Go2GlobalPlanner):
    def __init__(self, cfg, base):
        self.b = tuple(map(float, os.environ.get("INTEGRATION_BOUNDS", "-11.5,9.0,-2.2,9.5").split(","))); self.c = cfg; self.enabled = False; self.eye = None; self.cleaned = None; self.ppl = []; self.said = False; self.last = -9.0; self.shot = -99.0; self.state = ""; self.nev = 0
        super().__init__(base_frame=base, explore_x_bounds=self.b[:2], explore_y_bounds=self.b[2:]); self.sc = S.ScopePlanner(cfg, lambda m: self.get_logger().info(m))
        self.setup_nav2(); self.sig = None; self.memo = None; self.sent_at = -9.0; self.create_subscription(String, "/robot1/explore_gate", self._receive_gate, LATCH); self.create_subscription(String, "/detected_people", lambda m: setattr(self, "ppl", json.loads(m.data)), LATCH); self.done = self.create_publisher(Bool, "/planner/explore_done", LATCH)
        self._timer.cancel(); self._timer = self.create_timer(0.1, self._fast, callback_group=self._plan_cb_group); (OUT / "scope").mkdir(parents=True, exist_ok=True)
        self.ft = open(OUT / "scope_ticks.csv", "a"); self.fg = open(OUT / "scope_goals.csv", "a"); self.ft.write("t,plan,astar,map,skeleton,frontier,probe,nodes,active,regions,left_m2,area_m2\n"); self.fg.write("t,n,event,why,x,y,yaw,kind\n")

    def _receive_costmap(self, msg):          # 금지 구역이 들어갔는지는 한 번만 확인한다 (병원 전체는 157만 칸)
        sig = (msg.info.width, msg.info.height, msg.info.origin.position.x, msg.info.origin.position.y)
        if sig == self.sig and self._nav_bounds_ready: self._nav_costmap, self._nav_costmap_time = msg, self._now_sec(); return
        self.sig = sig; super()._receive_costmap(msg)

    def _plan_to(self, only, x, y):
        """Nav2 로 길을 찾는다. Nav2 는 '뼈대 길 둘레에서만' 을 모르므로, 찾은 길이 둘레를 벗어나면 (모르는 곳으로 질러감) None → scope_core 가 길이 · 범위를 따져 다시 묻고, 그때는 같은 답을 준다"""
        if self.memo is None or self.memo[0] != (x, y):
            p = super()._plan_to(None, None, 0, 0, 0, 0, 0, x, y)
            self.memo = ((x, y), p if p and M.math.hypot(p[-1][0] - x, p[-1][1] - y) < 0.45 else None)          # Nav2 는 목표가 막히면 0.8 m 안의 다른 곳으로 안내한다. 도착 판정이 0.5 m 라 그런 길은 쓰지 않는다
        p = self.memo[1]
        if p is None or only is None: return p
        m, ox, oy, res = only; q = np.array(p); i, j = ((q[:, 1] - oy) / res).astype(int).clip(0, m.shape[0] - 1), ((q[:, 0] - ox) / res).astype(int).clip(0, m.shape[1] - 1)
        return p if m[i, j].mean() > 0.9 else None

    def _publish_path(self):          # 여러 후보의 길을 물어본 뒤 하나를 고르므로, 마지막 Nav2 답이 아니라 고른 길을 낸다. 방향은 길을 따라
        if not self._same_tick(): return
        P = self._path_world; msg = M.NavPath(); msg.header.frame_id = "map"; msg.header.stamp = self.get_clock().now().to_msg()
        for k, (x, y) in enumerate(P):
            a, b = P[max(0, k - 1)], P[min(len(P) - 1, k + 1)]; t = M.math.atan2(b[1] - a[1], b[0] - a[0]); s = M.PoseStamped(); s.header = msg.header; s.pose.position.x, s.pose.position.y = float(x), float(y); s.pose.orientation.z, s.pose.orientation.w = M.math.sin(t / 2), M.math.cos(t / 2); msg.poses.append(s)
        self._nav_published_stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec; self._path_pub.publish(msg)

    def _fast(self):
        """Nav2 가 준비된 동안만 계획한다. 쉬는 동안은 SCOPE 의 시계 (목표 제한 시간 등) 도 멈춘다"""
        t = self._now_sec()
        if not self.nav2_ready():
            if self._nav_paused_at is None: self._nav_paused_at = t
            return
        if self._nav_paused_at is not None:
            g, d = self.sc.goal, max(0.0, t - self._nav_paused_at); self._nav_paused_at = None
            if g: g.update({k: g[k] + d for k in ("t", "t1") if k in g})
            self.sent_at = -9.0
        if self._reset_policy:          # 다시 시작: 지금 자리에서 새로 고른다
            self._reset_policy = False; self.fresh = True; self._path_world = []
            with self._lock: self._pending_request = None
        self._nav_tick_running = True; self._nav_tick_epoch = self._nav_gate.key; self.memo = None
        try: self._step()
        except NavigationPending as e: self.get_logger().warning(str(e), throttle_duration_sec=5.0)
        finally: self._nav_tick_running = False

    def _build_cropped_cost_layers(self, m, rx, ry, now):
        """t1_nodes.py 와 같게: 외톨이 벽 점을 지우고, 남쪽 건물 밖 (먼 벽을 지운 장면) 으로 나가지 않게 막는다"""
        if os.environ.get("INTEGRATION_MAP"): self._last_costmap_pub_sim = now      # 병원 전체: RViz 에만 쓰는 /costmap 은 칸이 많아 보내지 않는다
        if m is not self.cleaned: self.cleaned = clean(m)
        L = M.Go2GlobalPlanner._build_cropped_cost_layers(self, m, rx, ry, now)
        if L is not None and ry > self.b[2] - 0.2: L[1][:max(0, int((self.b[2] - 0.4 - L[5]) / L[6]))] = True
        return L

    def _step(self):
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
        grid, blocked, soft, _near, ox, oy, res = L; st, path = sc.tick(t, p, (grid, blocked, ox, oy, res, self.b), self.eye, org, req, lambda x, y, only: self._plan_to(only if only is None else (only, ox, oy, res), x, y)); self._send(st, path); self._events(); f, k = sc.f, sc.ms
        if "plan" in k and f: self.ft.write(f"{t:.2f},{k['plan']:.1f},{k.get('astar', 0):.1f}," + ",".join(f"{k.get(q, 0):.1f}" for q in ("map", "skeleton", "frontier", "probe")) + f",{len(f.nodes)},{len(f.active)},{len(f.order)},{f.left:.1f},{f.area:.1f}\n"); self.ft.flush()
        if sc.done and not self.said: self.said = True; self.done.publish(Bool(data=True))
        if f is not None and "skeleton" in k: self._markers(f, p)
        if f is not None and t - self.shot >= 10: self.shot = t; a = (f, sc.goal and dict(sc.goal), list(sc.path), p, list(self._visited_pts), [(q["map_x"], q["map_y"]) for q in self.ppl]); threading.Thread(target=lambda: cv2.imwrite(str(OUT / f"scope/{t:06.1f}.png"), S.draw(*a)), daemon=True).start()

    def _send(self, st, path):
        if st != "ACTIVE": path = []
        t = self._now_sec()          # 같은 길이라도 2초마다 다시 낸다: 추종 노드는 후진 · 멈춤 뒤에 새로 온 길만 받는다
        if path != self._path_world or path and t - self.sent_at > 2.0: self._path_world = list(path); self.sent_at = t; self._publish_path()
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
    c = yaml.safe_load(open(A.config)); c.update({k: yaml.safe_load(v) for k, v in (q.split("=") for q in A.set.split(",") if q)}); rclpy.init(args=ros); n = Explorer(c, A.base_frame); n.get_logger().info(f"[SCOPE] 준비 {c}"); ex = MultiThreadedExecutor(num_threads=4); ex.add_node(n)
    try: ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException): pass
    finally: ex.shutdown(); n.destroy_node(); rclpy.ok() and rclpy.shutdown()


if __name__ == "__main__": sys.exit(main())
