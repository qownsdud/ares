#!/usr/bin/env python3
"""기존 매핑·탐색 정책·사람 탐지를 유지하고 경로 계산/추종은 Nav2로 실행한다.

    t1_nodes.py mapper|planner|controller|people [인자...] --ros-args -r ...
덧붙인 것
  - 저장 위치: 원본은 저장소의 ares_maps/ 를 덮어쓴다 → INT4_OUT/ares_maps (팀 지도 파일을 지키려고)
  - planner, controller: /robot1/explore_gate 의 epoch/enable로 동작한다. 쉬는 동안 '막힘' · '시간 초과' 시계도 멈춘다
  - planner: 탐색 범위 INT4_BOUNDS (x최소,x최대,y최소,y최대). test1 장면은 먼 벽을 지워 건물 밖으로 나갈 수 있어 남쪽 -5.5 → -2.2, 서쪽 -17.5 → -11.5 (벽 안쪽) 로 좁혔다
  - planner: 지도가 다 차면 카메라가 아직 못 본 곳을 골라 순찰하고, 다 보면 /planner/explore_done 을 낸다
"""
import json, os, sys
import cv2
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "isaacpjt" / "scripts"))
kind = sys.argv.pop(1)
OUT = Path(os.path.expanduser(os.environ.get("INT4_OUT", "~/ares_logs/int4")))
OUT.mkdir(parents=True, exist_ok=True)
from int4_common import exploration_bounds, latched_qos  # noqa: E402
from std_msgs.msg import Bool, String  # noqa: E402
sys.path.insert(0, str(HERE))
from clean_map import clean  # noqa: E402
LATCH = latched_qos()


class Pausable:
    """Epoch가 포함된 탐색 gate를 구독한다 (처음에는 정지)."""
    def _gate(self):
        self.enabled = False
        self.create_subscription(String, "/robot1/explore_gate", self._receive_gate, LATCH)

    def on_gate(self, on):
        pass


if kind == "mapper":
    import lightweight_depth_mapper as M

    if os.environ.get("INT4_MAP"):          # 병원 전체: 원본의 지도 범위 (32 x 20 m) 를 넓힌다. 칸이 6배라 list 대신 array 로 보낸다
        import array
        import time
        import numpy as np
        B = list(map(float, os.environ["INT4_MAP"].split(",")))

        class Cells:
            def __init__(self, a):
                self.a = a

            def tolist(self):
                return array.array("b", self.a.tobytes())

        class Grid(np.ndarray):
            def ravel(self, *a):
                return Cells(np.asarray(self).ravel())

        class Mapper(M.LightweightFusion2DMapper):
            """원본은 칸이 6배가 되면 계산에 밀려 TF 를 늦게 받고, 그때 옛 자세로 스캔을 찍어 벽이 돌아간다.
            → TF 는 따로 받고, 그 순간의 자세가 없으면 스캔을 버리고, /map 은 로봇 둘레만 다시 계산한다"""
            def __init__(self, *a, **k):
                if len(B) == 4:
                    k.update(x_min=B[0], x_max=B[1], y_min=B[2], y_max=B[3], autosave_interval_s=120.0)
                self.full = None
                self.box = None
                self.late = 0
                super().__init__(*a, **k)
                self._tf_listener.unregister()
                self.tfn = M.rclpy.create_node("mapper_tf")
                self._tf_listener = M.TransformListener(self._tf_buffer, self.tfn, spin_thread=True)

            def _lookup_tf_at(self, target, source, stamp):
                for _ in range(20):
                    try:
                        return self._tf_buffer.lookup_transform(target, source, M.Time.from_msg(stamp))
                    except M.TransformException:
                        time.sleep(0.005)
                self.late += 1
                if self.late % 50 == 1:
                    self.get_logger().warning(f"그 순간의 자세가 없어 버린 스캔 · 깊이 {self.late}")
                return None

            def _mark_self_footprint_free(self, bx, by):
                super()._mark_self_footprint_free(bx, by)
                self.grow(bx, by, 13.0)

            def grow(self, x, y, d):          # 다음에 다시 계산할 네모를 넓힌다 (_lock 안에서)
                i, j, r = int((y - self._y_min) * self._inv_res), int((x - self._x_min) * self._inv_res), int(d * self._inv_res)
                n = (max(0, i - r), min(self._h, i + r), max(0, j - r), min(self._w, j + r))
                o = self.box
                self.box = n if o is None else (min(o[0], n[0]), max(o[1], n[1]), min(o[2], n[2]), max(o[3], n[3]))

            def _build_occupancy_array(self):          # _lock 안에서 불린다. 식은 원본과 같다
                if self.full is None:
                    self.full = np.full((self._h, self._w), -1, np.int8)
                if self.box:
                    q = (slice(*self.box[:2]), slice(*self.box[2:]))
                    self.box = None
                    ls, ds, ll, dt = self._lidar_seen[q], self._depth_seen[q], self._lidar_lo[q], self._depth_tall_lo[q]
                    dl = self._depth_lo[q]
                    hard = (ls & ((ll >= 1.0) | self._wall_latch[q])) | (ds & (dt >= 1.15))
                    low = ds & (dl >= 1.15) & ~hard
                    free = ((ls & (ll <= -0.25)) | (ds & (dl <= -0.25))) & ~hard & ~low
                    g = np.full(ls.shape, -1, np.int8)
                    g[free] = 0
                    g[low] = 65
                    g[hard] = 100
                    self.full[q] = g
                return self.full.copy().view(Grid), 0, 0
        M.LightweightFusion2DMapper = Mapper
elif kind == "people":
    import go2_hospital_person_mapper as M
elif kind == "planner":
    import go2_global_planner as M

    from nav2_planning import Nav2Planning, NavigationPending

    class Planner(Pausable, Nav2Planning, M.Go2GlobalPlanner):
        def __init__(self, *a, **k):
            b = exploration_bounds()
            k.update(explore_x_bounds=tuple(b[:2]), explore_y_bounds=tuple(b[2:]))
            super().__init__(*a, **k)
            self.setup_nav2()
            self._gate()
            self.lap = 0
            self.prev = None
            self.eye = None
            self.tried = []
            self.said = False
            self.again = False
            self.big = 0.0
            self.wait = 0
            self.cleaned = None
            self.ppl = []
            self.again_seen = set()
            self.create_subscription(String, "/detected_people", lambda m: setattr(self, "ppl", json.loads(m.data)), LATCH)
            self.done = self.create_publisher(Bool, "/planner/explore_done", LATCH)

        def on_gate(self, on):
            if on:          # 다시 시작: 지금 자리에서 새로 고른다 (쉬는 동안 시간 초과로 목표가 버려지지 않게)
                with self._lock:
                    self._pending_request = None
                self._target = None
                self._dead_end_check_until_sim = 0.0

        def _plan_tick(self):
            if not self.nav2_ready():
                if self._nav_paused_at is None:
                    self._nav_paused_at = self._now_sec()
                return
            if self._nav_paused_at is not None:
                delay = max(0.0, self._now_sec()-self._nav_paused_at)
                self._target_assigned_sim += delay
                self._last_replan_sim += delay
                if self._dead_end_check_until_sim > 0:
                    self._dead_end_check_until_sim += delay
                self._nav_paused_at = None
            if self._reset_policy:
                self.on_gate(True)
                self._reset_policy = False
            self._nav_tick_running = True
            self._nav_tick_epoch = self._nav_gate.key
            try:
                self._look()
                super()._plan_tick()
            except NavigationPending as exc:
                self.get_logger().warning(str(exc), throttle_duration_sec=5.0)
                return
            finally:
                self._nav_tick_running = False
            if self._in_patrol_mode and self._target not in (None, self.prev):      # 순찰 지점 하나를 고를 때마다 목록을 새로 (방금 본 곳은 빠지게)
                self.prev = self._target
                self.lap += 1
                self._patrol_waypoints = [self._target]
                self._patrol_idx = 0
            elif self._in_patrol_mode and self._target is None and self._patrol_waypoints:
                self.tried += self._patrol_waypoints
                self._patrol_waypoints = []

        def _build_cropped_cost_layers(self, m, rx, ry, now_sim):
            if m is not self.cleaned:
                self.cleaned = clean(m)
            return super()._build_cropped_cost_layers(m, rx, ry, now_sim)

        # --- 카메라가 본 곳 기억: 라이다 지도는 금방 다 차지만 사람은 앞 카메라 (87도) 로 본 곳에서만 찾을 수 있다
        def _look(self):
            m, p = self._map_msg, self._get_robot_pose()
            if m is None or p is None:
                return
            i = m.info
            g = M.np.asarray(m.data, M.np.int8).reshape(i.height, i.width)
            if self.eye is None or self.eye.shape != g.shape:
                self.eye = M.np.zeros(g.shape, bool)
            x, y, a = p
            th = a + M.np.deg2rad(M.np.linspace(-40, 40, 81))
            r = M.np.arange(0.3, 4.5, 0.05)[:, None]
            gx = ((x + r * M.np.cos(th) - i.origin.position.x) / i.resolution).astype(int).clip(0, i.width - 1)
            gy = ((y + r * M.np.sin(th) - i.origin.position.y) / i.resolution).astype(int).clip(0, i.height - 1)
            open_ = M.np.cumsum(g[gy, gx] >= 90, axis=0) == 0
            self.eye[gy[open_], gx[open_]] = True

        def _extract_patrol_points(self, grid, blocked, ox, oy, res):
            """안 본 빈칸이 많이 남은 곳을 실제 길이 가까운 순으로. 없으면 탐색 끝."""
            np = M.np
            i = self._map_msg.info
            x0, y0 = round((ox - i.origin.position.x) / res), round((oy - i.origin.position.y) / res)
            h, w = grid.shape
            rx, ry, _ = self._get_robot_pose()
            for p in self.ppl:          # 두세 번만 본 사람: 그 둘레를 '안 본 곳' 으로 되돌려 한 번 더 보러 간다
                if p["hits"] < 4 and p["id"] not in self.again_seen:
                    self.again_seen.add(p["id"])
                    a, b_ = round((p["map_x"] - i.origin.position.x) / res), round((p["map_y"] - i.origin.position.y) / res)
                    cv2.circle(self.eye.view(np.uint8), (a, b_), int(1.2 / res), 0, -1)
                    self.get_logger().info(f"사람 같은 것 ({p['map_x']:.1f}, {p['map_y']:.1f}) 을 {p['hits']}번만 봄 → 다시 보러")
            eye = self.eye[y0:y0 + h, x0:x0 + w]
            yy, xx = np.mgrid[:h, :w]
            X, Y = ox + (xx + .5) * res, oy + (yy + .5) * res
            b, c = self._x_bounds, self._y_bounds
            inside = (X > b[0]) & (X < b[1]) & (Y > c[0]) & (Y < c[1])
            safe = (grid == 0) & ~blocked
            reach = np.zeros_like(safe)
            far = np.full(safe.shape, 1e9, np.float32)
            q = M.deque()
            s = (int((ry - oy) / res), int((rx - ox) / res))
            near = np.argwhere(safe[max(0, s[0]-12):s[0]+13, max(0, s[1]-12):s[1]+13])
            for v in near[:400]:
                v = (v[0] + max(0, s[0]-12), v[1] + max(0, s[1]-12))
                reach[v] = True
                far[v] = 0
                q.append(v)
            while q:
                u, v = q.popleft()
                for d, e in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                    n, o = u + d, v + e
                    if 0 <= n < h and 0 <= o < w and safe[n, o] and not reach[n, o]:
                        reach[n, o] = True
                        far[n, o] = far[u, v] + res
                        q.append((n, o))
            reach &= inside
            left = reach & ~eye
            out = []
            k = int(2.0 / res)
            for _ in range(30):
                if left.sum() * res * res < 1.0:
                    break
                d = np.where(left, far, 1e9)
                n, o = np.unravel_index(d.argmin(), d.shape)
                px, py = X[n, o], Y[n, o]
                area = left[max(0, n-k):n+k, max(0, o-k):o+k].sum() * res * res
                left[np.hypot(X - px, Y - py) < 1.5] = False
                if area < 1.0 or any(M.math.hypot(px - a, py - b_) < 1.5 for a, b_ in self.tried):
                    continue
                # 안 본 덩어리의 가운데를 목표로 (가장자리까지 가면 안쪽을 보게)
                zone = reach & ~eye & (np.hypot(X - px, Y - py) < 2.0)
                m_ = np.hypot(X - X[zone].mean(), Y - Y[zone].mean())
                m_[~zone] = 1e9
                n, o = np.unravel_index(m_.argmin(), m_.shape)
                t = (float(X[n, o]), float(Y[n, o]))
                (out.append(t) if M.math.hypot(t[0] - rx, t[1] - ry) >= 1.5 else None)      # 원본은 1.5 m 안의 지점을 건너뛴다
            rest = (reach & ~eye).sum() * res * res
            self.get_logger().info(f"카메라로 안 본 곳 {rest:.1f} / {reach.sum() * res * res:.0f} m2, 갈 곳 {len(out)}")
            if not out and self.tried and not self.again and rest > 5:
                self.again = True
                self.tried = []
                self.get_logger().info("못 간 곳을 한 번 더")
                return self._extract_patrol_points(grid, blocked, ox, oy, res)
            area = float(reach.sum() * res * res)
            self.big = max(self.big, area)
            if not out and not self.said and area < 0.6 * self.big and self.wait < 40:
                self.wait += 1
                return super()._extract_patrol_points(grid, blocked, ox, oy, res)      # 갈 수 있는 곳이 갑자기 줄었다 = 문이 잠깐 막힘 (상대 로봇 · 잡음). 끝내지 않고 기다린다
            if not out and not self.said and area > 30:
                self.said = True
                self.get_logger().info(f"탐색 끝: 카메라로 안 본 곳 {rest:.1f} m2 남음 (작은 구석 · 길을 못 찾은 곳)")
                self.done.publish(Bool(data=True))
            return out or super()._extract_patrol_points(grid, blocked, ox, oy, res)
    M.Go2GlobalPlanner = Planner
elif kind == "controller":
    # Kept as a CLI compatibility alias; the old velocity-producing controller
    # is no longer imported or run by the integrated stack.
    import nav2_path_follower as M
else:
    raise SystemExit(__doc__)
if hasattr(M, "PROJECT_ROOT"):
    M.PROJECT_ROOT = OUT
sys.exit(M.main())
