#!/usr/bin/env python3
"""기존 매핑·탐색 정책·사람 탐지를 유지하고 경로 계산/추종은 Nav2로 실행한다.

    t1_nodes.py mapper|planner|controller|people [인자...] --ros-args -r ...
덧붙인 것
  - 저장 위치: 원본은 저장소의 ares_maps/ 를 덮어쓴다 → INTEGRATION_OUT/ares_maps (팀 지도 파일을 지키려고)
  - planner, controller: /robot1/explore_gate 의 epoch/enable로 동작한다. 쉬는 동안 '막힘' · '시간 초과' 시계도 멈춘다
  - planner: 탐색 범위 INTEGRATION_BOUNDS (x최소,x최대,y최소,y최대). test1 장면은 먼 벽을 지워 건물 밖으로 나갈 수 있어 남쪽 -5.5 → -2.2, 서쪽 -17.5 → -11.5 (벽 안쪽) 로 좁혔다
  - planner: 지도가 다 차면 카메라가 아직 못 본 곳을 골라 순찰하고, 다 보면 /planner/explore_done 을 낸다
"""
import json, os, sys
import cv2
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "isaac_sim" / "scripts"))
kind = sys.argv.pop(1)
SLAM_ON = "--slam-on" in sys.argv          # 매퍼: SLAM 지도 · 위치로 (run.py --slam on)
if SLAM_ON:
    sys.argv.remove("--slam-on")
OUT = Path(os.path.expanduser(os.environ.get("INTEGRATION_OUT", "~/ares_logs/integration")))
OUT.mkdir(parents=True, exist_ok=True)
from integration_common import exploration_bounds, latched_qos  # noqa: E402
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

    if os.environ.get("INTEGRATION_MAP") or SLAM_ON:          # 병원 전체: 원본의 지도 범위 (32 x 20 m) 를 넓힌다. 칸이 6배라 list 대신 array 로 보낸다
        import array
        import time
        import numpy as np
        B = list(map(float, os.environ.get("INTEGRATION_MAP", "0").split(",")))
        STEP = os.environ.get("INTEGRATION_STEP", "") not in ("", "0")          # --step-layer
        STEP_SRC = os.environ.get("INTEGRATION_STEP_SRC", "depth")             # --step-src: 안 B 높이 지도 입력 depth | ray | both
        import step_layer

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
                self.step = np.zeros((self._h, self._w), np.float32) if STEP else None          # 딛을 수 있는 칸 판단 (--step-layer, 기본 끔)
                self.step_n, self.step_ms, self.step_log = 0, 0.0, 0.0
                LOW = STEP and os.environ.get("INTEGRATION_STEP_LOW", "") not in ("", "0")         # --dwa-low-cost: 주변보다 0.05~0.12 m 높은 낮은 칸도 쌓아 높이와 함께 낸다
                self.low = np.zeros((self._h, self._w), np.float32) if LOW else None
                self.low_h = np.zeros((self._h, self._w), np.float32) if LOW else None
                if STEP:
                    self.get_logger().info("[STEP] 딛을 수 있는 칸 판단 켬: 자기 칸 − 0.15 m 안 하위 5% > 0.12 m, 2.0 m 안 점, 두 장 이상 → 100")
                self.step_at = None
                if STEP and STEP_SRC in ("ray", "both"):           # 시뮬 --step-rays 의 아래로 기울인 광선 라이다
                    from sensor_msgs.msg import PointCloud2
                    self.create_subscription(PointCloud2, "/robot1/step_rays", self._on_step_rays, 2, callback_group=self._pub_cb_group)
                    self.get_logger().info(f"[STEP] 입력: {STEP_SRC} (/robot1/step_rays)")
                self.step_dump = [] if STEP and os.environ.get("INTEGRATION_STEP_DUMP", "") not in ("", "0") else None     # 시험용: 장면마다 점 (칸 · 높이 · 거리) 을 모아 끝날 때 저장
                if STEP and os.environ.get("INTEGRATION_STEP_PUB", "") not in ("", "0"):           # --step-dwa: 로봇 둘레 3 m 의 막힌 칸을 DWA 에 5 Hz
                    from std_msgs.msg import Float32MultiArray
                    self.step_msg = Float32MultiArray
                    self.step_pub = self.create_publisher(Float32MultiArray, "/robot1/step_cells", 1)
                    self.create_timer(0.2, self._publish_step_cells, callback_group=self._pub_cb_group)
                    self.get_logger().info("[STEP] /robot1/step_cells 발행 (3 m, 5 Hz)")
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

            def _tall_lo(self, q):            # 100 으로 내는 깊이 층: 원본 (0.24 m 이상) 과 딛을 수 없는 칸 중 큰 값
                return self._depth_tall_lo[q] if self.step is None else np.maximum(self._depth_tall_lo[q], self.step[q])

            def _on_depth(self, msg):
                super()._on_depth(msg)
                if self.step is not None and STEP_SRC in ("depth", "both"):
                    self._step_frame(msg)

            def _on_step_rays(self, msg):
                """광선 라이다 한 바퀴 (robot1/odom = 지도 좌표의 x, y, z) → 같은 판단. 광선은 칸마다 점이 적어 한 점이어도 쓴다"""
                tf_base = self._lookup_tf_at(self._odom_frame, self._base_frame, msg.header.stamp)
                if tf_base is None or msg.width == 0:
                    return
                P = np.frombuffer(msg.data, dtype="<f4").reshape(-1, 3).T
                bx, by = float(tf_base.transform.translation.x), float(tf_base.transform.translation.y)
                self._step_apply(P, bx, by, min_pts=1, src=1)

            def _step_frame(self, msg):
                """E39 안 B: 장면마다 판단해 로그 오즈로 쌓는다 (step_layer.py). 원본과 같은 점 · 같은 TF · 같은 기울기 거름"""
                t0 = time.perf_counter()
                if self._cam_info is None or msg.height < 10 or msg.width < 10 or msg.encoding != "32FC1":
                    return
                fx, fy, cx, cy, cam_frame = self._cam_info
                tf_cam = self._lookup_tf_at(self._odom_frame, cam_frame, msg.header.stamp)
                tf_base = self._lookup_tf_at(self._odom_frame, self._base_frame, msg.header.stamp)
                if tf_cam is None or tf_base is None:
                    return
                qb = tf_base.transform.rotation
                if 1.0 - 2.0 * (qb.x * qb.x + qb.y * qb.y) < 0.97:
                    return
                d = np.frombuffer(msg.data, dtype=np.dtype(">f4" if msg.is_bigendian else "<f4"))[: msg.height * (msg.step // 4)].reshape(msg.height, msg.step // 4)[:, : msg.width]
                vs, us = np.mgrid[0: d.shape[0]: self._stride, 0: d.shape[1]: self._stride]
                ds = d[vs, us]
                ok = np.isfinite(ds) & (ds >= 0.20) & (ds <= self._depth_max_range)
                if not np.any(ok):
                    return
                Z = ds[ok]
                tc, qc = tf_cam.transform.translation, tf_cam.transform.rotation
                P = self._quat_to_rot(qc.x, qc.y, qc.z, qc.w) @ np.vstack(((us[ok] - cx) * Z / fx, (vs[ok] - cy) * Z / fy, Z)) + np.array([[tc.x], [tc.y], [tc.z]], dtype=np.float32)
                bx, by = float(tf_base.transform.translation.x), float(tf_base.transform.translation.y)
                self._step_apply(P, bx, by, min_pts=2, src=0, t0=t0)

            def _step_apply(self, P, bx, by, min_pts, src, t0=None):
                t0 = t0 or time.perf_counter()
                dist = np.hypot(P[0] - bx, P[1] - by)
                keep = dist > 0.30
                gx = np.floor((P[0][keep] - self._x_min) * self._inv_res).astype(np.int64)
                gy = np.floor((P[1][keep] - self._y_min) * self._inv_res).astype(np.int64)
                inb = (gx >= 0) & (gx < self._w) & (gy >= 0) & (gy < self._h)
                R = step_layer.frame_step_cells(gx[inb], gy[inb], P[2][keep][inb], dist[keep][inb], res=self._res, min_pts=min_pts, with_rise=self.low is not None)
                sy, sx, oy, ox = R[:4]
                if self.step_dump is not None:
                    w2 = dist[keep][inb] <= 2.0
                    self.step_dump.append((self._now_sec(), bx, by, gx[inb][w2].astype(np.int32), gy[inb][w2].astype(np.int32), P[2][keep][inb][w2].astype(np.float32), dist[keep][inb][w2].astype(np.float32), src))
                t1 = time.perf_counter(); self.step_calc_ms = getattr(self, "step_calc_ms", 0.0) + (t1 - t0) * 1000
                with self._lock:
                    self.step_wait_ms = getattr(self, "step_wait_ms", 0.0) + (time.perf_counter() - t1) * 1000
                    self.step[sy, sx] = np.clip(self.step[sy, sx] + step_layer.HIT, step_layer.LO, step_layer.HI)
                    self.step[oy, ox] = np.clip(self.step[oy, ox] - step_layer.MISS, step_layer.LO, step_layer.HI)
                    if self.low is not None:          # 낮은 칸: 막힘과 같은 쌓기 (두 장 이상), 높이는 마지막 값
                        lo = R[4] > step_layer.LOW_RISE
                        ly, lx = oy[lo], ox[lo]
                        self.low[ly, lx] = np.clip(self.low[ly, lx] + step_layer.HIT, step_layer.LO, step_layer.HI)
                        self.low_h[ly, lx] = R[4][lo]
                        self.low[oy[~lo], ox[~lo]] = np.clip(self.low[oy[~lo], ox[~lo]] - step_layer.MISS, step_layer.LO, step_layer.HI)
                    self._depth_seen[sy, sx] = True
                    self._depth_seen[oy, ox] = True
                    self.grow(bx, by, 2.5)
                    self._dirty = True
                    self.step_at = (bx, by)
                self.step_n += 1
                self.step_ms += (time.perf_counter() - t0) * 1000
                now = time.time()
                if now - self.step_log > 10.0:
                    self.step_log = now
                    self.get_logger().info(f"[STEP] 장면 {self.step_n}, 평균 {self.step_ms / self.step_n:.1f} ms (계산 {self.step_calc_ms / self.step_n:.1f}, 잠금 대기 {self.step_wait_ms / self.step_n:.1f}), 막힌 칸 {int((self.step >= step_layer.OCC).sum())}")

            def _publish_step_cells(self):
                if self.step_at is None:
                    return
                bx, by = self.step_at
                r = int(3.0 * self._inv_res)
                i, j = int((by - self._y_min) * self._inv_res), int((bx - self._x_min) * self._inv_res)
                i0, j0 = max(0, i - r), max(0, j - r)
                win = (slice(i0, i + r + 1), slice(j0, j + r + 1))
                with self._lock:
                    blk = self.step[win] >= step_layer.OCC
                    yy, xx = np.nonzero(blk)
                    if self.low is not None:
                        ly, lx = np.nonzero((self.low[win] >= step_layer.OCC) & ~blk)
                        lh = self.low_h[win][ly, lx]
                xy = np.column_stack((self._x_min + (xx + j0 + 0.5) * self._res, self._y_min + (yy + i0 + 0.5) * self._res))
                if self.low is None:
                    xy = xy[np.hypot(xy[:, 0] - bx, xy[:, 1] - by) <= 3.0].astype(np.float32)
                    self.step_pub.publish(self.step_msg(data=xy.ravel().tolist()))
                    return
                # --dwa-low-cost: (x, y, 높이) 세 개씩. 막힌 칸은 높이 1.0 (> 0.12), 낮은 칸은 0.05~0.12. layout 이름 "xyh" 로 알린다
                lxy = np.column_stack((self._x_min + (lx + j0 + 0.5) * self._res, self._y_min + (ly + i0 + 0.5) * self._res))
                xyh = np.vstack((np.column_stack((xy, np.ones(len(xy)))), np.column_stack((lxy, lh))))
                xyh = xyh[np.hypot(xyh[:, 0] - bx, xyh[:, 1] - by) <= 3.0].astype(np.float32)
                from std_msgs.msg import MultiArrayDimension
                m = self.step_msg(data=xyh.ravel().tolist())
                m.layout.dim = [MultiArrayDimension(label="xyh", size=len(xyh), stride=3)]
                self.step_pub.publish(m)

            def save_map_files(self, tag="latest"):
                out = super().save_map_files(tag)
                if tag == "latest" and (self.step is not None or os.environ.get("INTEGRATION_GRID_DUMP")) and self.full is not None:
                    try:              # 65 · 100 을 가르는 격자 그대로 (pgm 은 둘 다 '막힘')
                        with self._lock:
                            np.savez_compressed(OUT / "ares_maps" / "grid_latest.npz", grid=self.full, x_min=self._x_min, y_min=self._y_min, res=self._res,
                                                step=(self.step >= step_layer.OCC) if self.step is not None else np.zeros(0, bool))
                    except Exception as e:
                        self.get_logger().warning(f"격자 저장 실패: {e}")
                if tag == "latest" and self.step_dump:
                    try:
                        D = self.step_dump; n = np.array([len(f[3]) for f in D])
                        np.savez_compressed(OUT / "step_frames.npz", src=np.array([f[7] for f in D]), t=np.array([f[0] for f in D]), bx=np.array([f[1] for f in D]), by=np.array([f[2] for f in D]), n=n,
                                            gx=np.concatenate([f[3] for f in D]), gy=np.concatenate([f[4] for f in D]), z=np.concatenate([f[5] for f in D]), d=np.concatenate([f[6] for f in D]),
                                            x_min=self._x_min, y_min=self._y_min, res=self._res)
                    except Exception as e:
                        self.get_logger().warning(f"장면 점 저장 실패: {e}")
                return out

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
                    ls, ds, ll, dt = self._lidar_seen[q], self._depth_seen[q], self._lidar_lo[q], self._tall_lo(q)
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
        if SLAM_ON:
            from nav_msgs.msg import Odometry

            class _NoTF:            # map → robot1/odom 은 slam_toolbox 만 낸다
                def __init__(self, *a): pass
                def sendTransform(self, *a): pass
            M.StaticTransformBroadcaster = _NoTF

            class SlamMapper(Mapper):
                """--slam on: 벽과 빈칸은 slam_toolbox 의 /map 을 쓰고, 이 노드는 SLAM 위치 기준으로 깊이 장애물 (낮은 잔해 · 탁자) 만 쌓는다.
                내는 것  /map_fused (SLAM 지도 + 깊이 장애물. 탐색기 · Nav2 · 웹이 쓴다),  /slam/map (SLAM 지도 그대로, 웹의 'SLAM 지도' 단추용)"""
                def __init__(self, *a, **k):
                    self.slam = None; self.fresh = False; self.sent = -99.0; super().__init__(*a, **k); self.obs = np.full((self._h, self._w), -1, np.int8); self.was2 = np.zeros((self._h, self._w), bool); self.at2 = None
                    self.destroy_publisher(self._map_pub); self._map_pub = self.create_publisher(M.OccupancyGrid, "/map_fused", LATCH); self._slam_pub = self.create_publisher(M.OccupancyGrid, "/slam/map", LATCH)
                    self.create_subscription(Odometry, "/robot2/odom", self.on_odom2, M.qos_profile_sensor_data, callback_group=self._pub_cb_group); self.create_subscription(M.OccupancyGrid, "/map", self.on_slam, LATCH, callback_group=self._pub_cb_group)

                def on_odom2(self, m):
                    """robot2 가 밟은 자리는 빈칸. 라이다 점에서 robot2 를 지우므로 그 자리가 '모름' 으로 남아 기지가 '몸이 안 들어가는 틈' 이 된다 (map → robot2/odom 은 고정, 0)"""
                    p = m.pose.pose.position
                    if self.at2 and M.math.hypot(p.x - self.at2[0], p.y - self.at2[1]) < 0.2: return
                    self.at2 = (p.x, p.y); j, i, r = int((p.x - self._x_min) * self._inv_res), int((p.y - self._y_min) * self._inv_res), int(0.6 * self._inv_res)
                    with self._lock: self.was2[max(0, i - r):max(0, i + r + 1), max(0, j - r):max(0, j + r + 1)] = True; self.grow(p.x, p.y, 1.0)

                def on_slam(self, m):
                    """SLAM 지도 (크기 · 원점이 자란다) 를 이 노드의 격자에 옮긴다. 칸 크기는 같고 원점이 칸의 일부만큼 다를 수 있다"""
                    i = m.info; g = np.asarray(m.data, np.int8).reshape(i.height, i.width); out = np.full((self._h, self._w), -1, np.int8); X = self._x_min + (np.arange(self._w) + .5) * self._res; Y = self._y_min + (np.arange(self._h) + .5) * self._res
                    c, v = np.floor((X - i.origin.position.x) / i.resolution).astype(int), np.floor((Y - i.origin.position.y) / i.resolution).astype(int); cx, vy = np.flatnonzero((c >= 0) & (c < i.width)), np.flatnonzero((v >= 0) & (v < i.height)); out[np.ix_(vy, cx)] = g[np.ix_(v[vy], c[cx])]
                    with self._lock: self.slam = out; self.fresh = self._dirty = True; np.greater_equal(out, 0, out=self._lidar_seen)
                    if self._now_sec() - self.sent > 5.0: self.sent = self._now_sec(); self._slam_pub.publish(m)

                def _lookup_tf_at(self, target, source, stamp):
                    """센서 시각의 odom → 센서 (정확히) 에 지금의 map → odom 을 곱한다. map → odom 은 천천히 바뀌고 SLAM 이 늦게 내므로 그 시각을 기다리지 않는다"""
                    if super()._lookup_tf_at(target, source, stamp) is None: return None
                    try: return self._tf_buffer.lookup_transform_full(self._map_frame, M.Time(), source, M.Time.from_msg(stamp), target)
                    except M.TransformException: return None

                def _on_scan(self, msg): pass           # 벽은 SLAM 이 맡는다

                def _build_occupancy_array(self):
                    if self.full is None: self.full = np.full((self._h, self._w), -1, np.int8)
                    if self.box:
                        q = (slice(*self.box[:2]), slice(*self.box[2:])); ds, dl = self._depth_seen[q], self._depth_lo[q]; tall = ds & (self._tall_lo(q) >= 1.15); low = ds & (dl >= 1.15) & ~tall; o = np.full(ds.shape, -1, np.int8); o[ds & (dl <= -0.25) & ~tall] = 0; o[low] = 65; o[tall] = 100; self.obs[q] = o
                    if self.slam is not None and (self.box or self.fresh):
                        q = (slice(None), slice(None)) if self.fresh else q; self.fresh = False; g, o = self.slam[q].copy(), self.obs[q]; g[(g < 0) & ((o == 0) | self.was2[q])] = 0; g[(o == 65) & (g < 90)] = 65; g[o == 100] = 100; self.full[q] = g
                    self.box = None; return self.full.copy().view(Grid), 0, 0

                def _publish_map(self):
                    if self.slam is not None: super()._publish_map()            # SLAM 지도가 오기 전에는 내지 않는다
            Mapper = SlamMapper
        M.LightweightFusion2DMapper = Mapper
elif kind == "people":
    import go2_hospital_person_mapper as M
    if "--imgsz" in sys.argv:           # 원본은 imgsz=416 으로 고정되어 있다
        k = sys.argv.index("--imgsz")
        SZ = int(sys.argv[k + 1])
        del sys.argv[k:k + 2]
        import ultralytics
        _pred = ultralytics.YOLO.predict
        ultralytics.YOLO.predict = lambda self, *a, **q: _pred(self, *a, **{**q, "imgsz": SZ})
    if "--thermal-gate" in sys.argv:    # YOLO 박스마다 열화상 (go2_thermal_ros.py, 같은 RGB 시각) 에서 사람 체온 화소 비율을 보고 모자라면 버린다 (thermal_gate.py)
        import collections
        import numpy as np
        import thermal_gate as TG
        k = sys.argv.index("--thermal-gate"); TMIN, TMAX, RATIO = (float(v) for v in sys.argv[k + 1:k + 4]); del sys.argv[k:k + 4]
        from sensor_msgs.msg import Image as _Img

        class ThermalGated(M.HospitalPersonMapper):
            def __init__(self, *a, **q):
                super().__init__(*a, **q)
                self.temps = collections.deque(maxlen=12); self.rgb_t = 0.0; self.tn = [0, 0, 0]
                self.tlog = open(OUT / "thermal_gate.csv", "a"); self.tlog.write("t,conf,ratio,temp_c,ok,x0,y0,x1,y1\n")
                self.create_subscription(_Img, "/robot1/camera/thermal/temperature", self._on_temp, 5)
                model, gate = self._model, self
                class Gated:            # predict 결과에서 사람 온도가 모자란 박스를 뺀다. 나머지 (깊이 · 지도 핀) 는 원본 그대로
                    def __getattr__(_, n): return getattr(model, n)
                    def predict(_, frame, **q):
                        r = model.predict(frame, **q); return [gate._gate(r[0], frame.shape[1], frame.shape[0])]
                self._model = Gated()
                self.get_logger().info(f"[THERMAL-GATE] 박스 안 {TMIN:.0f} ~ {TMAX:.0f} 도 화소가 {RATIO:.0%} 넘는 YOLO 박스만 사람 후보로")

            def _on_temp(self, m):
                self.temps.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, np.frombuffer(m.data, np.float32).reshape(m.height, m.width).copy()))

            def _on_rgb(self, msg):
                self.rgb_t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9; super()._on_rgb(msg)

            def _gate(self, r, w, h):
                if r.boxes is None or not len(r.boxes): return r
                T = TG.nearest(list(self.temps), self.rgb_t); keep = []
                for i, (b, c) in enumerate(zip(r.boxes.xyxy.tolist(), r.boxes.conf.tolist())):
                    ratio, tc = TG.box_person_ratio(T, b, w, h, TMIN, TMAX) if T is not None else (None, None); ok = TG.is_person(ratio, RATIO)
                    self.tn[0] += 1; self.tn[1 if ok else 2] += 1
                    self.tlog.write(f"{self.rgb_t:.2f},{c:.3f},{'' if ratio is None else f'{ratio:.3f}'},{'' if tc is None else f'{tc:.1f}'},{int(ok)},{b[0]:.0f},{b[1]:.0f},{b[2]:.0f},{b[3]:.0f}\n"); self.tlog.flush()
                    if ok: keep.append(i)
                    else: self.get_logger().info(f"[THERMAL-GATE] 버림: YOLO {c:.2f}, 사람 온도 화소 {'열화상 없음' if ratio is None else f'{ratio:.0%}'} (박스 {self.tn[0]}개 중 통과 {self.tn[1]} · 버림 {self.tn[2]})")
                return r[keep]
        M.HospitalPersonMapper = ThermalGated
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
