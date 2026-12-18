#!/usr/bin/env python3
"""Process 1 (Background Global Planner, 2.5 Hz): Frontier Exploration + 2D A* Path Planner.

Decoupled OS process from go2_local_controller.py (Method A: Zero Python GIL contention!):
- Subscribes to /map (360° LiDAR + 2.5D Depth fused OccupancyGrid), /tf, and /planner/replan_request.
- Slices active explored bounding box before inflation/BFS/A* so planning stays fast (~10-25ms)
  even on a fixed 640x400 RViz-flicker-free map!
- Uses 100% ROS clock (use_sim_time compatible) for all timeouts & replanning intervals.
- Publishes /explorer_path (nav_msgs/Path), /planner/state (String: ACTIVE|SCAN|DONE),
  and /frontier_markers (yellow candidates + cyan target cylinder).
"""

import argparse
import heapq
import math
import os
import sys
import threading
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import Point, PointStamped, PoseStamped
from nav_msgs.msg import OccupancyGrid, Path as NavPath
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray


def lethal_cells(clearance_m: float, res: float, ceil: bool = False) -> int:
    """막힘 부풀리기 칸 수. 원래는 버림 (0.28 m / 0.05 = 5.6 → 5칸 = 0.25 m), ceil 이면 올림 (6칸 = 0.30 m)."""
    x = clearance_m / res
    return max(1, math.ceil(x - 1e-6) if ceil else int(x + 1e-9))


def dilate_mask(mask: np.ndarray, radius_cells: int) -> np.ndarray:
    """Fast separable binary dilation in pure NumPy."""
    if radius_cells <= 0 or not np.any(mask):
        return mask
    h, w = mask.shape
    padded = np.pad(mask, radius_cells, mode="constant", constant_values=False)
    horiz = np.zeros((h + 2 * radius_cells, w), dtype=bool)
    for dx in range(2 * radius_cells + 1):
        horiz |= padded[:, dx : dx + w]
    out = np.zeros_like(mask, dtype=bool)
    for dy in range(2 * radius_cells + 1):
        out |= horiz[dy : dy + h, :]
    return out


def astar_2d(
    blocked: np.ndarray,
    soft_cost: np.ndarray,
    start: tuple[int, int],
    goal: tuple[int, int],
    max_expansions: int = 60000,
) -> list[tuple[int, int]] | None:
    """8-connected 2D A* on cropped sub-grid coordinates (gx, gy)."""
    h, w = blocked.shape
    sx, sy = start
    gx, gy = goal
    if not (0 <= sx < w and 0 <= sy < h and 0 <= gx < w and 0 <= gy < h):
        return None
    if blocked[gy, gx]:
        return None

    start_idx = sy * w + sx
    goal_idx = gy * w + gx
    if start_idx == goal_idx:
        return [start]

    g_score = {start_idx: 0.0}
    came_from: dict[int, int] = {}
    heap: list[tuple[float, int]] = [(math.hypot(gx - sx, gy - sy), start_idx)]
    closed: set[int] = set()

    neighbors = (
        (1, 0, 1.0),
        (-1, 0, 1.0),
        (0, 1, 1.0),
        (0, -1, 1.0),
        (1, 1, 1.4142),
        (1, -1, 1.4142),
        (-1, 1, 1.4142),
        (-1, -1, 1.4142),
    )

    expansions = 0
    while heap and expansions < max_expansions:
        _, cur = heapq.heappop(heap)
        if cur in closed:
            continue
        if cur == goal_idx:
            path = []
            node = cur
            while node in came_from:
                path.append((node % w, node // w))
                node = came_from[node]
            path.append(start)
            path.reverse()
            return path

        closed.add(cur)
        expansions += 1
        cx, cy = cur % w, cur // w
        cur_g = g_score[cur]

        for dx, dy, step_cost in neighbors:
            nx, ny = cx + dx, cy + dy
            if nx < 0 or nx >= w or ny < 0 or ny >= h:
                continue
            n_idx = ny * w + nx
            if n_idx in closed:
                continue
            if blocked[ny, nx]:
                # Allow escaping if robot start is slightly inside obstacle inflation margin
                if abs(nx - sx) > 8 or abs(ny - sy) > 8:
                    continue
            tentative_g = cur_g + step_cost + float(soft_cost[ny, nx])
            if tentative_g < g_score.get(n_idx, float("inf")):
                g_score[n_idx] = tentative_g
                came_from[n_idx] = cur
                f = tentative_g + math.hypot(gx - nx, gy - ny)
                heapq.heappush(heap, (f, n_idx))

    return None


def smooth_path(points: list[tuple[float, float]], iterations: int = 3) -> list[tuple[float, float]]:
    if len(points) <= 2:
        return points
    pts = [list(p) for p in points]
    for _ in range(iterations):
        new_pts = [pts[0]]
        for i in range(1, len(pts) - 1):
            x = 0.25 * pts[i - 1][0] + 0.50 * pts[i][0] + 0.25 * pts[i + 1][0]
            y = 0.25 * pts[i - 1][1] + 0.50 * pts[i][1] + 0.25 * pts[i + 1][1]
            new_pts.append([x, y])
        new_pts.append(pts[-1])
        pts = new_pts
    return [(p[0], p[1]) for p in pts]


class Go2GlobalPlanner(Node):
    def __init__(
        self,
        base_frame: str = "base",
        min_cluster_cells: int = 10,
        lethal_clearance_m: float = 0.28,
        soft_clearance_m: float = 0.60,
        goal_timeout_s: float = 35.0,
        replan_period_s: float = 1.2,
        explore_x_bounds: tuple[float, float] = (-17.5, 9.5),
        explore_y_bounds: tuple[float, float] = (-5.5, 9.5),
        wall_side: str = "left",
    ) -> None:
        super().__init__("go2_global_planner")
        self._base_frame = base_frame
        self._min_cluster_cells = min_cluster_cells
        # 시험용 (기본은 원래 그대로): INTEGRATION_ASTAR_LETHAL=막힘 부풀리기 [m], INTEGRATION_ASTAR_CEIL=1 이면 칸 수를 올림 (0.28 m 가 5칸 = 0.25 m 로 버려지는 것을 6칸으로)
        self._lethal_clearance_m = float(os.environ.get("INTEGRATION_ASTAR_LETHAL") or lethal_clearance_m)
        self._lethal_ceil = os.environ.get("INTEGRATION_ASTAR_CEIL", "") not in ("", "0")
        self._soft_clearance_m = soft_clearance_m
        self._goal_timeout_s = goal_timeout_s
        self._replan_period_s = replan_period_s
        self._x_bounds = explore_x_bounds
        self._y_bounds = explore_y_bounds
        self._wall_side = "right" if wall_side == "right" else "left"
        self._wall_sign = 1.0 if self._wall_side == "left" else -1.0

        self._lock = threading.Lock()
        self._map_msg: OccupancyGrid | None = None
        self._target: tuple[float, float] | None = None
        self._path_world: list[tuple[float, float]] = []
        self._candidates: list[tuple[float, float, int, float]] = []  # (gx, gy, cluster_cells, unknown_m2)
        self._blacklist: list[tuple[float, float]] = []
        self._blacklist_retries: int = 0
        self._visited_pts: list[tuple[float, float]] = []
        self._pending_request: str | None = None

        self._start_sim: float | None = None
        self._target_assigned_sim: float = 0.0
        self._last_replan_sim: float = 0.0
        self._last_costmap_pub_sim: float = 0.0
        self._dead_end_check_until_sim: float = 0.0
        self._dead_end_checked_pts: list[tuple[float, float]] = []
        self._patrol_waypoints: list[tuple[float, float]] = []
        self._patrol_idx: int = 0
        self._in_patrol_mode: bool = False
        self._no_frontier_since_sim: float | None = None
        self._step_count: int = 0
        self._finished: bool = False

        self._tf_buffer = Buffer(cache_time=Duration(seconds=30.0))
        self._tf_listener = TransformListener(self._tf_buffer, self)

        self._sub_cb_group = MutuallyExclusiveCallbackGroup()
        self._plan_cb_group = MutuallyExclusiveCallbackGroup()

        tl_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            OccupancyGrid, "/map", self._on_map, tl_qos, callback_group=self._sub_cb_group
        )
        self.create_subscription(
            String, "/planner/replan_request", self._on_replan_request, 10, callback_group=self._sub_cb_group
        )

        self._path_pub = self.create_publisher(NavPath, "/explorer_path", tl_qos)
        self._costmap_pub = self.create_publisher(OccupancyGrid, "/costmap", tl_qos)
        self._retreat_pub = self.create_publisher(PointStamped, "/planner/retreat_point", tl_qos)
        self._state_pub = self.create_publisher(String, "/planner/state", tl_qos)
        self._marker_pub = self.create_publisher(MarkerArray, "/frontier_markers", 10)

        # 2.5 Hz background planning loop in dedicated thread group
        self._timer = self.create_timer(0.40, self._plan_tick, callback_group=self._plan_cb_group)
        self.get_logger().info(
            f"[GLOBAL-PLANNER] Firefighter Wall-Follow ({self._wall_side.upper()}-wall) + Breadcrumb Safety ready | "
            f"bounds x={self._x_bounds}, y={self._y_bounds} | publishing /costmap & /planner/retreat_point"
        )

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_map(self, msg: OccupancyGrid) -> None:
        if msg.info.width > 0 and msg.info.height > 0:
            with self._lock:
                self._map_msg = msg

    def _on_replan_request(self, msg: String) -> None:
        req = msg.data.strip().lower()
        with self._lock:
            if req == "blacklist":
                self._pending_request = "blacklist"
            elif self._pending_request != "blacklist":
                self._pending_request = "replan"

    def _get_robot_pose(self) -> tuple[float, float, float] | None:
        try:
            tf = self._tf_buffer.lookup_transform("map", self._base_frame, Time())
        except TransformException:
            return None
        t = tf.transform.translation
        q = tf.transform.rotation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )
        return float(t.x), float(t.y), yaw

    def _is_blacklisted(self, x: float, y: float, radius: float = 1.0) -> bool:
        return any(math.hypot(x - bx, y - by) < radius for bx, by in self._blacklist)

    def _in_hospital_bounds(self, x: float, y: float) -> bool:
        return (self._x_bounds[0] <= x <= self._x_bounds[1]) and (self._y_bounds[0] <= y <= self._y_bounds[1])

    def _record_visited(self, rx: float, ry: float) -> None:
        if not self._visited_pts or math.hypot(rx - self._visited_pts[-1][0], ry - self._visited_pts[-1][1]) >= 0.60:
            self._visited_pts.append((rx, ry))
            # Publish safest recent entry Breadcrumb (1.2m ~ 2.8m back along trail) for retreat escape
            retreat = self._pick_retreat_point(rx, ry)
            if retreat is not None:
                msg = PointStamped()
                msg.header.stamp = self.get_clock().now().to_msg()
                msg.header.frame_id = "map"
                msg.point.x = retreat[0]
                msg.point.y = retreat[1]
                msg.point.z = 0.0
                self._retreat_pub.publish(msg)

    def _pick_retreat_point(self, rx: float, ry: float) -> tuple[float, float] | None:
        """Return a safe recent Breadcrumb ~1.2-2.8m back along the robot's entry trail."""
        if len(self._visited_pts) < 2:
            return None
        for vx, vy in reversed(self._visited_pts[:-1]):
            d = math.hypot(rx - vx, ry - vy)
            if 1.15 <= d <= 3.0:
                return vx, vy
        return self._visited_pts[-2]

    def _min_dist_to_visited(self, x: float, y: float) -> float:
        if not self._visited_pts:
            return 99.0
        return min(math.hypot(x - vx, y - vy) for vx, vy in self._visited_pts)

    def _build_cropped_cost_layers(
        self, m: OccupancyGrid, rx: float, ry: float, now_sim: float
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, float, float, float] | None:
        """Build inflated Nav2-style costmap + wall-hugging band + Breadcrumb free-corridor guarantee."""
        w, h = m.info.width, m.info.height
        res = max(m.info.resolution, 1e-3)
        full = np.asarray(m.data, dtype=np.int8).reshape((h, w))
        known = full != -1
        if not np.any(known):
            return None

        ys, xs = np.nonzero(known)
        rx_c = int((rx - m.info.origin.position.x) / res)
        ry_c = int((ry - m.info.origin.position.y) / res)
        pad = int(1.2 / res)
        x0 = max(0, min(int(xs.min()), rx_c) - pad)
        x1 = min(w, max(int(xs.max()), rx_c) + pad + 1)
        y0 = max(0, min(int(ys.min()), ry_c) - pad)
        y1 = min(h, max(int(ys.max()), ry_c) + pad + 1)

        grid = full[y0:y1, x0:x1]
        ox = m.info.origin.position.x + x0 * res
        oy = m.info.origin.position.y + y0 * res
        gh, gw = grid.shape

        # Hard lethal obstacles (walls + tall furniture, grid >= 90) vs avoidable/climbable low debris (50..89)
        hard_occ = grid >= 90
        low_debris = (grid >= 50) & (grid < 90)
        lethal_r = lethal_cells(self._lethal_clearance_m, res, self._lethal_ceil)
        mid_r = max(lethal_r + 1, int(0.45 / res))
        soft_r = max(mid_r + 1, int(self._soft_clearance_m / res))

        lethal_mask = dilate_mask(hard_occ, lethal_r)
        mid_mask = dilate_mask(hard_occ, mid_r)
        soft_mask = dilate_mask(hard_occ, soft_r)
        debris_buf = dilate_mask(low_debris, max(1, int(0.20 / res)))

        # Breadcrumb Safety Guarantee: keep the robot's actual proven entry trail centerline (0.18m)
        # open in lethal_mask (except solid hard_occ) so a doorway Go2 entered NEVER seals shut behind it!
        bc_r = max(1, int(0.18 / res))
        for vx, vy in self._visited_pts[-120:]:
            gx = int((vx - ox) / res)
            gy = int((vy - oy) / res)
            bx0, bx1 = max(0, gx - bc_r), min(gw, gx + bc_r + 1)
            by0, by1 = max(0, gy - bc_r), min(gh, gy + bc_r + 1)
            if bx0 < bx1 and by0 < by1:
                lethal_mask[by0:by1, bx0:bx1] &= hard_occ[by0:by1, bx0:bx1]

        # Wall-proximity band (0.35m..1.85m from hard walls) for firefighter wall-following preference
        wall_near = dilate_mask(hard_occ, max(2, int(1.85 / res))) & (~lethal_mask)
        wall_lane = dilate_mask(hard_occ, max(2, int(1.15 / res))) & (~mid_mask)

        # A* gently prefers hugging the 0.55~1.15m wall lane (+0.40 penalty in open center far from walls)
        # while strictly avoiding walls & preferring to route around low debris (+10.0)
        soft_cost = np.full(grid.shape, 0.40, dtype=np.float32)
        soft_cost[wall_lane] = 0.0
        soft_cost[soft_mask] += 1.8
        soft_cost[mid_mask] += 3.0
        soft_cost[debris_buf] += 6.0
        soft_cost[low_debris] += 10.0
        soft_cost[grid == -1] += 2.0

        # Publish Nav2-style inflated Costmap (/costmap) to RViz at ~2 Hz (cyan/pink/red overlay!)
        if now_sim - self._last_costmap_pub_sim >= 0.50:
            self._last_costmap_pub_sim = now_sim
            cm_full = np.full((h, w), -1, dtype=np.int8)
            cm_sub = np.full(grid.shape, -1, dtype=np.int8)
            cm_sub[grid == 0] = 0
            cm_sub[soft_mask & (grid != -1)] = 35
            cm_sub[mid_mask] = 68
            cm_sub[debris_buf] = 80
            cm_sub[lethal_mask] = 99
            cm_sub[hard_occ] = 100
            cm_full[y0:y1, x0:x1] = cm_sub

            cm_msg = OccupancyGrid()
            cm_msg.header.stamp = self.get_clock().now().to_msg()
            cm_msg.header.frame_id = "map"
            cm_msg.info = m.info
            cm_msg.data = cm_full.ravel().tolist()
            self._costmap_pub.publish(cm_msg)

        return grid, lethal_mask, soft_cost, wall_near, ox, oy, res

    def _unknown_area_m2(
        self, grid: np.ndarray, ox: float, oy: float, res: float, x: float, y: float, radius_m: float = 2.0
    ) -> float:
        """Compute true unmapped (-1) area in m^2 strictly INSIDE active hospital bounds."""
        h, w = grid.shape
        cx, cy = int((x - ox) / res), int((y - oy) / res)
        r = max(1, int(radius_m / res))
        # Clamp query box to active hospital interior bounds so pruned outer void is NEVER counted!
        bx0 = max(0, int((self._x_bounds[0] - ox) / res))
        bx1 = min(w, int((self._x_bounds[1] - ox) / res))
        by0 = max(0, int((self._y_bounds[0] - oy) / res))
        by1 = min(h, int((self._y_bounds[1] - oy) / res))

        x0, x1 = max(bx0, cx - r), min(bx1, cx + r + 1)
        y0, y1 = max(by0, cy - r), min(by1, cy + r + 1)
        if x0 >= x1 or y0 >= y1:
            return 0.0
        sub = grid[y0:y1, x0:x1]
        unk_in = int(np.count_nonzero(sub == -1))
        return unk_in * (res * res)

    def _find_frontiers(
        self,
        grid: np.ndarray,
        lethal_mask: np.ndarray,
        wall_near: np.ndarray,
        ox: float,
        oy: float,
        res: float,
        rx: float,
        ry: float,
        yaw: float,
    ) -> list[tuple[float, float, int, float]]:
        h, w = grid.shape
        free = (grid >= 0) & (grid < 50)
        unknown = grid == -1

        adj_unknown = np.zeros_like(free)
        adj_unknown[1:, :] |= unknown[:-1, :]
        adj_unknown[:-1, :] |= unknown[1:, :]
        adj_unknown[:, 1:] |= unknown[:, :-1]
        adj_unknown[:, :-1] |= unknown[:, 1:]

        frontier_mask = free & (~lethal_mask) & adj_unknown
        fy, fx = np.nonzero(frontier_mask)
        if len(fx) == 0:
            return []

        visited = np.zeros((h, w), dtype=bool)
        local_zone: list[tuple[float, float, int, float, float]] = []
        far_zone: list[tuple[float, float, int, float, float]] = []
        local_radius_m = 6.5

        for sy, sx in zip(fy.tolist(), fx.tolist()):
            if visited[sy, sx]:
                continue
            q = deque([(sy, sx)])
            visited[sy, sx] = True
            cells: list[tuple[int, int]] = []
            while q:
                cy, cx = q.popleft()
                cells.append((cy, cx))
                for dy in (-1, 0, 1):
                    for dx in (-1, 0, 1):
                        if dy == 0 and dx == 0:
                            continue
                        ny, nx = cy + dy, cx + dx
                        if 0 <= ny < h and 0 <= nx < w and not visited[ny, nx] and frontier_mask[ny, nx]:
                            visited[ny, nx] = True
                            q.append((ny, nx))

            if len(cells) < self._min_cluster_cells:
                continue

            mean_cx = sum(c[1] for c in cells) / len(cells)
            mean_cy = sum(c[0] for c in cells) / len(cells)
            best_c = min(cells, key=lambda c: (c[1] - mean_cx) ** 2 + (c[0] - mean_cy) ** 2)
            gx = ox + (best_c[1] + 0.5) * res
            gy = oy + (best_c[0] + 0.5) * res
            if not self._in_hospital_bounds(gx, gy):
                continue
            dist = math.hypot(gx - rx, gy - ry)
            if dist < 1.10 or self._is_blacklisted(gx, gy):
                continue

            # True unmapped (-1) area inside hospital bounds around this frontier
            unk_m2 = self._unknown_area_m2(grid, ox, oy, res, gx, gy, radius_m=2.0)
            if unk_m2 < 0.70:
                continue

            # Penalize spots Go2 already physically stood on (prevents island looping & revisiting!)
            vis_dist = self._min_dist_to_visited(gx, gy)
            novelty_factor = 0.15 if vis_dist < 1.8 else 1.0

            # Firefighter Wall-Following Rule (Left-Hand or Right-Hand Search):
            # signed_ang > 0 means ON the chosen wall side (e.g. Left doorway for left-wall rule!)
            angle_to = math.atan2(gy - ry, gx - rx)
            rel_ang = math.atan2(math.sin(angle_to - yaw), math.cos(angle_to - yaw))
            signed_ang = self._wall_sign * rel_ang
            signed_deg = math.degrees(signed_ang)

            if 20.0 <= signed_deg <= 115.0:
                # Priority 1: Opening/doorway on the followed wall -> enter room systematically!
                dir_bonus = 2.20
            elif -25.0 <= signed_deg < 20.0:
                # Priority 2: Straight ahead along the wall
                dir_bonus = 1.65
            elif -115.0 <= signed_deg < -25.0:
                # Priority 3: Opposite corner turn when front wall blocks
                dir_bonus = 1.00
            else:
                # Priority 4: Behind / turn around (dead-end only)
                dir_bonus = 0.35

            # Wall-hugging bonus: prefer frontiers near walls/doorways (0.35~1.85m) over empty room centers
            wall_bonus = 1.55 if wall_near[best_c[0], best_c[1]] else 0.85

            gain = (min(unk_m2, 8.0) ** 0.70) * (1.0 + 0.012 * min(len(cells), 120))
            score = (gain * dir_bonus * wall_bonus * novelty_factor) / ((1.0 + dist) ** 1.50)
            item = (gx, gy, len(cells), unk_m2, score)
            if dist <= local_radius_m:
                local_zone.append(item)
            else:
                far_zone.append(item)

        local_zone.sort(key=lambda c: c[4], reverse=True)
        far_zone.sort(key=lambda c: c[4], reverse=True)
        ordered = local_zone + far_zone
        return [(c[0], c[1], c[2], c[3]) for c in ordered]

    def _has_forward_passage(
        self,
        candidates: list[tuple[float, float, int, float]],
        rx: float,
        ry: float,
        yaw: float,
        max_dist: float = 7.0,
    ) -> list[tuple[float, float, int, float]]:
        """Return candidate frontiers continuing along the followed wall (wall-side doorway or straight ahead)."""
        fwd = []
        for c in candidates:
            gx, gy = c[0], c[1]
            dist = math.hypot(gx - rx, gy - ry)
            if dist > max_dist:
                continue
            ang = math.atan2(gy - ry, gx - rx)
            signed_deg = math.degrees(self._wall_sign * math.atan2(math.sin(ang - yaw), math.cos(ang - yaw)))
            if -35.0 <= signed_deg <= 115.0:
                fwd.append(c)
        return fwd

    def _already_camera_checked(self, rx: float, ry: float, radius_m: float = 2.5) -> bool:
        return any(math.hypot(rx - cx, ry - cy) < radius_m for cx, cy in self._dead_end_checked_pts)

    def _extract_patrol_points(
        self, grid: np.ndarray, blocked: np.ndarray, ox: float, oy: float, res: float
    ) -> list[tuple[float, float]]:
        """Extract spread-out safe hospital patrol waypoints once all frontiers are mapped."""
        safe = (grid == 0) & (~blocked)
        ys, xs = np.nonzero(safe)
        if xs.size == 0:
            return []
        step = max(1, int(0.45 / res))
        chosen: list[tuple[float, float]] = []
        for gy, gx in zip(ys[::step].tolist(), xs[::step].tolist()):
            wx = ox + (gx + 0.5) * res
            wy = oy + (gy + 0.5) * res
            if not self._in_hospital_bounds(wx, wy):
                continue
            if all(math.hypot(wx - px, wy - py) >= 3.5 for px, py in chosen):
                chosen.append((wx, wy))
                if len(chosen) >= 12:
                    break
        return chosen

    @staticmethod
    def _plan_to(
        blocked: np.ndarray,
        soft_cost: np.ndarray,
        ox: float,
        oy: float,
        res: float,
        rx: float,
        ry: float,
        tx: float,
        ty: float,
    ) -> list[tuple[float, float]] | None:
        sx, sy = int((rx - ox) / res), int((ry - oy) / res)
        gx, gy = int((tx - ox) / res), int((ty - oy) / res)
        grid_path = astar_2d(blocked, soft_cost, (sx, sy), (gx, gy))
        if grid_path is None or len(grid_path) < 2:
            return None
        sampled = grid_path[::2]
        if sampled[-1] != grid_path[-1]:
            sampled.append(grid_path[-1])
        world_pts = [(ox + (px + 0.5) * res, oy + (py + 0.5) * res) for px, py in sampled]
        return smooth_path(world_pts, iterations=3)

    @staticmethod
    def _has_unknown_nearby(
        grid: np.ndarray, ox: float, oy: float, res: float, x: float, y: float, radius: float = 0.75
    ) -> bool:
        h, w = grid.shape
        cx, cy = int((x - ox) / res), int((y - oy) / res)
        r = max(1, int(radius / res))
        x0, x1 = max(0, cx - r), min(w, cx + r + 1)
        y0, y1 = max(0, cy - r), min(h, cy + r + 1)
        if x0 >= x1 or y0 >= y1:
            return False
        return bool(np.any(grid[y0:y1, x0:x1] == -1))

    def _publish_state(self, state: str) -> None:
        msg = String()
        msg.data = state
        self._state_pub.publish(msg)

    def _publish_path(self) -> None:
        msg = NavPath()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        for px, py in self._path_world:
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x = px
            ps.pose.position.y = py
            ps.pose.position.z = 0.08
            ps.pose.orientation.w = 1.0
            msg.poses.append(ps)
        self._path_pub.publish(msg)

    def _publish_markers(self, rx: float, ry: float, state_label: str) -> None:
        arr = MarkerArray()
        stamp = self.get_clock().now().to_msg()

        cand = Marker()
        cand.header.frame_id = "map"
        cand.header.stamp = stamp
        cand.ns = "frontier_candidates"
        cand.id = 0
        cand.type = Marker.SPHERE_LIST
        cand.action = Marker.ADD
        cand.scale.x = 0.22
        cand.scale.y = 0.22
        cand.scale.z = 0.22
        cand.color.r = 1.0
        cand.color.g = 0.85
        cand.color.b = 0.1
        cand.color.a = 0.85
        for fx, fy, _, _ in self._candidates[:25]:
            cand.points.append(Point(x=fx, y=fy, z=0.12))
        arr.markers.append(cand)

        sel = Marker()
        sel.header.frame_id = "map"
        sel.header.stamp = stamp
        sel.ns = "frontier_target"
        sel.id = 1
        sel.type = Marker.CYLINDER
        if self._target is not None:
            sel.action = Marker.ADD
            sel.pose.position.x = self._target[0]
            sel.pose.position.y = self._target[1]
            sel.pose.position.z = 0.30
            sel.pose.orientation.w = 1.0
            sel.scale.x = 0.35
            sel.scale.y = 0.35
            sel.scale.z = 0.60
            sel.color.r = 0.0
            sel.color.g = 0.9
            sel.color.b = 1.0
            sel.color.a = 0.9
        else:
            sel.action = Marker.DELETE
        arr.markers.append(sel)

        txt = Marker()
        txt.header.frame_id = "map"
        txt.header.stamp = stamp
        txt.ns = "planner_status"
        txt.id = 2
        txt.type = Marker.TEXT_VIEW_FACING
        txt.action = Marker.ADD
        txt.pose.position.x = rx
        txt.pose.position.y = ry
        txt.pose.position.z = 1.15
        txt.pose.orientation.w = 1.0
        txt.scale.z = 0.30
        txt.text = state_label
        txt.color.r = 0.1
        txt.color.g = 1.0
        txt.color.b = 0.5
        txt.color.a = 0.95
        arr.markers.append(txt)

        self._marker_pub.publish(arr)

    def _plan_tick(self) -> None:
        if self._finished:
            self._publish_state("DONE")
            return

        with self._lock:
            m = self._map_msg
            req = self._pending_request
            self._pending_request = None
        pose = self._get_robot_pose()
        if m is None or pose is None:
            return
        rx, ry, yaw = pose
        now_sim = self._now_sec()
        if now_sim <= 0.0:
            return
        if self._start_sim is None:
            self._start_sim = now_sim
        self._record_visited(rx, ry)

        layers = self._build_cropped_cost_layers(m, rx, ry, now_sim)
        if layers is None:
            self._publish_state("SCAN")
            return
        grid, blocked, soft_cost, wall_near, ox, oy, res = layers

        # Dead-End Camera Verification phase (ONLY triggered when a corridor/room actually ends!):
        # Sweeps FrontCamera (RGB+Depth+YOLO) left & right (~2.2s) to verify no hidden opening or survivor,
        # then immediately redirects via A* to the next unexplored corridor!
        if now_sim < self._dead_end_check_until_sim:
            rem = self._dead_end_check_until_sim - now_sim
            phase_cmd = "DEAD_END_LEFT" if rem > 1.1 else "DEAD_END_RIGHT"
            self._publish_state(phase_cmd)
            self._publish_markers(rx, ry, f"CAMERA CHECK DEAD-END ({rem:.1f}s)")
            return

        need_new_target = self._target is None
        dead_end_detected = False

        if req == "blacklist" and self._target is not None:
            self.get_logger().info(
                f"[DEAD-END REQ] Local controller blocked toward ({self._target[0]:.2f}, {self._target[1]:.2f})"
            )
            self._blacklist.append(self._target)
            self._target = None
            need_new_target = True
            dead_end_detected = True

        if self._target is not None and not need_new_target:
            gx, gy = self._target
            dist = math.hypot(gx - rx, gy - ry)
            rem_unk_m2 = self._unknown_area_m2(grid, ox, oy, res, gx, gy, radius_m=1.8)
            if self._in_patrol_mode:
                if dist < 0.90 or (now_sim - self._target_assigned_sim > self._goal_timeout_s):
                    self._patrol_idx = (self._patrol_idx + 1) % max(1, len(self._patrol_waypoints))
                    self._target = None
                    need_new_target = True
                elif req == "replan" or (now_sim - self._last_replan_sim >= self._replan_period_s):
                    new_path = self._plan_to(blocked, soft_cost, ox, oy, res, rx, ry, gx, gy)
                    self._last_replan_sim = now_sim
                    if new_path is not None:
                        self._path_world = new_path
                        self._publish_path()
                        self._publish_state("ACTIVE")
                        self._publish_markers(rx, ry, f"RECON PATROL ({dist:.1f}m)")
                        return
                    else:
                        self._patrol_idx = (self._patrol_idx + 1) % max(1, len(self._patrol_waypoints))
                        self._target = None
                        need_new_target = True
            elif dist < 1.35:
                # Seamless Wall-Push! Check if the followed wall continues (doorway or straight ahead)!
                self._candidates = self._find_frontiers(grid, blocked, wall_near, ox, oy, res, rx, ry, yaw)
                fwd_cands = self._has_forward_passage(self._candidates, rx, ry, yaw)
                extended = False
                for cgx, cgy, csize, cunk in fwd_cands[:6]:
                    cpath = self._plan_to(blocked, soft_cost, ox, oy, res, rx, ry, cgx, cgy)
                    if cpath is not None:
                        self._target = (cgx, cgy)
                        self._path_world = cpath
                        self._target_assigned_sim = now_sim
                        self._last_replan_sim = now_sim
                        self._step_count += 1
                        self._publish_path()
                        self._publish_state("ACTIVE")
                        cdist = math.hypot(cgx - rx, cgy - ry)
                        self._publish_markers(rx, ry, f"PUSHING #{self._step_count:03d} ({cdist:.1f}m)")
                        self.get_logger().info(
                            f"[CORRIDOR PUSH #{self._step_count:03d}] Passage continues -> "
                            f"({cgx:.2f}, {cgy:.2f}) dist={cdist:.1f}m (no stop!)"
                        )
                        return
                if not extended and dist < 0.90:
                    # Reached end of this corridor/room with NO forward opening -> Camera Verify Dead-End!
                    self._target = None
                    need_new_target = True
                    dead_end_detected = True
            elif rem_unk_m2 < 0.55 and dist > 2.0:
                # Current spot already mapped by 360° LiDAR -> seamlessly pick next passage
                need_new_target = True
            elif now_sim - self._target_assigned_sim > self._goal_timeout_s:
                self.get_logger().warning(f"[TIMEOUT {self._goal_timeout_s:.0f}s sim] ({gx:.2f}, {gy:.2f}) -> blacklisting")
                self._blacklist.append((gx, gy))
                need_new_target = True
                dead_end_detected = True
            elif req == "replan" or (now_sim - self._last_replan_sim >= self._replan_period_s):
                new_path = self._plan_to(blocked, soft_cost, ox, oy, res, rx, ry, gx, gy)
                self._last_replan_sim = now_sim
                if new_path is not None:
                    self._path_world = new_path
                    self._publish_path()
                    self._publish_state("ACTIVE")
                    self._publish_markers(rx, ry, f"RECON #{self._step_count:03d} ({dist:.1f}m)")
                    return
                else:
                    self.get_logger().info(f"[DEAD-END BLOCKED] ({gx:.2f}, {gy:.2f}) -> camera verify & switch branch")
                    self._blacklist.append((gx, gy))
                    self._target = None
                    need_new_target = True
                    dead_end_detected = True

        # Trigger crisp 2.2s Left/Right Camera Verification ONLY at genuine dead-ends (not already checked)
        if dead_end_detected and not self._already_camera_checked(rx, ry, radius_m=2.5):
            self._dead_end_checked_pts.append((rx, ry))
            self._dead_end_check_until_sim = now_sim + 2.2
            self._path_world = []
            self._publish_path()
            self._publish_state("DEAD_END_LEFT")
            self._publish_markers(rx, ry, "CAMERA CHECK DEAD-END (2.2s)")
            self.get_logger().info(
                f"[DEAD-END CAMERA CHECK] No forward passage at ({rx:.2f},{ry:.2f}) -> "
                f"sweeping camera L/R (2.2s) to confirm & check for survivors before moving to next branch!"
            )
            return

        if need_new_target:
            self._candidates = self._find_frontiers(grid, blocked, wall_near, ox, oy, res, rx, ry, yaw)
            for gx, gy, size, unk_m2 in self._candidates[:20]:
                path = self._plan_to(blocked, soft_cost, ox, oy, res, rx, ry, gx, gy)
                if path is not None:
                    self._in_patrol_mode = False
                    self._no_frontier_since_sim = None
                    self._target = (gx, gy)
                    self._path_world = path
                    self._target_assigned_sim = now_sim
                    self._last_replan_sim = now_sim
                    self._step_count += 1
                    self._publish_path()
                    self._publish_state("ACTIVE")
                    dist = math.hypot(gx - rx, gy - ry)
                    self._publish_markers(rx, ry, f"RECON #{self._step_count:03d} ({dist:.1f}m | unk={unk_m2:.1f}m2)")
                    self.get_logger().info(
                        f"[RECON TARGET #{self._step_count:03d}] ({gx:.2f}, {gy:.2f}) "
                        f"dist={dist:.2f}m unmapped={unk_m2:.1f}m2 cells={size} pts={len(path)}"
                    )
                    return
                else:
                    self._blacklist.append((gx, gy))

            # No unexplored frontiers left -> switch immediately to Continuous Hospital Patrol (NEVER spin idly!)
            if self._blacklist and self._blacklist_retries < 1:
                self._blacklist_retries += 1
                self.get_logger().info("[FINAL SWEEP] Checking remaining hospital corners once...")
                self._blacklist.clear()
                return

            if not self._patrol_waypoints:
                self._patrol_waypoints = self._extract_patrol_points(grid, blocked, ox, oy, res)
            if self._patrol_waypoints:
                self._in_patrol_mode = True
                for _ in range(len(self._patrol_waypoints)):
                    px, py = self._patrol_waypoints[self._patrol_idx]
                    self._patrol_idx = (self._patrol_idx + 1) % len(self._patrol_waypoints)
                    if math.hypot(px - rx, py - ry) < 1.5:
                        continue
                    path = self._plan_to(blocked, soft_cost, ox, oy, res, rx, ry, px, py)
                    if path is not None:
                        self._target = (px, py)
                        self._path_world = path
                        self._target_assigned_sim = now_sim
                        self._last_replan_sim = now_sim
                        self._publish_path()
                        self._publish_state("ACTIVE")
                        dist = math.hypot(px - rx, py - ry)
                        self._publish_markers(rx, ry, f"RECON PATROL ({dist:.1f}m)")
                        self.get_logger().info(
                            f"[RECON PATROL] All frontiers mapped -> patrolling ({px:.2f}, {py:.2f}) dist={dist:.1f}m"
                        )
                        return

            self._target = None
            self._path_world = []
            self._publish_path()
            self._publish_state("SCAN")
            self._publish_markers(rx, ry, "SEARCHING PASSAGE")


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--base-frame", default="base")
    parser.add_argument("--goal-timeout", type=float, default=35.0)
    parser.add_argument("--replan-period", type=float, default=1.2)
    parser.add_argument("--wall-side", choices=("left", "right"), default="left")
    args, ros_args = parser.parse_known_args()

    rclpy.init(args=ros_args)
    node = Go2GlobalPlanner(
        base_frame=args.base_frame,
        goal_timeout_s=args.goal_timeout,
        replan_period_s=args.replan_period,
        wall_side=args.wall_side,
    )
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
