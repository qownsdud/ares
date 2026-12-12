"""Online Topological-Metric Pose Graph Engine for Step 6 & Step 8-A.

Eliminates duplicate exploration trajectories (in-place 360/720 deg spins, dead-end room
round-trips, and corridor loops) when computing effective path distance from start (v_0)
to a confirmed victim, and produces a verified, string-pulled 0.10 m path for Go2-2 dispatch.
"""

from __future__ import annotations

import heapq
import math
from dataclasses import dataclass, field
from typing import Callable, List, Optional, Tuple


Point2D = Tuple[float, float]
LineFreeFn = Callable[[Point2D, Point2D], bool]


def _always_free(_a: Point2D, _b: Point2D) -> bool:
    return True


def euclidean(a: Point2D, b: Point2D) -> float:
    return math.hypot(b[0] - a[0], b[1] - a[1])


def string_pull_shortest(points: List[Point2D], is_segment_free: LineFreeFn) -> List[Point2D]:
    """Optimal visibility-graph DP string-pulling over an ordered path sequence.

    Finds the minimum-length obstacle-free subsequence starting at points[0] and ending at points[-1],
    eliminating lattice/sampling zig-zag artifacts while respecting walls/obstacles.
    """
    n = len(points)
    if n <= 2:
        return list(points)

    dist = [math.inf] * n
    parent = [-1] * n
    dist[0] = 0.0

    for i in range(n - 1):
        if not math.isfinite(dist[i]):
            continue
        # Always allow consecutive pose-graph edge (already traversed physically by Go2-1)
        d_next = dist[i] + euclidean(points[i], points[i + 1])
        if d_next < dist[i + 1]:
            dist[i + 1] = d_next
            parent[i + 1] = i
        # Check line-of-sight shortcuts along the chain
        for j in range(i + 2, n):
            if is_segment_free(points[i], points[j]):
                cand = dist[i] + euclidean(points[i], points[j])
                if cand < dist[j]:
                    dist[j] = cand
                    parent[j] = i

    out: List[Point2D] = []
    cur = n - 1
    while cur != -1:
        out.append(points[cur])
        cur = parent[cur]
    out.reverse()
    return out


def resample_polyline(points: List[Point2D], step: float = 0.10) -> List[Point2D]:
    """Resample polyline at fixed arc-length spacing [m] for path_follower / Go2-2 dispatch."""
    if len(points) <= 1:
        return list(points)
    out = [points[0]]
    carry = 0.0
    for i in range(len(points) - 1):
        ax, ay = points[i]
        bx, by = points[i + 1]
        seg_len = math.hypot(bx - ax, by - ay)
        if seg_len < 1e-9:
            continue
        ux, uy = (bx - ax) / seg_len, (by - ay) / seg_len
        pos = step - carry if carry > 0.0 else step
        while pos <= seg_len + 1e-9:
            out.append((ax + ux * pos, ay + uy * pos))
            pos += step
        carry = seg_len - (pos - step)
    if euclidean(out[-1], points[-1]) > 1e-3:
        out.append(points[-1])
    return out


def polyline_length(points: List[Point2D]) -> float:
    return sum(euclidean(points[i], points[i + 1]) for i in range(len(points) - 1))


@dataclass
class PoseGraphResult:
    net_effective_distance_m: float
    graph_dijkstra_distance_m: float
    standoff_distance_m: float
    raw_odom_distance_m: float
    smoothed_waypoints: List[Point2D]
    resampled_support_path: List[Point2D]
    num_graph_nodes: int


@dataclass
class OnlinePoseGraph:
    sample_step_m: float = 0.25
    merge_radius_m: float = 0.40
    shortcut_radius_m: float = 0.90

    nodes: List[Point2D] = field(default_factory=list)
    adj: List[dict] = field(default_factory=list)
    current_node: int = -1
    last_raw_xy: Optional[Point2D] = None
    raw_odom_distance_m: float = 0.0

    def reset(self, start_xy: Point2D) -> None:
        self.nodes = [(float(start_xy[0]), float(start_xy[1]))]
        self.adj = [{}]
        self.current_node = 0
        self.last_raw_xy = (float(start_xy[0]), float(start_xy[1]))
        self.raw_odom_distance_m = 0.0

    def _add_edge(self, u: int, v: int) -> None:
        if u == v:
            return
        w = euclidean(self.nodes[u], self.nodes[v])
        prev = self.adj[u].get(v)
        if prev is None or w < prev:
            self.adj[u][v] = w
            self.adj[v][u] = w

    def update(self, xy: Point2D, is_segment_free: LineFreeFn = _always_free) -> int:
        p = (float(xy[0]), float(xy[1]))
        if not self.nodes:
            self.reset(p)
            return 0

        if self.last_raw_xy is not None:
            ds = euclidean(self.last_raw_xy, p)
            if ds < 2.0:  # guard against teleport reset spikes
                self.raw_odom_distance_m += ds
        self.last_raw_xy = p

        # Pure in-place rotation or micro jitter (< sample_step_m): ignored in graph
        if euclidean(self.nodes[self.current_node], p) < self.sample_step_m:
            return self.current_node

        # Check spatial merge with existing nearby node (loop / dead-end backtrack merge)
        best_idx = -1
        best_d = self.merge_radius_m
        for idx, np_xy in enumerate(self.nodes):
            d = euclidean(np_xy, p)
            if d <= best_d and is_segment_free(np_xy, p):
                best_d = d
                best_idx = idx

        if best_idx >= 0:
            self._add_edge(self.current_node, best_idx)
            self.current_node = best_idx
            return best_idx

        # Insert new graph vertex
        new_idx = len(self.nodes)
        self.nodes.append(p)
        self.adj.append({})
        self._add_edge(self.current_node, new_idx)

        # Link local visibility shortcuts within shortcut_radius_m
        for idx in range(new_idx):
            if idx == self.current_node:
                continue
            d = euclidean(self.nodes[idx], p)
            if d <= self.shortcut_radius_m and is_segment_free(self.nodes[idx], p):
                self._add_edge(idx, new_idx)

        self.current_node = new_idx
        return new_idx

    def nearest_node(self, xy: Point2D) -> int:
        return min(range(len(self.nodes)), key=lambda i: euclidean(self.nodes[i], xy))

    def shortest_node_chain(self, target_node: Optional[int] = None) -> Tuple[float, List[int]]:
        if not self.nodes:
            return 0.0, []
        goal = self.current_node if target_node is None else target_node
        n = len(self.nodes)
        dist = [math.inf] * n
        parent = [-1] * n
        dist[0] = 0.0
        pq = [(0.0, 0)]
        while pq:
            d, u = heapq.heappop(pq)
            if d > dist[u]:
                continue
            if u == goal:
                break
            for v, w in self.adj[u].items():
                nd = d + w
                if nd < dist[v]:
                    dist[v] = nd
                    parent[v] = u
                    heapq.heappush(pq, (nd, v))

        if not math.isfinite(dist[goal]):
            return math.inf, []
        chain = []
        cur = goal
        while cur != -1:
            chain.append(cur)
            cur = parent[cur]
        chain.reverse()
        return dist[goal], chain

    def query_victim_distance_and_support_path(
        self,
        approach_xy: Point2D,
        victim_xy: Point2D,
        delivery_xy: Optional[Point2D] = None,
        is_segment_free: LineFreeFn = _always_free,
        resample_step: float = 0.10,
    ) -> PoseGraphResult:
        """Compute Step 6 net effective distance from v_0 to victim_xy and Step 8-A support path."""
        self.update(approach_xy, is_segment_free=is_segment_free)
        app_node = self.nearest_node(approach_xy)
        d_graph, chain = self.shortest_node_chain(app_node)
        raw_chain_pts = [self.nodes[i] for i in chain]
        if raw_chain_pts and euclidean(raw_chain_pts[-1], approach_xy) > 0.05:
            raw_chain_pts.append((float(approach_xy[0]), float(approach_xy[1])))

        smoothed = string_pull_shortest(raw_chain_pts, is_segment_free)
        approach_path_len = polyline_length(smoothed)
        standoff = euclidean(smoothed[-1], victim_xy) if smoothed else euclidean(approach_xy, victim_xy)

        # If line-of-sight from earlier smoothed vertex directly toward victim is straighter, check direct standoff
        net_dist = approach_path_len + standoff

        support_pts = list(smoothed)
        target_end = delivery_xy if delivery_xy is not None else approach_xy
        if support_pts and euclidean(support_pts[-1], target_end) > 0.05:
            support_pts.append((float(target_end[0]), float(target_end[1])))
            support_pts = string_pull_shortest(support_pts, is_segment_free)

        return PoseGraphResult(
            net_effective_distance_m=round(net_dist, 4),
            graph_dijkstra_distance_m=round(d_graph, 4),
            standoff_distance_m=round(standoff, 4),
            raw_odom_distance_m=round(self.raw_odom_distance_m, 4),
            smoothed_waypoints=smoothed,
            resampled_support_path=resample_polyline(support_pts, step=resample_step),
            num_graph_nodes=len(self.nodes),
        )
