"""11-Step Mission Orchestrator Core + 180.0s Global Hard-Stop Watchdog & Atomic CSV Writer (PoC-07).

Implements the exact Step 3 Baseline 11-step functional flow:
  Step 1 : Start & initialize Go2-1 start pose v_0, clear PoseGraph, reported DB, start 180.0s timer
  Step 2 : Autonomous exploration & continuous trajectory/pose-graph collection
  Step 3 : Receive 3D victim candidate (pose_xyz, distance, confidence)
  Step 4 : New victim check (>=3 of last 5 frames, conf >= 0.75, not within 1.5m of reported list)
           -> if unconfirmed/duplicate: DO NOT STOP, stay in Step 2 exploration
           -> if newly confirmed: transition to Step 5
  Step 5 : Approach safe standoff pose (1.0~1.5m from victim) & stop to confirm state
  Step 6 : Compute duplicate-removed net effective path distance D_eff from start v_0 via OnlinePoseGraph
  Step 7 : Compare D_eff against support_distance_threshold_m
           -> D_eff >= threshold: Step 8-A (dispatch Go2-2 along verified clean path)
           -> D_eff <  threshold: Step 8-B (Go2-2 holds at base, skip dispatch)
  Step 8 : Execute 8-A support dispatch or 8-B hold
  Step 9 : Report victim record (3D pose, raw vs net distance, support decision/status, timestamp)
  Step 10: Register victim in duplicate DB & resume Step 2 autonomous exploration loop
  Step 11: Global 180.0s hard interrupt -> immediately halt Go2-1 & Go2-2 (cmd_vel = 0) in ANY state
           and atomically save mission_<id>.csv
"""

from __future__ import annotations

import csv
import math
import os
from collections import deque
from dataclasses import dataclass, field
from datetime import datetime
from typing import Callable, Deque, Dict, List, Optional, Tuple

from pose_graph_engine import LineFreeFn, OnlinePoseGraph, Point2D, _always_free, euclidean

CSV_COLUMNS = [
    "mission_id",
    "victim_id",
    "detected_sim_time_s",
    "reported_sim_time_s",
    "victim_x_m",
    "victim_y_m",
    "victim_z_m",
    "raw_odom_distance_m",
    "net_effective_distance_m",
    "support_threshold_m",
    "support_required",
    "go2_2_dispatch_status",
    "mission_end_reason",
]


@dataclass
class VictimObservation:
    obs_id: int
    x: float
    y: float
    z: float
    distance_m: float
    confidence: float
    sim_time_s: float


@dataclass
class VictimLedgerEntry:
    victim_id: int
    detected_sim_time_s: float
    reported_sim_time_s: float
    x: float
    y: float
    z: float
    raw_odom_distance_m: float
    net_effective_distance_m: float
    support_threshold_m: float
    support_required: bool
    go2_2_dispatch_status: str  # DELIVERED | EN_ROUTE_INTERRUPTED_180S | SKIPPED_SHORT_DIST


@dataclass
class OrchestratorConfig:
    time_limit_s: float = 180.0
    support_distance_threshold_m: float = 12.0
    dedup_radius_m: float = 1.50
    confirm_window_frames: int = 5
    confirm_min_hits: int = 3
    min_confidence: float = 0.75
    max_detect_range_m: float = 6.5
    standoff_distance_m: float = 1.15
    arrival_tolerance_m: float = 0.30
    async_support_dispatch: bool = False
    log_dir: str = "~/ares_logs"


class Mission11StepOrchestrator:
    def __init__(self, cfg: OrchestratorConfig = OrchestratorConfig()):
        self.cfg = cfg
        self.pose_graph = OnlinePoseGraph()
        self.state = "IDLE"
        self.mission_id = ""
        self.start_sim_time_s: Optional[float] = None
        self.start_xy: Optional[Point2D] = None
        self.hard_stopped = False
        self.csv_saved_path: Optional[str] = None

        self.go2_1_xy: Point2D = (0.0, 0.0)
        self.go2_2_xy: Point2D = (0.0, 0.0)
        self.go2_2_base_xy: Point2D = (0.0, 0.0)

        self.frame_buffer: Deque[Optional[Tuple[float, float, float]]] = deque(maxlen=cfg.confirm_window_frames)
        self.reported_victims: List[Tuple[int, float, float, float]] = []
        self.ledger: List[VictimLedgerEntry] = []
        self.next_victim_id = 1

        self.active_victim: Optional[Dict] = None
        self.go2_1_goal: Optional[Point2D] = None
        self.go2_2_path: List[Point2D] = []
        self.go2_2_busy_victim_id: Optional[int] = None

    # ---------- Step 1 ----------
    def start_mission(
        self,
        sim_time_s: float,
        go2_1_xy: Point2D,
        go2_2_xy: Point2D,
        mission_id: Optional[str] = None,
    ) -> None:
        self.mission_id = mission_id or datetime.now().strftime("ares_%Y%m%d_%H%M%S")
        self.start_sim_time_s = float(sim_time_s)
        self.start_xy = (float(go2_1_xy[0]), float(go2_1_xy[1]))
        self.go2_1_xy = self.start_xy
        self.go2_2_xy = (float(go2_2_xy[0]), float(go2_2_xy[1]))
        self.go2_2_base_xy = self.go2_2_xy

        self.pose_graph.reset(self.start_xy)
        self.frame_buffer.clear()
        self.reported_victims.clear()
        self.ledger.clear()
        self.next_victim_id = 1
        self.active_victim = None
        self.go2_1_goal = None
        self.go2_2_path = []
        self.go2_2_busy_victim_id = None
        self.hard_stopped = False
        self.csv_saved_path = None
        self.state = "EXPLORING"  # Step 2

    def elapsed_s(self, sim_time_s: float) -> float:
        if self.start_sim_time_s is None:
            return 0.0
        return max(0.0, float(sim_time_s) - self.start_sim_time_s)

    # ---------- Step 11 (Global 180s Watchdog Interrupt) ----------
    def check_time_limit(self, sim_time_s: float) -> bool:
        if self.state == "IDLE" or self.hard_stopped:
            return self.hard_stopped
        if self.elapsed_s(sim_time_s) >= self.cfg.time_limit_s:
            self._trigger_global_stop(sim_time_s, reason="TIME_LIMIT_180S")
            return True
        return False

    def manual_stop(self, sim_time_s: float) -> str:
        return self._trigger_global_stop(sim_time_s, reason="MANUAL_STOP")

    def _trigger_global_stop(self, sim_time_s: float, reason: str) -> str:
        self.hard_stopped = True
        self.state = "FINISHED_180S" if reason == "TIME_LIMIT_180S" else "STOPPED"
        self.go2_1_goal = None
        self.go2_2_path = []

        # If Go2-2 was en route when 180s hit, record EN_ROUTE_INTERRUPTED_180S
        if self.active_victim is not None and not self.active_victim.get("reported", False):
            av = self.active_victim
            net_d = av.get("net_dist_m")
            if net_d is None:
                res = self.pose_graph.query_victim_distance_and_support_path(
                    self.go2_1_xy, (av["x"], av["y"])
                )
                net_d = res.net_effective_distance_m
                raw_d = res.raw_odom_distance_m
            else:
                raw_d = av.get("raw_dist_m", self.pose_graph.raw_odom_distance_m)
            req = bool(net_d >= self.cfg.support_distance_threshold_m)
            status = "EN_ROUTE_INTERRUPTED_180S" if req else "SKIPPED_SHORT_DIST"
            self.ledger.append(
                VictimLedgerEntry(
                    victim_id=av["victim_id"],
                    detected_sim_time_s=round(self.elapsed_s(av["detected_t"]), 3),
                    reported_sim_time_s=round(self.elapsed_s(sim_time_s), 3),
                    x=round(av["x"], 3),
                    y=round(av["y"], 3),
                    z=round(av["z"], 3),
                    raw_odom_distance_m=round(raw_d, 3),
                    net_effective_distance_m=round(net_d, 3),
                    support_threshold_m=self.cfg.support_distance_threshold_m,
                    support_required=req,
                    go2_2_dispatch_status=status,
                )
            )
            av["reported"] = True

        for entry in self.ledger:
            if entry.victim_id == self.go2_2_busy_victim_id and entry.go2_2_dispatch_status == "DISPATCHED":
                entry.go2_2_dispatch_status = "EN_ROUTE_INTERRUPTED_180S"

        self.csv_saved_path = self._write_csv_atomic(reason)
        return self.csv_saved_path

    def _write_csv_atomic(self, end_reason: str) -> str:
        out_dir = os.path.expanduser(self.cfg.log_dir)
        os.makedirs(out_dir, exist_ok=True)
        out_path = os.path.join(out_dir, f"mission_{self.mission_id}.csv")
        tmp_path = out_path + ".tmp"

        with open(tmp_path, "w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=CSV_COLUMNS)
            writer.writeheader()
            if not self.ledger:
                writer.writerow({
                    "mission_id": self.mission_id,
                    "victim_id": 0,
                    "detected_sim_time_s": 0.0,
                    "reported_sim_time_s": round(self.cfg.time_limit_s, 3),
                    "victim_x_m": 0.0,
                    "victim_y_m": 0.0,
                    "victim_z_m": 0.0,
                    "raw_odom_distance_m": round(self.pose_graph.raw_odom_distance_m, 3),
                    "net_effective_distance_m": 0.0,
                    "support_threshold_m": self.cfg.support_distance_threshold_m,
                    "support_required": False,
                    "go2_2_dispatch_status": "NONE",
                    "mission_end_reason": end_reason,
                })
            else:
                for e in self.ledger:
                    writer.writerow({
                        "mission_id": self.mission_id,
                        "victim_id": e.victim_id,
                        "detected_sim_time_s": e.detected_sim_time_s,
                        "reported_sim_time_s": e.reported_sim_time_s,
                        "victim_x_m": e.x,
                        "victim_y_m": e.y,
                        "victim_z_m": e.z,
                        "raw_odom_distance_m": e.raw_odom_distance_m,
                        "net_effective_distance_m": e.net_effective_distance_m,
                        "support_threshold_m": e.support_threshold_m,
                        "support_required": e.support_required,
                        "go2_2_dispatch_status": e.go2_2_dispatch_status,
                        "mission_end_reason": end_reason,
                    })
        os.replace(tmp_path, out_path)
        return out_path

    # ---------- Step 2: Odom & PoseGraph Continuous Collection ----------
    def on_odom(
        self,
        sim_time_s: float,
        go2_1_xy: Point2D,
        go2_2_xy: Point2D,
        is_segment_free: LineFreeFn = _always_free,
    ) -> None:
        if self.check_time_limit(sim_time_s) or self.state == "IDLE":
            return
        self.go2_1_xy = (float(go2_1_xy[0]), float(go2_1_xy[1]))
        self.go2_2_xy = (float(go2_2_xy[0]), float(go2_2_xy[1]))
        self.pose_graph.update(self.go2_1_xy, is_segment_free=is_segment_free)

        # Step 5 -> Step 6 -> Step 7 -> Step 8 transition when Go2-1 arrives at approach standoff
        if self.state == "APPROACHING_VICTIM" and self.active_victim is not None:
            app_xy = self.active_victim["approach_xy"]
            if euclidean(self.go2_1_xy, app_xy) <= self.cfg.arrival_tolerance_m:
                self._evaluate_distance_and_branch(sim_time_s, is_segment_free=is_segment_free)

        # Step 8-A completion check when Go2-2 arrives at delivery pose
        if self.go2_2_busy_victim_id is not None and self.go2_2_path:
            delivery_xy = self.go2_2_path[-1]
            if euclidean(self.go2_2_xy, delivery_xy) <= self.cfg.arrival_tolerance_m:
                self._complete_go2_2_delivery(sim_time_s)

    # ---------- Step 3 & Step 4: Victim Detection, Multi-Frame Filter & Duplicate Check ----------
    def on_victim_observation(
        self,
        obs: Optional[VictimObservation],
        sim_time_s: float,
    ) -> str:
        """Process one camera frame's candidate (or None if empty frame).
        Returns action label: 'IGNORED_STATE' | 'UNCONFIRMED' | 'DUPLICATE_CONTINUE' | 'NEW_CONFIRMED_APPROACH'.
        """
        if self.check_time_limit(sim_time_s) or self.state != "EXPLORING":
            return "IGNORED_STATE"

        if (
            obs is None
            or obs.confidence < self.cfg.min_confidence
            or obs.distance_m > self.cfg.max_detect_range_m
        ):
            self.frame_buffer.append(None)
            return "UNCONFIRMED"

        # Step 4-a: Check duplicate DB FIRST so already-reported victims never pause exploration
        for _vid, rx, ry, _rz in self.reported_victims:
            if math.hypot(obs.x - rx, obs.y - ry) < self.cfg.dedup_radius_m:
                return "DUPLICATE_CONTINUE"

        self.frame_buffer.append((obs.x, obs.y, obs.z))
        valid_pts = [
            p for p in self.frame_buffer
            if p is not None and math.hypot(p[0] - obs.x, p[1] - obs.y) < 0.80
        ]
        if len(valid_pts) < self.cfg.confirm_min_hits:
            return "UNCONFIRMED"

        # Confirmed new victim! Compute median 3D pose & safe standoff approach pose
        xs = sorted(p[0] for p in valid_pts)
        ys = sorted(p[1] for p in valid_pts)
        zs = sorted(p[2] for p in valid_pts)
        mid = len(valid_pts) // 2
        vx, vy, vz = xs[mid], ys[mid], zs[mid]

        # Re-verify against reported list
        for _vid, rx, ry, _rz in self.reported_victims:
            if math.hypot(vx - rx, vy - ry) < self.cfg.dedup_radius_m:
                self.frame_buffer.clear()
                return "DUPLICATE_CONTINUE"

        # Compute safe standoff point along vector from victim toward Go2-1
        dx, dy = self.go2_1_xy[0] - vx, self.go2_1_xy[1] - vy
        d = max(math.hypot(dx, dy), 1e-3)
        if d <= self.cfg.standoff_distance_m + 0.15:
            app_xy = self.go2_1_xy
        else:
            app_xy = (
                vx + (dx / d) * self.cfg.standoff_distance_m,
                vy + (dy / d) * self.cfg.standoff_distance_m,
            )

        vid = self.next_victim_id
        self.next_victim_id += 1
        self.frame_buffer.clear()
        self.active_victim = {
            "victim_id": vid,
            "x": vx,
            "y": vy,
            "z": vz,
            "detected_t": sim_time_s,
            "approach_xy": app_xy,
            "reported": False,
        }
        self.go2_1_goal = app_xy
        self.state = "APPROACHING_VICTIM"  # Step 5
        return "NEW_CONFIRMED_APPROACH"

    # ---------- Step 6, 7, 8, 9, 10 ----------
    def _evaluate_distance_and_branch(self, sim_time_s: float, is_segment_free: LineFreeFn) -> None:
        av = self.active_victim
        assert av is not None
        vx, vy, vz = av["x"], av["y"], av["z"]

        # Delivery pose for Go2-2 (offset slightly so Go2-1 and Go2-2 do not collide)
        dx, dy = self.go2_1_xy[0] - vx, self.go2_1_xy[1] - vy
        ang = math.atan2(dy, dx) + math.radians(35.0)
        delivery_xy = (
            vx + math.cos(ang) * (self.cfg.standoff_distance_m + 0.15),
            vy + math.sin(ang) * (self.cfg.standoff_distance_m + 0.15),
        )

        # Step 6: Duplicate-removed net effective distance from v_0
        pg_res = self.pose_graph.query_victim_distance_and_support_path(
            approach_xy=self.go2_1_xy,
            victim_xy=(vx, vy),
            delivery_xy=delivery_xy,
            is_segment_free=is_segment_free,
        )
        av["net_dist_m"] = pg_res.net_effective_distance_m
        av["raw_dist_m"] = pg_res.raw_odom_distance_m

        # Step 7: Support distance threshold comparison
        need_support = pg_res.net_effective_distance_m >= self.cfg.support_distance_threshold_m

        if not need_support:
            # Step 8-B (Go2-2 stays on hold) -> Step 9 Report -> Step 10 Dedup & Resume Step 2
            self._record_and_resume_exploration(
                sim_time_s=sim_time_s,
                support_required=False,
                dispatch_status="SKIPPED_SHORT_DIST",
            )
        else:
            # Step 8-A (Dispatch Go2-2 along verified pose-graph clean path)
            self.go2_2_path = pg_res.resampled_support_path
            self.go2_2_busy_victim_id = av["victim_id"]
            if self.cfg.async_support_dispatch:
                self._record_and_resume_exploration(
                    sim_time_s=sim_time_s,
                    support_required=True,
                    dispatch_status="DISPATCHED",
                )
            else:
                self.state = "DISPATCHING_SUPPORT_GO2_2"
                self.go2_1_goal = None  # Go2-1 holds safe watch until delivery finishes

    def _complete_go2_2_delivery(self, sim_time_s: float) -> None:
        vid = self.go2_2_busy_victim_id
        self.go2_2_busy_victim_id = None
        self.go2_2_path = []
        for entry in self.ledger:
            if entry.victim_id == vid:
                entry.go2_2_dispatch_status = "DELIVERED"
        if self.state == "DISPATCHING_SUPPORT_GO2_2" and self.active_victim is not None:
            self._record_and_resume_exploration(
                sim_time_s=sim_time_s,
                support_required=True,
                dispatch_status="DELIVERED",
            )

    def _record_and_resume_exploration(
        self,
        sim_time_s: float,
        support_required: bool,
        dispatch_status: str,
    ) -> None:
        av = self.active_victim
        assert av is not None
        # Step 9: Report to control ledger
        self.ledger.append(
            VictimLedgerEntry(
                victim_id=av["victim_id"],
                detected_sim_time_s=round(self.elapsed_s(av["detected_t"]), 3),
                reported_sim_time_s=round(self.elapsed_s(sim_time_s), 3),
                x=round(av["x"], 3),
                y=round(av["y"], 3),
                z=round(av["z"], 3),
                raw_odom_distance_m=round(av["raw_dist_m"], 3),
                net_effective_distance_m=round(av["net_dist_m"], 3),
                support_threshold_m=self.cfg.support_distance_threshold_m,
                support_required=support_required,
                go2_2_dispatch_status=dispatch_status,
            )
        )
        av["reported"] = True
        # Step 10: Update duplicate victim DB and resume Step 2 autonomous exploration
        self.reported_victims.append((av["victim_id"], av["x"], av["y"], av["z"]))
        self.active_victim = None
        self.go2_1_goal = None
        self.state = "EXPLORING"

    def gate_cmd_vel(self, raw_vx: float, raw_vy: float, raw_wz: float) -> Tuple[float, float, float]:
        """Step 11 global hard-stop gate: guarantees exact (0, 0, 0) immediately upon 180.0s."""
        if self.hard_stopped or self.state in ("IDLE", "FINISHED_180S", "STOPPED"):
            return (0.0, 0.0, 0.0)
        return (raw_vx, raw_vy, raw_wz)
