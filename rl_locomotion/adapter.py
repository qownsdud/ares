"""Standalone RL locomotion adapter for Unitree Go2 policies trained in Isaac Lab.

Supports:
  - ``flat_sprint``: 48-D proprioceptive MLP (no height_scan)
  - ``rough_fast``:  235-D proprioceptive + 187-ray height_scan MLP
  - ``dual``:        Runs ``flat_sprint`` on flat ground with lightweight forward floor
                     probe + body tilt monitoring; switches to ``rough_fast`` immediately
                     when step height >= 3.5 cm or body tilt >= 8 deg with a 5-step (0.10 s)
                     linear action cross-fade, and returns to ``flat_sprint`` after 2.0 s
                     of flat + stable locomotion.

Design constraints:
  - Zero imports from ``integration/``, ``isaac_sim/``, or ``src/``.
  - Pure NumPy + PyTorch; PhysX ``scene_query`` is injected dynamically at runtime.
  - Matches Isaac Lab ``UnitreeGo2RoughEnvCfg`` / ``UnitreeGo2FlatEnvCfg`` conventions:
      * Observation scale = 1.0 (unscaled)
      * Joint ordering = type-grouped (hips, thighs, calves)
      * Action scale = 0.25 around ``DEFAULT_POS_BY_NAME``
      * Actuator = ``DCMotor`` torque-speed clipping (KP=25.0, KD=0.5)
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable, Sequence

import numpy as np
import torch

# Isaac Lab Go2 joint ordering (grouped by joint type, NOT per-leg)
POLICY_JOINT_ORDER: tuple[str, ...] = (
    "FL_hip_joint",
    "FR_hip_joint",
    "RL_hip_joint",
    "RR_hip_joint",
    "FL_thigh_joint",
    "FR_thigh_joint",
    "RL_thigh_joint",
    "RR_thigh_joint",
    "FL_calf_joint",
    "FR_calf_joint",
    "RL_calf_joint",
    "RR_calf_joint",
)

DEFAULT_POS_BY_NAME: dict[str, float] = {
    "FL_hip_joint": 0.1,
    "RL_hip_joint": 0.1,
    "FR_hip_joint": -0.1,
    "RR_hip_joint": -0.1,
    "FL_thigh_joint": 0.8,
    "FR_thigh_joint": 0.8,
    "RL_thigh_joint": 1.0,
    "RR_thigh_joint": 1.0,
    "FL_calf_joint": -1.5,
    "FR_calf_joint": -1.5,
    "RL_calf_joint": -1.5,
    "RR_calf_joint": -1.5,
}

# Isaac Lab DCMotor parameters for Unitree Go2 (from rough_2026/env.yaml)
KP: float = 25.0
KD: float = 0.5
ACTION_SCALE: float = 0.25

EFFORT_LIMIT_BY_SUFFIX: dict[str, float] = {
    "_hip_joint": 23.7,
    "_thigh_joint": 23.7,
    "_calf_joint": 45.43,
}
SATURATION_EFFORT_BY_SUFFIX: dict[str, float] = {
    "_hip_joint": 23.7,
    "_thigh_joint": 23.7,
    "_calf_joint": 45.43,
}
VELOCITY_LIMIT_BY_SUFFIX: dict[str, float] = {
    "_hip_joint": 30.1,
    "_thigh_joint": 30.1,
    "_calf_joint": 15.7,
}

# 187-ray height scan grid (17 x 11, ordering="xy": outer dy, inner dx)
GX: np.ndarray = np.round(np.arange(-0.8, 0.8001, 0.1), 4).astype(np.float32)
GY: np.ndarray = np.round(np.arange(-0.5, 0.5001, 0.1), 4).astype(np.float32)

# Lightweight probe points (body frame dx, dy) for dual-mode terrain trigger
# Covers underbody reference + forward/lateral lookahead up to 0.85 m
PROBE_POINTS_BODY: tuple[tuple[float, float], ...] = (
    (0.00, 0.00),
    (0.25, -0.20),
    (0.25, 0.00),
    (0.25, 0.20),
    (0.50, -0.25),
    (0.50, 0.00),
    (0.50, 0.25),
    (0.80, -0.20),
    (0.80, 0.00),
    (0.80, 0.20),
    (-0.25, 0.00),
)


def _per_joint_by_suffix(dof_names: Sequence[str], table: dict[str, float]) -> np.ndarray:
    vals = []
    for name in dof_names:
        matched = None
        for suffix, val in table.items():
            if name.endswith(suffix):
                matched = val
                break
        if matched is None:
            raise ValueError(f"Unknown Go2 joint name for actuator limit lookup: {name!r}")
        vals.append(matched)
    return np.asarray(vals, dtype=np.float32)


def is_own_body(collision_path: str, own_prim: str) -> bool:
    if not own_prim or not collision_path:
        return False
    return collision_path == own_prim or collision_path.startswith(own_prim + "/")


def quat_to_rot_matrix_np(quat_wxyz: Sequence[float]) -> np.ndarray:
    """Convert scalar-first quaternion (w, x, y, z) to 3x3 rotation matrix."""
    w, x, y, z = (float(quat_wxyz[0]), float(quat_wxyz[1]), float(quat_wxyz[2]), float(quat_wxyz[3]))
    n = math.sqrt(w * w + x * x + y * y + z * z)
    if n < 1e-12:
        return np.eye(3, dtype=np.float32)
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=np.float32,
    )


def dc_motor_effort(
    q_target: np.ndarray,
    q: np.ndarray,
    qd: np.ndarray,
    kp: float = KP,
    kd: float = KD,
    saturation_effort: np.ndarray | None = None,
    velocity_limit: np.ndarray | None = None,
    effort_limit: np.ndarray | None = None,
) -> np.ndarray:
    """Isaac Lab ``DCMotor`` PD torque with linear speed-torque envelope clipping."""
    tau_pd = kp * (q_target - q) - kd * qd
    if effort_limit is None:
        return tau_pd.astype(np.float32)
    if saturation_effort is None or velocity_limit is None:
        return np.clip(tau_pd, -effort_limit, effort_limit).astype(np.float32)

    sat = np.asarray(saturation_effort, dtype=np.float64)
    vlim = np.asarray(velocity_limit, dtype=np.float64)
    elim = np.asarray(effort_limit, dtype=np.float64)
    qd64 = np.asarray(qd, dtype=np.float64)

    max_effort = np.clip(sat * (1.0 - qd64 / vlim), 0.0, elim)
    min_effort = np.clip(sat * (-1.0 - qd64 / vlim), -elim, 0.0)
    return np.clip(tau_pd.astype(np.float64), min_effort, max_effort).astype(np.float32)


def _raycast_ground_z(
    scene_query: Any,
    wx: float,
    wy: float,
    start_z: float,
    own_prim: str,
    max_dist: float = 2.5,
    fallback_z: float = 0.0,
) -> float:
    z_cur = start_z
    for _ in range(4):
        hit = scene_query.raycast_closest((wx, wy, z_cur), (0.0, 0.0, -1.0), max_dist)
        if not hit or not hit.get("hit", False):
            return fallback_z
        cpath = str(hit.get("collision", ""))
        if is_own_body(cpath, own_prim) or cpath.startswith("/World/FireAvoidance/") or cpath.startswith("/World/StairBlockers/"):
            z_cur = float(hit["position"][2]) - 0.02
            continue
        return float(hit["position"][2])
    return fallback_z


def raycast_height_scan(
    scene_query: Any,
    pos: Sequence[float],
    yaw: float,
    own_prim: str = "",
) -> np.ndarray:
    """Compute Isaac Lab 187-ray height_scan vector: ``clip(bz - gz - 0.5, -1.0, 1.0)``."""
    bx, by, bz = float(pos[0]), float(pos[1]), float(pos[2])
    if scene_query is None:
        return np.full(187, np.clip(bz - 0.5, -1.0, 1.0), dtype=np.float32)

    cy, sy = math.cos(yaw), math.sin(yaw)
    start_z = bz + 0.24
    out = np.empty(187, dtype=np.float32)
    k = 0
    for dy in GY:
        dy_f = float(dy)
        for dx in GX:
            dx_f = float(dx)
            wx = bx + cy * dx_f - sy * dy_f
            wy = by + sy * dx_f + cy * dy_f
            gz = _raycast_ground_z(scene_query, wx, wy, start_z, own_prim)
            out[k] = float(np.clip(bz - gz - 0.5, -1.0, 1.0))
            k += 1
    return out


def raycast_terrain_probe(
    scene_query: Any,
    pos: Sequence[float],
    yaw: float,
    own_prim: str = "",
    points_body: Sequence[tuple[float, float]] = PROBE_POINTS_BODY,
) -> float:
    """Lightweight terrain step probe returning max elevation spread (m) across probe points."""
    if scene_query is None:
        return 0.0
    bx, by, bz = float(pos[0]), float(pos[1]), float(pos[2])
    cy, sy = math.cos(yaw), math.sin(yaw)
    start_z = bz + 0.24
    zs = []
    for dx, dy in points_body:
        wx = bx + cy * dx - sy * dy
        wy = by + sy * dx + cy * dy
        zs.append(_raycast_ground_z(scene_query, wx, wy, start_z, own_prim))
    if not zs:
        return 0.0
    return float(max(zs) - min(zs))


def find_policy_path(filename: str, extra_dirs: Sequence[Path] = ()) -> Path:
    """Search standard locations for a TorchScript policy file."""
    pkg_dir = Path(__file__).resolve().parent
    repo_dir = pkg_dir.parent
    candidates = [
        Path(filename),
        *(Path(d) / filename for d in extra_dirs),
        pkg_dir / "policies" / filename,
        repo_dir.parent / "ares_rl" / "policies" / filename,
        Path.home() / "ares_rl" / "policies" / filename,
    ]
    for p in candidates:
        if p.is_file():
            return p.resolve()
    searched = ", ".join(str(c) for c in candidates)
    raise FileNotFoundError(f"Policy file {filename!r} not found. Searched: {searched}")


class StandStillGate:
    """Prevents in-place jitter/drift while allowing active braking during deceleration.

    When command magnitude is below ``cmd_deadband``, keeps the RL policy running until
    horizontal speed and yaw rate drop below threshold for ``calm_steps`` consecutive
    50 Hz ticks, then holds ``default_sim`` cleanly.
    """

    def __init__(
        self,
        cmd_deadband: float = 0.04,
        lin_vel_thresh: float = 0.15,
        ang_vel_thresh: float = 0.20,
        calm_steps: int = 15,
    ) -> None:
        self.cmd_deadband = cmd_deadband
        self.lin_vel_thresh = lin_vel_thresh
        self.ang_vel_thresh = ang_vel_thresh
        self.calm_steps = calm_steps
        self._calm_count = calm_steps

    def reset(self, start_standing: bool = True) -> None:
        self._calm_count = self.calm_steps if start_standing else 0

    def should_hold_stand(
        self,
        cmd: np.ndarray,
        lin_vel_world: np.ndarray,
        ang_vel_body: np.ndarray,
    ) -> bool:
        still_cmd = bool(np.all(np.abs(cmd) < self.cmd_deadband))
        if not still_cmd:
            self._calm_count = 0
            return False

        v_xy = float(math.hypot(float(lin_vel_world[0]), float(lin_vel_world[1])))
        wz = abs(float(ang_vel_body[2]))
        if v_xy < self.lin_vel_thresh and wz < self.ang_vel_thresh:
            self._calm_count = min(self.calm_steps, self._calm_count + 1)
        elif v_xy > self.lin_vel_thresh * 2.0 or wz > self.ang_vel_thresh * 2.0:
            self._calm_count = 0
        return self._calm_count >= self.calm_steps


@dataclass
class DualSwitchConfig:
    step_trigger_m: float = 0.035      # >= 3.5 cm floor elevation spread -> ROUGH
    tilt_trigger_deg: float = 8.0      # >= 8.0 deg body tilt -> ROUGH
    flat_recover_step_m: float = 0.025 # < 2.5 cm floor spread required to recover
    flat_recover_tilt_deg: float = 5.0 # < 5.0 deg body tilt required to recover
    recover_hold_steps: int = 100      # 2.0 s @ 50 Hz sustained flat+stable -> FLAT
    crossfade_steps: int = 5           # 5-step (0.10 s) linear action cross-fade


class PolicyRunner:
    """Unified Go2 RL Policy Runner for ``flat_sprint``, ``rough_fast``, and ``dual`` modes."""

    def __init__(
        self,
        mode: str,
        dof_names: Sequence[str],
        own_prim: str = "",
        flat_policy_path: str | Path | None = None,
        rough_policy_path: str | Path | None = None,
        dual_cfg: DualSwitchConfig | None = None,
        stand_gate: StandStillGate | None = None,
        device: str = "cpu",
        action_clip: float = 10.0,
        damp_turn_vy: bool | None = None,
        stair_no_turn: bool | None = None,
    ) -> None:
        if mode not in ("flat_sprint", "rough_fast", "dual", "v3_matched", "v3_highspec"):
            raise ValueError(f"Unsupported mode: {mode!r} (expected flat_sprint|rough_fast|dual|v3_matched|v3_highspec)")

        self.mode = mode
        self.own_prim = own_prim
        self.device = device
        self.action_clip = float(action_clip)
        self.damp_turn_vy = (mode == "v3_highspec") if damp_turn_vy is None else bool(damp_turn_vy)
        self.stair_no_turn = (mode in ("v3_highspec", "v3_matched", "rough_fast")) if stair_no_turn is None else bool(stair_no_turn)
        self._on_stairs: bool = False
        self._stair_flat_steps: int = 0
        self._stair_stuck_steps: int = 0
        self.dual_cfg = dual_cfg or DualSwitchConfig()
        self.stand_gate = stand_gate or StandStillGate()

        self.dof_names = list(dof_names)
        if len(self.dof_names) != 12:
            raise ValueError(f"Expected 12 DOFs, got {len(self.dof_names)}: {self.dof_names}")

        self.sim_to_pol = np.array([self.dof_names.index(n) for n in POLICY_JOINT_ORDER], dtype=np.int64)
        self.pol_to_sim = np.array([POLICY_JOINT_ORDER.index(n) for n in self.dof_names], dtype=np.int64)

        self.default_pol = np.array([DEFAULT_POS_BY_NAME[n] for n in POLICY_JOINT_ORDER], dtype=np.float32)
        self.default_sim = self.default_pol[self.pol_to_sim].copy()

        self.effort_sim = _per_joint_by_suffix(self.dof_names, EFFORT_LIMIT_BY_SUFFIX)
        self.sat_sim = _per_joint_by_suffix(self.dof_names, SATURATION_EFFORT_BY_SUFFIX)
        self.vlim_sim = _per_joint_by_suffix(self.dof_names, VELOCITY_LIMIT_BY_SUFFIX)

        self.pol_flat: torch.jit.ScriptModule | None = None
        self.pol_rough: torch.jit.ScriptModule | None = None

        if mode in ("flat_sprint", "dual"):
            fp = Path(flat_policy_path) if flat_policy_path else find_policy_path("policy_flat_sprint.pt")
            self.flat_policy_path = fp
            self.pol_flat = torch.jit.load(str(fp), map_location=device).eval()
        else:
            self.flat_policy_path = None

        if mode in ("rough_fast", "dual", "v3_matched", "v3_highspec"):
            if mode == "v3_matched":
                default_rough_name = "policy_v3_matched.pt"
            elif mode == "v3_highspec":
                default_rough_name = "policy_v3_highspec.pt"
            else:
                default_rough_name = "policy_rough_fast.pt"
            rp = Path(rough_policy_path) if rough_policy_path else find_policy_path(default_rough_name)
            self.rough_policy_path = rp
            self.pol_rough = torch.jit.load(str(rp), map_location=device).eval()
        else:
            self.rough_policy_path = None

        self.last_action = np.zeros(12, dtype=np.float32)
        self.target_sim = self.default_sim.copy()

        # Dual-mode switching state
        self.active_policy: str = "rough" if mode in ("rough_fast", "v3_matched", "v3_highspec") else "flat"
        self._fade_from: str | None = None
        self._fade_to: str | None = None
        self._fade_step: int = 0
        self._flat_stable_steps: int = 0
        self.switch_count: int = 0
        self.last_probe_step_m: float = 0.0
        self.last_tilt_deg: float = 0.0

    def reset(self, start_standing: bool = True) -> None:
        self.last_action.fill(0.0)
        self.target_sim = self.default_sim.copy()
        self.stand_gate.reset(start_standing=start_standing)
        self.active_policy = "rough" if self.mode in ("rough_fast", "v3_matched", "v3_highspec") else "flat"
        self._fade_from = None
        self._fade_to = None
        self._fade_step = 0
        self._flat_stable_steps = 0
        self._on_stairs = False
        self._stair_flat_steps = 0
        self._stair_stuck_steps = 0
        self.switch_count = 0
        self.last_probe_step_m = 0.0
        self.last_tilt_deg = 0.0

    def _start_crossfade(self, target: str) -> None:
        if target == self.active_policy and self._fade_to is None:
            return
        if self._fade_to == target:
            return
        self._fade_from = self.active_policy
        self._fade_to = target
        self._fade_step = 0
        self.switch_count += 1

    def _update_dual_state(
        self,
        pos: np.ndarray,
        yaw: float,
        tilt_deg: float,
        scene_query: Any,
        probe_fn: Callable[[Any, Sequence[float], float, str], float] | None = None,
    ) -> None:
        cfg = self.dual_cfg
        pfn = probe_fn or raycast_terrain_probe
        probe_step = float(pfn(scene_query, pos, yaw, self.own_prim))
        self.last_probe_step_m = probe_step
        self.last_tilt_deg = tilt_deg

        rough_needed = (probe_step >= cfg.step_trigger_m) or (tilt_deg >= cfg.tilt_trigger_deg)
        flat_safe = (probe_step < cfg.flat_recover_step_m) and (tilt_deg < cfg.flat_recover_tilt_deg)

        if rough_needed:
            self._flat_stable_steps = 0
            if self.active_policy != "rough" or self._fade_to == "flat":
                self._start_crossfade("rough")
        else:
            if self.active_policy == "rough" and self._fade_to is None:
                if flat_safe:
                    self._flat_stable_steps += 1
                    if self._flat_stable_steps >= cfg.recover_hold_steps:
                        self._flat_stable_steps = 0
                        self._start_crossfade("flat")
                else:
                    self._flat_stable_steps = 0

    def _infer_flat(self, obs48: np.ndarray) -> np.ndarray:
        assert self.pol_flat is not None
        with torch.no_grad():
            t = torch.from_numpy(obs48).to(self.device).unsqueeze(0)
            out = self.pol_flat(t)[0].detach().cpu().numpy().astype(np.float32)
        return np.clip(out, -self.action_clip, self.action_clip)

    def _infer_rough(self, obs48: np.ndarray, hscan: np.ndarray) -> np.ndarray:
        assert self.pol_rough is not None
        obs235 = np.concatenate([obs48, hscan]).astype(np.float32, copy=False)
        with torch.no_grad():
            t = torch.from_numpy(obs235).to(self.device).unsqueeze(0)
            out = self.pol_rough(t)[0].detach().cpu().numpy().astype(np.float32)
        return np.clip(out, -self.action_clip, self.action_clip)

    def _apply_stair_no_turn(
        self,
        cmd: np.ndarray,
        hscan: np.ndarray,
        lin_vel_world: np.ndarray,
    ) -> np.ndarray:
        """Prevent spinning/sharp turning while on stair steps; finish descending to flat landing first."""
        # hscan[row, col] = clip(bz - gz - 0.5, -1, 1) -> rel_gz = -hscan (higher = higher ground)
        rel_gz = -hscan.reshape(11, 17)
        # Under-body strips (dy in [-0.2, +0.2] -> rows 3..7)
        front_gz = float(np.median(rel_gz[3:8, 10:14]))   # dx in [+0.2, +0.5]
        rear_gz = float(np.median(rel_gz[3:8, 3:7]))      # dx in [-0.5, -0.2]
        mid_gz = float(np.median(rel_gz[3:8, 7:10]))      # dx in [-0.1, +0.1]
        ahead_gz = float(np.median(rel_gz[3:8, 13:17]))   # dx in [+0.5, +0.8]
        left_gz = float(np.median(rel_gz[7:10, 5:12]))    # dy in [+0.2, +0.4]
        right_gz = float(np.median(rel_gz[1:4, 5:12]))    # dy in [-0.4, -0.2]

        slope_fb = front_gz - rear_gz
        slope_lr = abs(left_gz - right_gz)

        # Hysteresis: enter on clear stair slope, exit only after all 4 feet reach flat landing for 0.24s
        is_step_now = (abs(slope_fb) >= 0.14) or (abs(slope_fb) >= 0.10 and abs(ahead_gz - mid_gz) >= 0.12)
        is_flat_now = (abs(slope_fb) < 0.08) and (slope_lr < 0.09)

        if is_step_now:
            self._on_stairs = True
            self._stair_flat_steps = 0
        elif self._on_stairs:
            if is_flat_now:
                self._stair_flat_steps += 1
                if self._stair_flat_steps >= 12:
                    self._on_stairs = False
                    self._stair_flat_steps = 0
                    self._stair_stuck_steps = 0
            else:
                self._stair_flat_steps = 0

        if not self._on_stairs:
            self._stair_stuck_steps = 0
            return cmd

        vx, vy, wz = float(cmd[0]), float(cmd[1]), float(cmd[2])
        spd_xy = math.hypot(float(lin_vel_world[0]), float(lin_vel_world[1]))
        if spd_xy < 0.07 and (abs(vx) > 0.10 or abs(wz) > 0.25):
            self._stair_stuck_steps += 1
        else:
            self._stair_stuck_steps = max(0, self._stair_stuck_steps - 2)

        # Safety escape if physically wedged against a railing/wall for >= 2.0s (100 steps @ 50Hz)
        if self._stair_stuck_steps >= 100:
            return cmd

        # Suppress turning & lateral drift on stairs; finish walking straight down/up to the flat landing first
        new_vx = float(np.clip(vx, -0.55, 0.85))
        if slope_fb <= -0.10 and abs(wz) > 0.20 and 0.0 <= vx < 0.48 and (ahead_gz <= mid_gz + 0.05):
            # Descending stairs & planner tried to spin mid-flight: walk straight down until flat landing
            new_vx = 0.48
        return np.array([new_vx, 0.0, 0.0], dtype=np.float32)

    def compute_target(
        self,
        pos: np.ndarray,
        quat_wxyz: np.ndarray,
        lin_vel_world: np.ndarray,
        ang_vel_world: np.ndarray,
        q_sim: np.ndarray,
        qd_sim: np.ndarray,
        cmd: np.ndarray,
        scene_query: Any = None,
        hscan_override: np.ndarray | None = None,
        probe_fn: Callable[[Any, Sequence[float], float, str], float] | None = None,
    ) -> np.ndarray:
        """Run one 50 Hz policy step and return 12-D target joint positions in sim DOF order."""
        pos = np.asarray(pos, dtype=np.float32)
        lin_vel_world = np.asarray(lin_vel_world, dtype=np.float32)
        ang_vel_world = np.asarray(ang_vel_world, dtype=np.float32)
        q_sim = np.asarray(q_sim, dtype=np.float32)
        qd_sim = np.asarray(qd_sim, dtype=np.float32)
        cmd = np.asarray(cmd, dtype=np.float32)
        if self.damp_turn_vy and float(cmd[1]) * float(cmd[2]) > 0.0 and abs(float(cmd[2])) >= 0.25:
            # Damp same-sign lateral vy injected by DWA during sharp turns so ICR stays centered
            # instead of shifting behind rear hips; pure lateral sidesteps (|wz| < 0.25) are untouched.
            damp = 1.0 - min(1.0, max(0.0, (abs(float(cmd[2])) - 0.25) / 0.55))
            cmd = np.array([cmd[0], float(cmd[1]) * damp, cmd[2]], dtype=np.float32)

        R = quat_to_rot_matrix_np(quat_wxyz)
        lin_b = (R.T @ lin_vel_world).astype(np.float32)
        ang_b = (R.T @ ang_vel_world).astype(np.float32)
        grav_b = (R.T @ np.array([0.0, 0.0, -1.0], dtype=np.float32)).astype(np.float32)
        yaw = math.atan2(float(R[1, 0]), float(R[0, 0]))
        tilt_deg = math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))
        self.last_tilt_deg = tilt_deg

        # Stand-still stabilization gate
        if self.stand_gate.should_hold_stand(cmd, lin_vel_world, ang_b):
            self.last_action.fill(0.0)
            self.target_sim = self.default_sim.copy()
            return self.target_sim

        # Compute height_scan up front for rough modes so stair-no-turn guard can inspect true ground slope
        hscan: np.ndarray | None = None
        if self.mode in ("rough_fast", "v3_matched", "v3_highspec"):
            hscan = hscan_override if hscan_override is not None else raycast_height_scan(scene_query, pos, yaw, self.own_prim)
            if self.stair_no_turn and hscan is not None and len(hscan) == 187:
                cmd = self._apply_stair_no_turn(cmd, hscan, lin_vel_world)

        q_pol = q_sim[self.sim_to_pol] - self.default_pol
        qd_pol = qd_sim[self.sim_to_pol]
        obs48 = np.concatenate([lin_b, ang_b, grav_b, cmd, q_pol, qd_pol, self.last_action]).astype(np.float32)

        if self.mode == "flat_sprint":
            act = self._infer_flat(obs48)
        elif self.mode in ("rough_fast", "v3_matched", "v3_highspec"):
            assert hscan is not None
            act = self._infer_rough(obs48, hscan)
        else:
            # Dual mode: lightweight probe + tilt check + 5-step linear cross-fade
            self._update_dual_state(pos, yaw, tilt_deg, scene_query, probe_fn=probe_fn)

            if self._fade_to is not None:
                self._fade_step += 1
                alpha = min(1.0, self._fade_step / float(max(1, self.dual_cfg.crossfade_steps)))
                hscan = hscan_override if hscan_override is not None else raycast_height_scan(scene_query, pos, yaw, self.own_prim)
                a_flat = self._infer_flat(obs48)
                a_rough = self._infer_rough(obs48, hscan)
                if self._fade_to == "rough":
                    act = (1.0 - alpha) * a_flat + alpha * a_rough
                else:
                    act = (1.0 - alpha) * a_rough + alpha * a_flat
                if self._fade_step >= self.dual_cfg.crossfade_steps:
                    self.active_policy = self._fade_to
                    self._fade_from = None
                    self._fade_to = None
                    self._fade_step = 0
            elif self.active_policy == "rough":
                hscan = hscan_override if hscan_override is not None else raycast_height_scan(scene_query, pos, yaw, self.own_prim)
                act = self._infer_rough(obs48, hscan)
            else:
                act = self._infer_flat(obs48)

        act = np.clip(act.astype(np.float32), -self.action_clip, self.action_clip)
        self.last_action = act
        target_pol = self.default_pol + ACTION_SCALE * act
        self.target_sim = target_pol[self.pol_to_sim].astype(np.float32)
        return self.target_sim

    def compute_effort(self, q_sim: np.ndarray, qd_sim: np.ndarray) -> np.ndarray:
        """Run one 200 Hz DCMotor torque step in sim DOF order."""
        return dc_motor_effort(
            self.target_sim,
            np.asarray(q_sim, dtype=np.float32),
            np.asarray(qd_sim, dtype=np.float32),
            kp=KP,
            kd=KD,
            saturation_effort=self.sat_sim,
            velocity_limit=self.vlim_sim,
            effort_limit=self.effort_sim,
        )
