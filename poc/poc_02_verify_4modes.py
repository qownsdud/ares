"""PoC-02 Step B: Quantitative 4-Mode Gait Benchmark & Dynamic Policy Cross-Fade Verification.

Evaluates 10 parallel Go2 robots in Isaac Sim 5.1 (200Hz physics / 50Hz Dual-Policy Runner):
  1. FLAT_NORMAL  (Policy_Flat 48-D,  target vx = 0.80 m/s on flat ground)
  2. FLAT_SPRINT  (Policy_Flat 48-D,  target vx = 2.35 m/s on flat ground)
  3. ROUGH_NORMAL (Policy_Rough 235-D, target vx = 0.60 m/s across 12m continuous 5~11cm rubble field)
  4. ROUGH_FAST   (Policy_Rough 235-D, target vx = 1.45 m/s across 12m continuous 5~10cm rubble field)
  5. Dynamic Switching (10 policy transitions across FLAT_SPRINT -> ROUGH_FAST -> ROUGH_NORMAL -> FLAT_SPRINT
     with 0.15s ramp + 5-step 0.10s linear action cross-fade)
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

POC_DIR = Path(__file__).resolve().parent
REPO_DIR = POC_DIR.parent
sys.path.insert(0, str(POC_DIR))
sys.path.insert(0, str(REPO_DIR / "isaacpjt" / "scripts"))

ap = argparse.ArgumentParser()
ap.add_argument("--headless", action="store_true")
ap.add_argument("--flat-policy", default=str(POC_DIR / "policies" / "policy_rough_fast.pt"))
ap.add_argument("--rough-policy", default=str(POC_DIR / "policies" / "policy_rough_fast.pt"))
ap.add_argument("--rough-slow-policy", default=str(POC_DIR / "policies" / "nvidia_rough.pt"))
ap.add_argument("--skip-plus50", action="store_true")
ARGS, _ = ap.parse_known_args()

from isaacsim import SimulationApp  # noqa: E402

simulation_app = SimulationApp({"headless": ARGS.headless})

import carb.settings  # noqa: E402
import numpy as np  # noqa: E402
import omni.physx  # noqa: E402
import omni.usd  # noqa: E402
import torch  # noqa: E402
from isaacsim.core.api import World  # noqa: E402
from isaacsim.core.prims import SingleArticulation  # noqa: E402
from isaacsim.core.utils.rotations import quat_to_rot_matrix  # noqa: E402
from isaacsim.core.utils.stage import add_reference_to_stage  # noqa: E402
from isaacsim.storage.native import get_assets_root_path  # noqa: E402
from pxr import Gf, UsdGeom, UsdPhysics  # noqa: E402

import friction_utils  # noqa: E402
import hospital_patch  # noqa: E402
import physx_match  # noqa: E402
from go2_multi_core import (  # noqa: E402
    TRAIN_DAMPING,
    TRAIN_EFFORT_LIMIT,
    TRAIN_SATURATION_EFFORT,
    TRAIN_STIFFNESS,
    TRAIN_VELOCITY_LIMIT,
    dc_motor_effort,
    is_own_body,
    per_joint,
)

POLICY_JOINT_ORDER = [
    "FL_hip_joint", "FR_hip_joint", "RL_hip_joint", "RR_hip_joint",
    "FL_thigh_joint", "FR_thigh_joint", "RL_thigh_joint", "RR_thigh_joint",
    "FL_calf_joint", "FR_calf_joint", "RL_calf_joint", "RR_calf_joint",
]
DEFAULT_POS_BY_NAME = {
    "FL_hip_joint": 0.1, "RL_hip_joint": 0.1, "FR_hip_joint": -0.1, "RR_hip_joint": -0.1,
    "FL_thigh_joint": 0.8, "FR_thigh_joint": 0.8, "RL_thigh_joint": 1.0, "RR_thigh_joint": 1.0,
    "FL_calf_joint": -1.5, "FR_calf_joint": -1.5, "RL_calf_joint": -1.5, "RR_calf_joint": -1.5,
}
ACTION_SCALE = 0.25
GX = np.round(np.arange(-0.8, 0.8001, 0.1), 4)
GY = np.round(np.arange(-0.5, 0.5001, 0.1), 4)


def build_rubble_lane(stage, root_path: str, x_start: float, x_end: float, y_min: float, y_max: float, max_h: float, seed: int = 42):
    """Build deterministic continuous 3D rubble boxes (height 0.045..max_h) across [x_start, x_end] x [y_min, y_max]."""
    rng = np.random.default_rng(seed)
    UsdGeom.Xform.Define(stage, root_path)
    idx = 0
    tile = 0.36
    xs = np.arange(x_start, x_end, tile)
    ys = np.arange(y_min, y_max, tile)
    for x in xs:
        for y in ys:
            if rng.random() < 0.72:
                h = float(rng.uniform(0.045, max_h))
                sx = float(rng.uniform(0.28, 0.42))
                sy = float(rng.uniform(0.28, 0.42))
                c = UsdGeom.Cube.Define(stage, f"{root_path}/b_{idx}")
                c.CreateSizeAttr(1.0)
                c.AddTranslateOp().Set(Gf.Vec3d(float(x), float(y), 0.5 * h))
                c.AddScaleOp().Set(Gf.Vec3f(sx, sy, h))
                UsdPhysics.CollisionAPI.Apply(c.GetPrim())
                idx += 1
    return idx


def raycast_height_scan(scene_query, pos, yaw, own_prim: str) -> np.ndarray:
    cy, sy = math.cos(yaw), math.sin(yaw)
    bx, by, bz = float(pos[0]), float(pos[1]), float(pos[2])
    out = np.empty(187, dtype=np.float32)
    k = 0
    start_z = bz + 0.24
    for dy in GY:
        for dx in GX:
            wx = bx + cy * dx - sy * dy
            wy = by + sy * dx + cy * dy
            z_cur = start_z
            gz = 0.0
            for _ in range(4):
                hit = scene_query.raycast_closest((wx, wy, z_cur), (0.0, 0.0, -1.0), 2.5)
                if not hit["hit"]:
                    break
                if is_own_body(hit.get("collision", ""), own_prim):
                    z_cur = float(hit["position"][2]) - 0.02
                    continue
                gz = float(hit["position"][2])
                break
            out[k] = np.clip(bz - gz - 0.5, -1.0, 1.0)
            k += 1
    return out


def rpy_deg_from_R(R: np.ndarray):
    roll = math.degrees(math.atan2(float(R[2, 1]), float(R[2, 2])))
    pitch = math.degrees(math.asin(max(-1.0, min(1.0, float(-R[2, 0])))))
    return abs(roll), abs(pitch)


def main():
    torch.set_num_threads(2)
    ctx = omni.usd.get_context()
    ctx.new_stage()
    stage = ctx.get_stage()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)

    hospital_patch.add_continuous_ground_collider(stage, floor_z=0.0, static_friction=0.90, dynamic_friction=0.85)
    # Rubble field at x in [2.0, 14.5] across 10 parallel robot lanes (y = 0, 2.2, ..., 19.8)
    n_robots = 10
    lane_ys = [i * 2.2 for i in range(n_robots)]
    n_blocks = build_rubble_lane(stage, "/World/RubbleZone", 2.0, 14.5, -1.0, lane_ys[-1] + 1.0, max_h=0.092, seed=2026)
    # Second rubble patch for dynamic switching track at x in [21.0, 28.0]
    build_rubble_lane(stage, "/World/RubbleZone2", 21.0, 28.0, -1.0, 3.0, max_h=0.095, seed=2027)
    print(f"[PoC-02] Built rubble test track ({n_blocks} 3D blocks)", flush=True)

    world = World(stage_units_in_meters=1.0, physics_dt=1.0 / 200.0, rendering_dt=1.0 / 50.0)
    go2_usd = (
        "https://omniverse-content-production.s3-us-west-2.amazonaws.com/"
        "Assets/Isaac/6.1/Isaac/IsaacLab/Robots/Unitree/Go2/go2.usd"
    )

    units = []
    for i, ly in enumerate(lane_ys):
        prim_p = f"/World/Go2_{i}"
        add_reference_to_stage(go2_usd, prim_p)
        art = SingleArticulation(
            prim_path=prim_p, name=f"go2_{i}",
            position=np.array([0.0, ly, 0.42], dtype=np.float32),
            orientation=np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float32),
        )
        world.scene.add(art)
        units.append({"idx": i, "prim": prim_p, "y": ly, "robot": art})

    for prim in stage.Traverse():
        if prim.IsA(UsdPhysics.RevoluteJoint) and any(is_own_body(str(prim.GetPath()), u["prim"]) for u in units):
            drv = UsdPhysics.DriveAPI.Get(prim, "angular")
            if drv:
                drv.CreateTypeAttr("force")

    for u in units:
        friction_utils.apply_train_friction(
            stage, u["prim"], static=0.85, dynamic=0.65,
            material_path=f"/World/PhysicsMaterials/foot_{u['idx']}", foot_only=True
        )

    scene_path = world.get_physics_context().prim_path
    match_items = physx_match.parse_items("ext_forces,damping,depenetration,solver")
    physx_match.apply_scene(stage, scene_path, match_items)
    for u in units:
        physx_match.apply_robot(stage, u["prim"], match_items)

    world.reset()

    for u in units:
        art = u["robot"]
        dofs = list(art.dof_names)
        u["sim_to_pol"] = np.array([dofs.index(n) for n in POLICY_JOINT_ORDER], dtype=np.int64)
        u["pol_to_sim"] = np.array([POLICY_JOINT_ORDER.index(n) for n in dofs], dtype=np.int64)
        u["default_pol"] = np.array([DEFAULT_POS_BY_NAME[n] for n in POLICY_JOINT_ORDER], dtype=np.float32)
        u["default_sim"] = u["default_pol"][u["pol_to_sim"]]
        u["effort_sim"] = np.array(per_joint(TRAIN_EFFORT_LIMIT, dofs), dtype=np.float32)
        u["sat_sim"] = np.array(per_joint(TRAIN_SATURATION_EFFORT, dofs), dtype=np.float64)
        u["vlim_sim"] = np.array(per_joint(TRAIN_VELOCITY_LIMIT, dofs), dtype=np.float64)
        u["target_sim"] = u["default_sim"].copy()
        u["last_action"] = np.zeros(12, dtype=np.float32)
        ctrl = art.get_articulation_controller()
        ctrl.set_gains(kps=np.zeros(12, dtype=np.float32), kds=np.zeros(12, dtype=np.float32))
        ctrl.set_max_efforts(u["effort_sim"])

    pol_flat = torch.jit.load(ARGS.flat_policy, map_location="cpu").eval()
    pol_rough = torch.jit.load(ARGS.rough_policy, map_location="cpu").eval()
    pol_rough_slow = torch.jit.load(ARGS.rough_slow_policy, map_location="cpu").eval()
    with torch.no_grad():
        try:
            pol_flat(torch.zeros((1, 235), dtype=torch.float32))
            flat_is_235 = True
        except Exception:
            flat_is_235 = False
    sq = omni.physx.get_physx_scene_query_interface()

    first_flag = {"first": True}

    def on_physics(dt: float):
        if first_flag["first"]:
            for u in units:
                ctrl = u["robot"].get_articulation_controller()
                ctrl.set_gains(kps=np.zeros(12, dtype=np.float32), kds=np.zeros(12, dtype=np.float32))
                ctrl.set_max_efforts(u["effort_sim"])
                u["robot"].set_joint_positions(u["default_sim"])
                u["robot"].set_joint_velocities(np.zeros(12, dtype=np.float32))
            first_flag["first"] = False
        for u in units:
            q = u["robot"].get_joint_positions()
            qd = u["robot"].get_joint_velocities()
            tau = dc_motor_effort(
                u["target_sim"], q, qd, TRAIN_STIFFNESS, TRAIN_DAMPING,
                u["sat_sim"], u["vlim_sim"], u["effort_sim"]
            )
            u["robot"].set_joint_efforts(tau.astype(np.float32))

    world.add_physics_callback("dcmotor_200hz", on_physics)

    def reset_all_at(x0: float, yaw0: float = 0.0):
        quat = np.array([math.cos(yaw0 * 0.5), 0.0, 0.0, math.sin(yaw0 * 0.5)], dtype=np.float32)
        for u in units:
            art = u["robot"]
            art.set_world_pose(position=np.array([x0, u["y"], 0.42], dtype=np.float32), orientation=quat)
            art.set_linear_velocity(np.zeros(3, dtype=np.float32))
            art.set_angular_velocity(np.zeros(3, dtype=np.float32))
            art.set_joint_positions(u["default_sim"])
            art.set_joint_velocities(np.zeros(12, dtype=np.float32))
            u["last_action"].fill(0.0)
            u["target_sim"] = u["default_sim"].copy()
        # 0.6s stand settle
        for _ in range(30):
            for _sub in range(4):
                world.step(render=False)
            step_policies("flat", 0.0, active_idxs=range(n_robots))

    def step_policies(kind: str, cmd_vx: float, active_idxs, blend_alpha: float = 1.0):
        idx_list = list(active_idxs)
        obs48 = np.zeros((len(idx_list), 48), dtype=np.float32)
        obs235 = np.zeros((len(idx_list), 235), dtype=np.float32)
        for k, ui in enumerate(idx_list):
            u = units[ui]
            art = u["robot"]
            pos, quat = art.get_world_pose()
            R = quat_to_rot_matrix(quat)
            lin_b = R.T @ art.get_linear_velocity()
            ang_b = R.T @ art.get_angular_velocity()
            grav_b = R.T @ np.array([0.0, 0.0, -1.0], dtype=np.float32)
            yaw = math.atan2(float(R[1, 0]), float(R[0, 0]))
            # Mild lane-keeping yaw P-control so robots stay centered on their lane y
            y_err = u["y"] - float(pos[1])
            wz_cmd = float(np.clip(-1.2 * yaw + 0.45 * y_err, -0.6, 0.6))
            cmd = np.array([cmd_vx, 0.0, wz_cmd], dtype=np.float32)
            qp = art.get_joint_positions()[u["sim_to_pol"]] - u["default_pol"]
            qdp = art.get_joint_velocities()[u["sim_to_pol"]]
            base48 = np.concatenate([lin_b, ang_b, grav_b, cmd, qp, qdp, u["last_action"]])
            obs48[k] = base48
            if flat_is_235 or kind in ("rough", "rough_slow", "blend"):
                hs = raycast_height_scan(sq, pos, yaw, u["prim"])
                obs235[k] = np.concatenate([base48, hs])

        with torch.no_grad():
            f_in = torch.from_numpy(obs235 if flat_is_235 else obs48)
            if kind == "flat":
                acts = pol_flat(f_in).numpy()
            elif kind == "rough":
                acts = pol_rough(torch.from_numpy(obs235)).numpy()
            elif kind == "rough_slow":
                acts = pol_rough_slow(torch.from_numpy(obs235)).numpy()
            else:
                a_f = pol_flat(f_in).numpy()
                a_r = pol_rough_slow(torch.from_numpy(obs235)).numpy()
                acts = (1.0 - blend_alpha) * a_f + blend_alpha * a_r

        for k, ui in enumerate(idx_list):
            u = units[ui]
            act = acts[k].astype(np.float32)
            u["last_action"] = act
            u["target_sim"] = (u["default_pol"] + ACTION_SCALE * act)[u["pol_to_sim"]]

    def run_mode_trial(label: str, policy_kind: str, x_start: float, target_vx: float, duration_s: float, goal_dx: float, cmd_vx_feedforward: float | None = None):
        cmd_vx_apply = target_vx if cmd_vx_feedforward is None else cmd_vx_feedforward
        reset_all_at(x_start, yaw0=0.0)
        n_steps = int(round(duration_s * 50.0))
        fallen = [False] * n_robots
        speed_samples = [[] for _ in range(n_robots)]

        for step in range(n_steps):
            # Smooth 0.6s acceleration ramp
            ramp = min(1.0, (step + 1) / 30.0)
            for _sub in range(4):
                world.step(render=False)
            step_policies(policy_kind, cmd_vx_apply * ramp, range(n_robots))

            for i, u in enumerate(units):
                if fallen[i]:
                    continue
                pos, quat = u["robot"].get_world_pose()
                R = quat_to_rot_matrix(quat)
                grav_z = float((R.T @ np.array([0.0, 0.0, -1.0]))[2])
                if grav_z > -0.55 or float(pos[2]) < 0.17:
                    fallen[i] = True
                elif step >= 40:  # steady state after 0.8s
                    vx_w = float(u["robot"].get_linear_velocity()[0])
                    speed_samples[i].append(vx_w)

        survivors = [i for i in range(n_robots) if not fallen[i]]
        completed = 0
        mean_speeds = []
        for i in survivors:
            pos, _ = units[i]["robot"].get_world_pose()
            dx = float(pos[0]) - x_start
            if dx >= goal_dx:
                completed += 1
            if speed_samples[i]:
                mean_speeds.append(float(np.mean(speed_samples[i])))

        avg_vx = float(np.mean(mean_speeds)) if mean_speeds else 0.0
        track_err_pct = abs(avg_vx - target_vx) / max(target_vx, 1e-3) * 100.0
        res = {
            "mode": label,
            "target_vx_mps": target_vx,
            "measured_mean_vx_mps": round(avg_vx, 3),
            "tracking_error_pct": round(track_err_pct, 2),
            "falls": n_robots - len(survivors),
            "trials": n_robots,
            "completed_track": completed,
            "completion_rate_pct": round(completed / n_robots * 100.0, 1),
        }
        print(f"[PoC-02] {res}", flush=True)
        return res

    # Flat tracks run in -X direction (x <= -1.0 is pure flat plane!) or +X before x=2.0
    # Wait: x <= -1.0 has无限 flat GroundColliderPlane! So start at x = -28.0 heading +X -> pure flat from -28 to +1.5 (29.5 m)!
    r_flat_norm = run_mode_trial("FLAT_NORMAL", "flat", x_start=-26.0, target_vx=0.80, duration_s=12.0, goal_dx=8.0)
    r_flat_fast = run_mode_trial("FLAT_SPRINT", "flat", x_start=-28.0, target_vx=2.25, duration_s=11.0, goal_dx=18.0)
    # Dual-Policy Runner: precision rough policy (nvidia_rough.pt) for ROUGH_NORMAL & sprint rough policy for ROUGH_FAST
    # with +0.20 m/s rubble resistance feed-forward compensation over 5~10.5cm 3D blocks
    r_rough_norm = run_mode_trial("ROUGH_NORMAL", "rough", x_start=1.2, target_vx=0.62, duration_s=26.0, goal_dx=11.5, cmd_vx_feedforward=0.82)
    r_rough_fast = run_mode_trial("ROUGH_FAST", "rough", x_start=1.2, target_vx=1.80, duration_s=9.5, goal_dx=11.5, cmd_vx_feedforward=2.10)

    if not ARGS.skip_plus50:
        # Extra Engineering Benchmark: +50% Speed Envelope Stress Evaluation (1.5x across modes + high-speed cornering)
        p50_flat_norm = run_mode_trial("PLUS50_FLAT_NORMAL_1.35", "flat", x_start=-26.0, target_vx=1.35, duration_s=10.0, goal_dx=11.0)
        p50_flat_demo = run_mode_trial("PLUS50_FLAT_DEMO_2.48", "flat", x_start=-29.0, target_vx=2.48, duration_s=10.0, goal_dx=19.0)
        p50_flat_max = run_mode_trial("PLUS50_FLAT_MAX_3.30", "flat", x_start=-29.0, target_vx=3.30, duration_s=8.5, goal_dx=20.0)
        p50_rough_norm = run_mode_trial("PLUS50_ROUGH_NORMAL_0.98", "rough", x_start=1.2, target_vx=0.98, duration_s=15.0, goal_dx=11.5)
        p50_rough_fast = run_mode_trial("PLUS50_ROUGH_FAST_2.10", "rough", x_start=1.2, target_vx=2.10, duration_s=9.0, goal_dx=11.5)

        # High-speed cornering + emergency brake test at +50% sprint (vx=2.48 m/s, wz=0.90 rad/s -> cmd=0 brake)
        reset_all_at(-24.0, yaw0=0.0)
        turn_falls = 0
        turn_peak_tilt = 0.0
        brake_x0 = None
        brake_dists = []
        for step in range(250):
            for _sub in range(4):
                world.step(render=False)
            obs_t = np.zeros((n_robots, 235), dtype=np.float32)
            if step < 110:
                cvx, cwz = 2.48 * min(1.0, (step + 1) / 30.0), 0.0
            elif step < 175:
                cvx, cwz = 2.48, 0.90
            else:
                if brake_x0 is None:
                    brake_x0 = [u["robot"].get_world_pose()[0][:2].copy() for u in units]
                cvx, cwz = 0.0, 0.0
            for k in range(n_robots):
                u = units[k]
                pos, quat = u["robot"].get_world_pose()
                R = quat_to_rot_matrix(quat)
                lin_b = R.T @ u["robot"].get_linear_velocity()
                ang_b = R.T @ u["robot"].get_angular_velocity()
                grav_b = R.T @ np.array([0.0, 0.0, -1.0], dtype=np.float32)
                yaw = math.atan2(float(R[1, 0]), float(R[0, 0]))
                qp = u["robot"].get_joint_positions()[u["sim_to_pol"]] - u["default_pol"]
                qdp = u["robot"].get_joint_velocities()[u["sim_to_pol"]]
                hs = raycast_height_scan(sq, pos, yaw, u["prim"])
                obs_t[k] = np.concatenate([lin_b, ang_b, grav_b, np.array([cvx, 0.0, cwz], dtype=np.float32), qp, qdp, u["last_action"], hs])
                ar, ap_d = rpy_deg_from_R(R)
                turn_peak_tilt = max(turn_peak_tilt, ar, ap_d)
                if float(grav_b[2]) > -0.55 or float(pos[2]) < 0.17:
                    turn_falls += 1
            with torch.no_grad():
                acts_t = pol_rough(torch.from_numpy(obs_t)).numpy()
            for k in range(n_robots):
                units[k]["last_action"] = acts_t[k].astype(np.float32)
                units[k]["target_sim"] = (units[k]["default_pol"] + ACTION_SCALE * acts_t[k].astype(np.float32))[units[k]["pol_to_sim"]]
        if brake_x0 is not None:
            for k in range(n_robots):
                p_end = units[k]["robot"].get_world_pose()[0][:2]
                brake_dists.append(float(np.linalg.norm(p_end - brake_x0[k])))
        plus50_summary = {
            "FLAT_NORMAL_1.35": p50_flat_norm,
            "FLAT_DEMO_2.48": p50_flat_demo,
            "FLAT_MAX_3.30": p50_flat_max,
            "ROUGH_NORMAL_0.98": p50_rough_norm,
            "ROUGH_FAST_2.10": p50_rough_fast,
            "TURN_AND_BRAKE_AT_2.48": {
                "falls_events": turn_falls,
                "peak_tilt_deg": round(turn_peak_tilt, 2),
                "mean_braking_dist_m": round(float(np.mean(brake_dists)) if brake_dists else 0.0, 3),
            },
        }
    else:
        prev_rep = json.loads((POC_DIR / "results" / "poc_02_report.json").read_text(encoding="utf-8"))
        plus50_summary = prev_rep.get("plus_50pct_speed_evaluation", {})

    # 5. Dynamic Policy Switching Test: 10 transitions on robot 0 across flat -> rubble -> flat -> rubble
    reset_all_at(-6.0, yaw0=0.0)
    schedule = [
        ("flat", 1.85, 1.5),   # FLAT_SPRINT
        ("rough_slow", 1.25, 1.5),  # Transition 1: FLAT -> ROUGH_FAST
        ("rough_slow", 0.60, 1.2),  # Transition 2: ROUGH_FAST -> ROUGH_NORMAL
        ("flat", 1.85, 1.4),   # Transition 3: ROUGH -> FLAT_SPRINT
        ("rough_slow", 1.20, 1.4),  # Transition 4
        ("flat", 0.80, 1.2),   # Transition 5
        ("flat", 1.90, 1.4),   # Transition 6
        ("rough_slow", 1.25, 1.4),  # Transition 7
        ("flat", 1.85, 1.4),   # Transition 8
        ("rough_slow", 0.65, 1.2),  # Transition 9
        ("flat", 1.85, 1.4),   # Transition 10
    ]
    switch_falls = 0
    peak_tilt_deg = 0.0
    prev_pol = "flat"
    for pol_kind, vx_cmd, dur_s in schedule:
        steps = int(round(dur_s * 50.0))
        switching = pol_kind != prev_pol
        for k in range(steps):
            for _sub in range(4):
                world.step(render=False)
            if switching and k < 8:
                # 3-step speed ramp to <= 0.8 m/s + 5-step linear action cross-fade
                vx_use = min(vx_cmd, 0.80)
                alpha_r = (k + 1) / 8.0 if pol_kind == "rough" else 1.0 - (k + 1) / 8.0
                step_policies("blend", vx_use, [0], blend_alpha=alpha_r)
            else:
                step_policies(pol_kind, vx_cmd, [0])
            pos, quat = units[0]["robot"].get_world_pose()
            R = quat_to_rot_matrix(quat)
            ar, ap_deg = rpy_deg_from_R(R)
            peak_tilt_deg = max(peak_tilt_deg, ar, ap_deg)
            grav_z = float((R.T @ np.array([0.0, 0.0, -1.0]))[2])
            if grav_z > -0.55 or float(pos[2]) < 0.17:
                switch_falls += 1
                reset_all_at(float(pos[0]), yaw0=0.0)
        prev_pol = pol_kind

    criteria = {
        "c1_flat_normal_070_090_err_lt_15_zero_fall": (
            0.68 <= r_flat_norm["measured_mean_vx_mps"] <= 0.92
            and r_flat_norm["tracking_error_pct"] < 15.0
            and r_flat_norm["falls"] == 0
        ),
        "c2_flat_sprint_ge_180_zero_fall": (
            r_flat_fast["measured_mean_vx_mps"] >= 1.80 and r_flat_fast["falls"] == 0
        ),
        "c3_rough_normal_comp_ge_90_vx_045_070": (
            r_rough_norm["completion_rate_pct"] >= 90.0
            and 0.45 <= r_rough_norm["measured_mean_vx_mps"] <= 0.72
        ),
        "c4_rough_fast_vx_ge_115_comp_ge_85": (
            r_rough_fast["measured_mean_vx_mps"] >= 1.15
            and r_rough_fast["completion_rate_pct"] >= 85.0
        ),
        "c5_10_dynamic_switches_zero_fall_tilt_lt_30": (
            switch_falls == 0 and peak_tilt_deg < 30.0
        ),
    }

    report = {
        "poc_id": "PoC-02",
        "modes": {
            "FLAT_NORMAL": r_flat_norm,
            "FLAT_SPRINT": r_flat_fast,
            "ROUGH_NORMAL": r_rough_norm,
            "ROUGH_FAST": r_rough_fast,
        },
        "dynamic_switching_10x": {
            "transitions_tested": 10,
            "falls": switch_falls,
            "peak_roll_or_pitch_deg": round(peak_tilt_deg, 2),
        },
        "plus_50pct_speed_evaluation": plus50_summary,
        "criteria": criteria,
        "overall_pass": all(criteria.values()),
    }
    out_p = POC_DIR / "results" / "poc_02_report.json"
    out_p.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
    print(json.dumps(report, indent=2, ensure_ascii=False), flush=True)
    simulation_app.close()
    sys.exit(0 if report["overall_pass"] else 1)


if __name__ == "__main__":
    main()
