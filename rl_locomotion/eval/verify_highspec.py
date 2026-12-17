"""2-Gate 8-Test High-Spec GUI Verification & 100-Point Scorer (friction 0.5/0.5, official Go2).

Gate 1 (50 pts — R4 No-Regression Suite):
  1. Flat forward (0.35 / 1.00 m/s) & emergency brake (0.35->0, 1.00->0)
  2. Pure in-place pivot (+0.55, +0.90, -0.90 rad/s, 5 s) + foot air ratio
  3. Backward (-0.35, -0.15 m/s) & lateral (+0.30, -0.30 m/s)
  4. Vertical boxes: 10 cm (5 reps), 14 cm (5 reps) @ 0.9 m/s

Gate 2 (50 pts — High-Spec Envelope Suite):
  5. High-speed flat (1.50 m/s, 1.80 m/s) & emergency brake (1.80 -> 0.0)
  6. Fast pure in-place pivot (+1.40, -1.40 rad/s, 5 s)
  7. High obstacles (@ 0.9 m/s, 5 reps each): 16 cm box, 18 cm box, 12 cm floating bar (hospital chair-leg proxy)
  8. Lateral impulsive push recovery: 3x ±0.60 m/s instant velocity kicks while walking at 1.0 m/s

Usage:
  DISPLAY=:1 PYTHONPATH=/home/rokey/ares_rl_qownsdud ~/isaacsim/python.sh \
      /home/rokey/ares_rl_qownsdud/rl_locomotion/verify_highspec.py \
      --policy-path /home/rokey/ares_rl_qownsdud/rl_locomotion/policies/policy_v3_matched.pt \
      --label R4_baseline --window \
      --out /home/rokey/ares_rl_qownsdud/rl_locomotion/results/highspec_eval/eval_R4_baseline.json
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path

PKG_DIR = Path(__file__).resolve().parent
PARENT_DIR = PKG_DIR.parent
if str(PARENT_DIR) not in sys.path:
    sys.path.insert(0, str(PARENT_DIR))

ap = argparse.ArgumentParser()
ap.add_argument("--policy-path", required=True)
ap.add_argument("--label", default="candidate")
ap.add_argument("--reps", type=int, default=5)
ap.add_argument("--out", required=True)
ap.add_argument("--window", action="store_true", help="Show GUI window")
ARGS, _ = ap.parse_known_args()

from isaacsim import SimulationApp  # noqa: E402

simulation_app = SimulationApp({"headless": not ARGS.window, "width": 1280, "height": 720})

import numpy as np  # noqa: E402
import omni.usd  # noqa: E402
import torch  # noqa: E402
from isaacsim.core.api import World  # noqa: E402
from isaacsim.core.prims import SingleArticulation  # noqa: E402
from isaacsim.core.utils.stage import add_reference_to_stage  # noqa: E402
from isaacsim.core.utils.types import ArticulationAction  # noqa: E402
from isaacsim.core.utils.viewports import set_camera_view  # noqa: E402
from isaacsim.storage.native import get_assets_root_path  # noqa: E402
from omni.physx import get_physx_scene_query_interface, get_physx_simulation_interface  # noqa: E402
from pxr import Gf, PhysicsSchemaTools, PhysxSchema, UsdGeom, UsdLux, UsdPhysics  # noqa: E402

from rl_locomotion.adapter import PolicyRunner, quat_to_rot_matrix_np  # noqa: E402

FEET = ("FL_foot", "FR_foot", "RL_foot", "RR_foot")
GO2_PRIM = "/World/Go2"


def add_obs(stage, path: str, centre, size, color=(0.85, 0.45, 0.15)) -> None:
    c = UsdGeom.Cube.Define(stage, path)
    c.CreateSizeAttr(1.0)
    x = UsdGeom.Xformable(c)
    x.AddTranslateOp().Set(Gf.Vec3d(*centre))
    x.AddScaleOp().Set(Gf.Vec3f(*size))
    c.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    UsdPhysics.CollisionAPI.Apply(c.GetPrim())
    PhysxSchema.PhysxContactReportAPI.Apply(c.GetPrim()).CreateThresholdAttr().Set(0.0)


def angle_diff(a: float, b: float) -> float:
    d = a - b
    return math.atan2(math.sin(d), math.cos(d))


def clamp01(x: float) -> float:
    return max(0.0, min(1.0, float(x)))


def compute_scores(res: dict) -> dict:
    # ---------- Gate 1 (50 pts) ----------
    t1 = res["g1_fwd_brake"]
    p_035 = t1["phases"].get("fwd_0.35", {})
    p_100 = t1["phases"].get("fwd_1.00", {})
    b_100 = t1["phases"].get("brake_1.00", {})
    if t1["fallen"]:
        s_g1_fwd = 0.0
    else:
        err_avg = 0.5 * (p_035.get("track_err_pct", 100.0) + p_100.get("track_err_pct", 100.0))
        tilt_max = max(p_035.get("max_tilt_deg", 90.0), p_100.get("max_tilt_deg", 90.0))
        s_g1_fwd = (
            4.0 * clamp01(1.0 - err_avg / 15.0)
            + 4.0 * clamp01((10.0 - tilt_max) / 5.0)
            + 2.0 * clamp01((0.35 - b_100.get("disp_m", 1.0)) / 0.20)
        )

    t2 = res["g1_pivot"]
    piv_pts = 0.0
    for k in ("wz_+0.55", "wz_+0.90", "wz_-0.90"):
        d = t2[k]
        if d["fallen"]:
            continue
        piv_pts += (
            2.0 * clamp01(1.0 - d["track_err_pct"] / 20.0)
            + 1.5 * clamp01((0.18 - d["max_xy_drift_m"]) / 0.13)
            + 0.5 * clamp01((10.0 - d["max_tilt_deg"]) / 5.0)
        )
    s_g1_piv = piv_pts  # max 12

    t3 = res["g1_back_lat"]
    bl_pts = 0.0
    for k in ("back_-0.35", "back_-0.15", "lat_+0.30", "lat_-0.30"):
        d = t3[k]
        if d["fallen"] or d["stuck"]:
            continue
        err_cap = 60.0 if k == "back_-0.15" else 25.0
        bl_pts += 1.0 + 1.0 * clamp01(1.0 - d["track_err_pct"] / err_cap)
    s_g1_bl = bl_pts  # max 8

    b10 = res["g1_boxes"]["box_10cm"]
    b14 = res["g1_boxes"]["box_14cm"]
    s_g1_b10 = 6.0 * (b10["pass_count"] / b10["reps"]) + 4.0 * clamp01((22.0 - b10["max_tilt_deg_worst"]) / 14.0)
    s_g1_b14 = 6.0 * (b14["pass_count"] / b14["reps"]) + 4.0 * clamp01((25.0 - b14["max_tilt_deg_worst"]) / 13.0)

    gate1_score = round(s_g1_fwd + s_g1_piv + s_g1_bl + s_g1_b10 + s_g1_b14, 2)

    # Strict Gate 1 Pass Check (matches Plan B criteria)
    gate1_checks = {
        "fwd_no_fall": not t1["fallen"],
        "fwd_flat_tilt_le_8": max(p_035.get("max_tilt_deg", 99), p_100.get("max_tilt_deg", 99)) <= 8.0,
        "pivot_all_err_le_20": all((not t2[k]["fallen"]) and t2[k]["track_err_pct"] <= 20.0 for k in t2),
        "pivot_all_drift_le_015": all(t2[k]["max_xy_drift_m"] <= 0.15 for k in t2),
        "back_lat_no_fall_or_stuck": all((not t3[k]["fallen"]) and (not t3[k]["stuck"]) for k in t3),
        "box10_5of5_tilt_le_22": (b10["pass_count"] == b10["reps"]) and (b10["max_tilt_deg_worst"] <= 22.0),
        "box14_ge4of5_tilt_le_22": (b14["pass_count"] >= max(1, b14["reps"] - 1)) and (b14["max_tilt_deg_worst"] <= 22.0),
    }
    gate1_pass = all(gate1_checks.values())

    # ---------- Gate 2 (50 pts) ----------
    t5 = res["g2_high_speed"]
    p_150 = t5["phases"].get("fwd_1.50", {})
    p_180 = t5["phases"].get("fwd_1.80", {})
    b_180 = t5["phases"].get("brake_1.80", {})
    if t5["fallen"]:
        s_g2_hs = 0.0
    else:
        s_g2_hs = (
            4.0 * clamp01(1.0 - p_150.get("track_err_pct", 100.0) / 15.0)
            + 4.0 * clamp01(1.0 - p_180.get("track_err_pct", 100.0) / 15.0)
            + 2.0 * clamp01((12.0 - max(p_150.get("max_tilt_deg", 90.0), p_180.get("max_tilt_deg", 90.0))) / 7.0)
            + 2.0 * clamp01((0.65 - b_180.get("disp_m", 2.0)) / 0.35)
        )

    t6 = res["g2_fast_pivot"]
    fp_pts = 0.0
    for k in ("wz_+1.40", "wz_-1.40"):
        d = t6[k]
        if d["fallen"]:
            continue
        fp_pts += (
            2.0 * clamp01(1.0 - d["track_err_pct"] / 18.0)
            + 1.5 * clamp01((0.22 - d["max_xy_drift_m"]) / 0.16)
            + 0.5 * clamp01((12.0 - d["max_tilt_deg"]) / 6.0)
        )
    s_g2_fp = fp_pts  # max 8

    b16 = res["g2_high_obs"]["box_16cm"]
    b18 = res["g2_high_obs"]["box_18cm"]
    bar12 = res["g2_high_obs"]["bar_12cm"]
    s_g2_b16 = 7.0 * (b16["pass_count"] / b16["reps"]) + 3.0 * clamp01((28.0 - b16["max_tilt_deg_worst"]) / 14.0)
    s_g2_b18 = 6.0 * (b18["pass_count"] / b18["reps"]) + 2.0 * clamp01((32.0 - b18["max_tilt_deg_worst"]) / 14.0)
    s_g2_bar = 5.0 * (bar12["pass_count"] / bar12["reps"])

    t8 = res["g2_push"]
    if t8["falls"] > 0:
        s_g2_push = max(0.0, 2.0 - t8["falls"])
    else:
        s_g2_push = 4.0 + 3.0 * clamp01((28.0 - t8["max_tilt_deg"]) / 18.0)

    gate2_score = round(s_g2_hs + s_g2_fp + s_g2_b16 + s_g2_b18 + s_g2_bar + s_g2_push, 2)

    gate2_checks = {
        "hs_no_fall": not t5["fallen"],
        "hs_150_err_le_12": p_150.get("track_err_pct", 99) <= 12.0,
        "hs_180_err_le_12": p_180.get("track_err_pct", 99) <= 12.0,
        "hs_brake_le_055": b_180.get("disp_m", 99) <= 0.55,
        "fast_pivot_err_le_15": all((not t6[k]["fallen"]) and t6[k]["track_err_pct"] <= 15.0 for k in t6),
        "box16_ge4of5": b16["pass_count"] >= max(1, b16["reps"] - 1),
        "box18_ge3of5": b18["pass_count"] >= max(1, b18["reps"] - 2),
        "push_no_fall": t8["falls"] == 0,
    }
    gate2_pass = all(gate2_checks.values())

    return {
        "total_score": round(gate1_score + gate2_score, 2),
        "gate1_score": gate1_score,
        "gate2_score": gate2_score,
        "gate1_pass": gate1_pass,
        "gate2_pass": gate2_pass,
        "gate1_checks": gate1_checks,
        "gate2_checks": gate2_checks,
        "breakdown": {
            "g1_fwd_10": round(s_g1_fwd, 2),
            "g1_piv_12": round(s_g1_piv, 2),
            "g1_bl_8": round(s_g1_bl, 2),
            "g1_b10_10": round(s_g1_b10, 2),
            "g1_b14_10": round(s_g1_b14, 2),
            "g2_hs_12": round(s_g2_hs, 2),
            "g2_fp_8": round(s_g2_fp, 2),
            "g2_b16_10": round(s_g2_b16, 2),
            "g2_b18_8": round(s_g2_b18, 2),
            "g2_bar12_5": round(s_g2_bar, 2),
            "g2_push_7": round(s_g2_push, 2),
        },
    }


def main() -> None:
    torch.set_num_threads(2)
    root = get_assets_root_path()
    ctx = omni.usd.get_context()
    ctx.new_stage()
    for _ in range(5):
        simulation_app.update()
    stage = ctx.get_stage()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)

    world = World(stage_units_in_meters=1.0, physics_dt=1.0 / 200.0, rendering_dt=1.0 / 50.0)
    world.scene.add_default_ground_plane(static_friction=0.5, dynamic_friction=0.5, restitution=0.0)

    sun = UsdLux.DistantLight.Define(stage, "/World/Sun")
    sun.CreateIntensityAttr(3000.0)
    UsdGeom.Xformable(sun).AddRotateXYZOp().Set(Gf.Vec3f(-40.0, 0.0, 30.0))
    UsdLux.DomeLight.Define(stage, "/World/Sky").CreateIntensityAttr(600.0)

    obs_lanes = {
        "box_10cm": {"kind": "box", "h": 0.10, "y": 6.0, "prim": "/World/Obs_Box10", "color": (0.85, 0.80, 0.20)},
        "box_14cm": {"kind": "box", "h": 0.14, "y": 12.0, "prim": "/World/Obs_Box14", "color": (0.95, 0.50, 0.15)},
        "box_16cm": {"kind": "box", "h": 0.16, "y": 18.0, "prim": "/World/Obs_Box16", "color": (0.90, 0.25, 0.20)},
        "box_18cm": {"kind": "box", "h": 0.18, "y": 24.0, "prim": "/World/Obs_Box18", "color": (0.75, 0.15, 0.55)},
        "bar_12cm": {"kind": "bar", "h": 0.12, "y": 30.0, "prim": "/World/Obs_Bar12", "color": (0.20, 0.70, 0.90)},
    }
    for cfg in obs_lanes.values():
        if cfg["kind"] == "box":
            add_obs(stage, cfg["prim"], (0.0, cfg["y"], cfg["h"] / 2.0), (0.30, 2.0, cfg["h"]), cfg["color"])
        else:
            # Floating bar (same 6 cm x 4 cm cross-section as step_test.py, top at h)
            add_obs(stage, cfg["prim"], (0.0, cfg["y"], cfg["h"] - 0.02), (0.06, 2.0, 0.04), cfg["color"])

    go2_usd = root + "/Isaac/Robots/Unitree/Go2/go2.usd"
    add_reference_to_stage(go2_usd, GO2_PRIM)
    links: dict[str, str] = {}
    for p in stage.Traverse():
        s = str(p.GetPath())
        if not s.startswith(GO2_PRIM + "/"):
            continue
        if p.IsA(UsdPhysics.RevoluteJoint):
            d = UsdPhysics.DriveAPI.Get(p, "angular")
            if d:
                d.CreateTypeAttr("force")
                d.CreateStiffnessAttr(0.0)
                d.CreateDampingAttr(0.0)
        if p.HasAPI(UsdPhysics.RigidBodyAPI):
            PhysxSchema.PhysxContactReportAPI.Apply(p).CreateThresholdAttr().Set(0.0)
            links[s] = p.GetName()

    art = world.scene.add(SingleArticulation(prim_path=GO2_PRIM, name="go2", position=np.array([0.0, 0.0, 0.42])))
    world.reset()
    dof_names = list(art.dof_names)
    sim_iface = get_physx_simulation_interface()
    sq = get_physx_scene_query_interface()

    runner = PolicyRunner(
        mode="v3_matched",
        dof_names=dof_names,
        own_prim=GO2_PRIM,
        rough_policy_path=ARGS.policy_path,
    )

    state = {
        "want": np.zeros(3, dtype=np.float32),
        "cmd": np.zeros(3, dtype=np.float32),
        "step": 0,
        "fallen": False,
        "ready": False,
        "infer_ms": [],
        "foot_contacts_step": set(),
        "obs_contacts_step": [],
    }

    def on_physics(_dt: float) -> None:
        if not state["ready"] or state["fallen"]:
            return
        q = art.get_joint_positions().astype(np.float32)
        qd = art.get_joint_velocities().astype(np.float32)
        if state["step"] % 4 == 0:
            state["cmd"][:] = 0.65 * state["cmd"] + 0.35 * state["want"]
            pos, quat = art.get_world_pose()
            R = quat_to_rot_matrix_np(quat)
            if float(-R[2, 2]) > -0.25 or float(pos[2]) < 0.08:
                state["fallen"] = True
                return
            t0 = time.perf_counter()
            runner.compute_target(
                pos=pos,
                quat_wxyz=quat,
                lin_vel_world=art.get_linear_velocity(),
                ang_vel_world=art.get_angular_velocity(),
                q_sim=q,
                qd_sim=qd,
                cmd=state["cmd"],
                scene_query=sq,
            )
            state["infer_ms"].append((time.perf_counter() - t0) * 1e3)
        art.apply_action(ArticulationAction(joint_efforts=runner.compute_effort(q, qd)))
        state["step"] += 1

        hd, _ = sim_iface.get_contact_report()
        foot_set = set()
        obs_hits = []
        for h in hd:
            a = str(PhysicsSchemaTools.intToSdfPath(h.actor0))
            b = str(PhysicsSchemaTools.intToSdfPath(h.actor1))
            ca = str(PhysicsSchemaTools.intToSdfPath(h.collider0))
            cb = str(PhysicsSchemaTools.intToSdfPath(h.collider1))
            if a.startswith(GO2_PRIM + "/"):
                me, other = a, cb
            elif b.startswith(GO2_PRIM + "/"):
                me, other = b, ca
            else:
                continue
            lname = links.get(me, me.rsplit("/", 1)[-1])
            if lname in FEET:
                foot_set.add(lname)
            if other.startswith("/World/Obs_"):
                obs_hits.append((lname, other))
        state["foot_contacts_step"] = foot_set
        if obs_hits:
            state["obs_contacts_step"].extend(obs_hits)

    world.add_physics_callback("verify_highspec", on_physics)
    world.play()
    world.step(render=ARGS.window)

    def step_world() -> None:
        if ARGS.window:
            pos, _ = art.get_world_pose()
            set_camera_view(
                eye=[float(pos[0]) - 1.8, float(pos[1]) - 1.7, 1.0],
                target=[float(pos[0]) + 0.2, float(pos[1]), 0.28],
                camera_prim_path="/OmniverseKit_Persp",
            )
            world.step(render=True)
        else:
            world.step(render=False)

    def reset_robot(x: float, y: float, yaw: float = 0.0, settle_s: float = 0.8) -> None:
        state["ready"] = False
        ctrl = art.get_articulation_controller()
        ctrl.set_gains(kps=np.zeros(12, dtype=np.float32), kds=np.zeros(12, dtype=np.float32))
        ctrl.set_max_efforts(runner.effort_sim)
        runner.reset(start_standing=True)
        quat = np.array([math.cos(yaw / 2.0), 0.0, 0.0, math.sin(yaw / 2.0)], dtype=np.float32)
        art.set_world_pose(position=np.array([x, y, 0.42], dtype=np.float32), orientation=quat)
        art.set_linear_velocity(np.zeros(3, dtype=np.float32))
        art.set_angular_velocity(np.zeros(3, dtype=np.float32))
        art.set_joint_positions(runner.default_sim)
        art.set_joint_velocities(np.zeros(12, dtype=np.float32))
        state["want"][:] = 0.0
        state["cmd"][:] = 0.0
        state["step"] = 0
        state["fallen"] = False
        state["obs_contacts_step"].clear()
        state["ready"] = True
        t_s = world.current_time
        while world.current_time - t_s < settle_s and not state["fallen"]:
            step_world()

    def read_pv():
        pos, quat = art.get_world_pose()
        R = quat_to_rot_matrix_np(quat)
        yaw = math.atan2(float(R[1, 0]), float(R[0, 0]))
        up_z = float(R[2, 2])
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, up_z))))
        v_b = (R.T @ art.get_linear_velocity()).astype(np.float32)
        w_b = (R.T @ art.get_angular_velocity()).astype(np.float32)
        return pos.astype(np.float32), yaw, up_z, tilt, v_b, w_b

    def run_fwd_phases(phases: list[tuple[str, tuple[float, float, float], float]], start_x: float = -8.0) -> dict:
        reset_robot(start_x, 0.0, 0.0)
        out = {"fallen": False, "phases": {}}
        for name, cmd_xyz, dur in phases:
            state["want"][:] = cmd_xyz
            p0, _, _, _, _, _ = read_pv()
            t0 = world.current_time
            vxs, tilts, up_low, n_s = [], [], 0, 0
            while world.current_time - t0 < dur:
                step_world()
                t_rel = world.current_time - t0
                pos, yaw, up_z, tilt, v_b, _ = read_pv()
                tilts.append(tilt)
                n_s += 1
                if up_z < 0.97:
                    up_low += 1
                if t_rel >= 1.2:
                    vxs.append(float(v_b[0]))
                if state["fallen"]:
                    break
            p1, _, _, _, v_end, _ = read_pv()
            disp = float(math.hypot(float(p1[0] - p0[0]), float(p1[1] - p0[1])))
            mvx = float(np.mean(vxs)) if vxs else 0.0
            entry = {
                "mean_vx_mps": round(mvx, 3),
                "disp_m": round(disp, 3),
                "max_tilt_deg": round(float(max(tilts)) if tilts else 0.0, 2),
                "up_z_lt_097_pct": round(100.0 * up_low / max(1, n_s), 1),
                "end_speed_mps": round(float(math.hypot(float(v_end[0]), float(v_end[1]))), 3),
                "fallen": bool(state["fallen"]),
            }
            if cmd_xyz[0] > 0:
                entry["track_err_pct"] = round(abs(mvx - cmd_xyz[0]) / cmd_xyz[0] * 100.0, 1)
            out["phases"][name] = entry
            if state["fallen"]:
                out["fallen"] = True
                break
        return out

    def run_pivots(targets: tuple[float, ...]) -> dict:
        results = {}
        for wz_t in targets:
            key = f"wz_{wz_t:+.2f}"
            reset_robot(0.0, 0.0, 0.0)
            p0, prev_yaw, _, _, _, _ = read_pv()
            total_yaw = 0.0
            state["want"][:] = (0.0, 0.0, wz_t)
            t0 = world.current_time
            wzs, tilts, drifts = [], [], []
            air_ticks = {f: 0 for f in FEET}
            tot_ticks = 0
            while world.current_time - t0 < 5.0:
                step_world()
                t_rel = world.current_time - t0
                pos, yaw, _, tilt, _, w_b = read_pv()
                total_yaw += angle_diff(yaw, prev_yaw)
                prev_yaw = yaw
                tilts.append(tilt)
                drifts.append(float(math.hypot(float(pos[0] - p0[0]), float(pos[1] - p0[1]))))
                if t_rel >= 0.8:
                    wzs.append(float(w_b[2]))
                    tot_ticks += 1
                    cset = state["foot_contacts_step"]
                    for f in FEET:
                        if f not in cset:
                            air_ticks[f] += 1
                if state["fallen"]:
                    break
            mwz = float(np.mean(wzs)) if wzs else 0.0
            results[key] = {
                "target_wz": wz_t,
                "mean_wz": round(mwz, 3),
                "track_err_pct": round(abs(mwz - wz_t) / abs(wz_t) * 100.0, 1),
                "total_yaw_deg": round(math.degrees(total_yaw), 1),
                "max_xy_drift_m": round(float(max(drifts)) if drifts else 0.0, 3),
                "max_tilt_deg": round(float(max(tilts)) if tilts else 0.0, 2),
                "foot_air_pct": round(100.0 * sum(air_ticks.values()) / max(1, 4 * tot_ticks), 1),
                "fallen": bool(state["fallen"]),
            }
        return results

    def run_back_lat() -> dict:
        trials = [
            ("back_-0.35", (-0.35, 0.0, 0.0), 0),
            ("back_-0.15", (-0.15, 0.0, 0.0), 0),
            ("lat_+0.30", (0.0, 0.30, 0.0), 1),
            ("lat_-0.30", (0.0, -0.30, 0.0), 1),
        ]
        results = {}
        for name, cmd_xyz, axis in trials:
            reset_robot(0.0, 0.0, 0.0)
            p0, _, _, _, _, _ = read_pv()
            state["want"][:] = cmd_xyz
            t0 = world.current_time
            vels, tilts = [], []
            p15 = None
            while world.current_time - t0 < 4.0:
                step_world()
                t_rel = world.current_time - t0
                pos, _, _, tilt, v_b, _ = read_pv()
                tilts.append(tilt)
                if t_rel >= 1.0:
                    vels.append(float(v_b[axis]))
                if p15 is None and t_rel >= 1.5:
                    p15 = pos[:2].copy()
                if state["fallen"]:
                    break
            p1, _, _, _, _, _ = read_pv()
            tv = cmd_xyz[axis]
            mv = float(np.mean(vels)) if vels else 0.0
            late = float(np.linalg.norm(p1[:2] - p15)) if p15 is not None else 0.0
            results[name] = {
                "target_v": tv,
                "mean_v": round(mv, 3),
                "track_err_pct": round(abs(mv - tv) / abs(tv) * 100.0, 1),
                "disp_m": round(float(np.linalg.norm(p1[:2] - p0[:2])), 3),
                "late_2.5s_move_m": round(late, 3),
                "stuck": bool(late < 0.12),
                "max_tilt_deg": round(float(max(tilts)) if tilts else 0.0, 2),
                "fallen": bool(state["fallen"]),
            }
        return results

    def run_obs_suite(names: tuple[str, ...]) -> dict:
        results = {}
        for name in names:
            cfg = obs_lanes[name]
            y_lane = cfg["y"]
            start_x = -1.8
            s_pass = 2.95
            passes = falls = stucks = 0
            max_tilts, shin_list, body_list = [], [], []
            for rep in range(ARGS.reps):
                reset_robot(start_x, y_lane, 0.0)
                t0 = world.current_time
                hist, tilts = [], []
                shin = body = 0
                while True:
                    t = world.current_time - t0
                    ramp = min(1.0, t / 0.5)
                    pos, yaw, _, tilt, _, _ = read_pv()
                    s = float(pos[0] - start_x)
                    err = angle_diff(math.atan2(y_lane - float(pos[1]), (start_x + s + 1.0) - float(pos[0])), yaw)
                    state["want"][:] = (0.9 * ramp, 0.0, float(np.clip(1.25 * err, -0.95, 0.95)))
                    step_world()
                    pos, yaw, _, tilt, _, _ = read_pv()
                    if t >= 0.5:
                        tilts.append(tilt)
                    s = float(pos[0] - start_x)
                    hist.append((t, s))
                    if state["obs_contacts_step"]:
                        for lname, _ in state["obs_contacts_step"]:
                            if lname in FEET:
                                pass
                            elif "calf" in lname:
                                shin += 1
                            else:
                                body += 1
                        state["obs_contacts_step"].clear()
                    if state["fallen"]:
                        falls += 1
                        break
                    if s >= s_pass:
                        passes += 1
                        break
                    back = [q for q in hist if q[0] >= t - 3.0]
                    if t > 3.5 and back[-1][1] - back[0][1] < 0.05:
                        stucks += 1
                        break
                    if t > 10.0:
                        stucks += 1
                        break
                max_tilts.append(round(float(max(tilts)) if tilts else 0.0, 2))
                shin_list.append(shin)
                body_list.append(body)
            results[name] = {
                "height_m": cfg["h"],
                "pass_count": passes,
                "reps": ARGS.reps,
                "pass_rate": f"{passes}/{ARGS.reps}",
                "falls": falls,
                "stucks": stucks,
                "max_tilt_deg_worst": round(max(max_tilts) if max_tilts else 0.0, 2),
                "max_tilt_deg_mean": round(float(np.mean(max_tilts)) if max_tilts else 0.0, 2),
                "mean_shin_hits": round(float(np.mean(shin_list)), 1),
                "mean_body_hits": round(float(np.mean(body_list)), 1),
            }
        return results

    def run_push_test() -> dict:
        reset_robot(-6.0, 0.0, 0.0)
        t0 = world.current_time
        push_times = [2.0, 4.5, 7.0]
        push_signs = [1.0, -1.0, 1.0]
        pushed = [False, False, False]
        tilts = []
        falls = 0
        while world.current_time - t0 < 9.5:
            t = world.current_time - t0
            pos, yaw, _, tilt, _, _ = read_pv()
            err = angle_diff(math.atan2(0.0 - float(pos[1]), 1.5), yaw)
            state["want"][:] = (1.0, 0.0, float(np.clip(1.25 * err, -0.95, 0.95)))
            for i, pt in enumerate(push_times):
                if (not pushed[i]) and t >= pt:
                    pushed[i] = True
                    v_now = art.get_linear_velocity().astype(np.float32)
                    v_now[1] += push_signs[i] * 0.60
                    art.set_linear_velocity(v_now)
            step_world()
            _, _, _, tilt, _, _ = read_pv()
            tilts.append(tilt)
            if state["fallen"]:
                falls += 1
                break
        return {
            "pushes": len(push_times),
            "kick_mps": 0.60,
            "falls": falls,
            "max_tilt_deg": round(float(max(tilts)) if tilts else 0.0, 2),
        }

    t_all = time.perf_counter()
    print(f"\n================ [2-Gate Eval] {ARGS.label} ({ARGS.policy_path}) ================", flush=True)
    res = {}
    res["g1_fwd_brake"] = run_fwd_phases(
        [
            ("stand_init", (0.0, 0.0, 0.0), 1.2),
            ("fwd_0.35", (0.35, 0.0, 0.0), 3.5),
            ("brake_0.35", (0.0, 0.0, 0.0), 1.8),
            ("fwd_1.00", (1.00, 0.0, 0.0), 3.5),
            ("brake_1.00", (0.0, 0.0, 0.0), 1.8),
        ]
    )
    res["g1_pivot"] = run_pivots((0.55, 0.90, -0.90))
    res["g1_back_lat"] = run_back_lat()
    res["g1_boxes"] = run_obs_suite(("box_10cm", "box_14cm"))

    res["g2_high_speed"] = run_fwd_phases(
        [
            ("fwd_1.50", (1.50, 0.0, 0.0), 3.5),
            ("fwd_1.80", (1.80, 0.0, 0.0), 3.5),
            ("brake_1.80", (0.0, 0.0, 0.0), 2.2),
        ],
        start_x=-14.0,
    )
    res["g2_fast_pivot"] = run_pivots((1.40, -1.40))
    res["g2_high_obs"] = run_obs_suite(("box_16cm", "box_18cm", "bar_12cm"))
    res["g2_push"] = run_push_test()

    scores = compute_scores(res)
    ims = state["infer_ms"]
    report = {
        "label": ARGS.label,
        "policy_path": str(Path(ARGS.policy_path).resolve()),
        "scores": scores,
        "timing_ms": {
            "mean": round(float(np.mean(ims)) if ims else 0.0, 3),
            "p95": round(float(np.percentile(ims, 95)) if ims else 0.0, 3),
        },
        "wall_s": round(time.perf_counter() - t_all, 1),
        "results": res,
    }
    out_p = Path(ARGS.out)
    out_p.parent.mkdir(parents=True, exist_ok=True)
    out_p.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
    print(
        f"[2-Gate Eval] {ARGS.label} | TOTAL={scores['total_score']}/100 "
        f"(G1={scores['gate1_score']}/50 pass={scores['gate1_pass']}, "
        f"G2={scores['gate2_score']}/50 pass={scores['gate2_pass']})\n"
        f"  Breakdown: {scores['breakdown']}\n"
        f"  G1 checks: {scores['gate1_checks']}\n"
        f"  G2 checks: {scores['gate2_checks']}",
        flush=True,
    )
    simulation_app.close()


if __name__ == "__main__":
    main()
