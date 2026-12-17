"""Step 1 Standalone 4-Test Unit Verification under version3 physical conditions.

Replicates ``int4/tools/step_test.py`` physics conditions:
  - Empty flat ground plane, PhysX friction 0.5 / 0.5, restitution 0.0
  - Official Unitree Go2 USD (no foot friction override)
  - 200 Hz physics / 50 Hz RL policy, DCMotor (KP=25.0, KD=0.5)
  - ``sim_2robots.py`` exponential command filter (0.65 * old + 0.35 * new @ 50 Hz)

Runs 4 required verification suites for each requested mode (flat_sprint, rough_fast, dual):
  1. Stand <-> Forward (0.35 / 1.0 m/s) <-> Emergency Stop stability
  2. Pure in-place rotation (vx=0, wz=+0.55, +0.90, -0.90 rad/s for 5 s) + foot lift ratio
  3. Backward (-0.35, -0.15 m/s) and lateral (+0.30, -0.30 m/s) stability
  4. Box step traversal (10 cm, 14 cm, 5 reps each @ 0.9 m/s)

Usage:
  PYTHONPATH=/home/rokey/ares_rl_qownsdud/ares ~/isaacsim/python.sh \
      rl_locomotion/verify_step1.py --modes flat_sprint,rough_fast,dual \
      --out rl_locomotion/results/step1_report.json
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path

PKG_DIR = Path(__file__).resolve().parent
REPO_DIR = PKG_DIR.parent
if str(REPO_DIR) not in sys.path:
    sys.path.insert(0, str(REPO_DIR))

ap = argparse.ArgumentParser()
ap.add_argument("--modes", default="flat_sprint,rough_fast,dual")
ap.add_argument("--reps", type=int, default=5)
ap.add_argument("--out", default=str(PKG_DIR / "results" / "step1_report.json"))
ap.add_argument("--rough-policy", default="", help="Optional override path for rough/v3_matched TorchScript policy")
ap.add_argument("--window", action="store_true", help="Show Isaac Sim GUI window (default headless)")
ARGS, _ = ap.parse_known_args()

from isaacsim import SimulationApp  # noqa: E402

simulation_app = SimulationApp({"headless": not ARGS.window})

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


def add_box(stage, path: str, centre: tuple[float, float, float], size: tuple[float, float, float]) -> None:
    c = UsdGeom.Cube.Define(stage, path)
    c.CreateSizeAttr(1.0)
    x = UsdGeom.Xformable(c)
    x.AddTranslateOp().Set(Gf.Vec3d(*centre))
    x.AddScaleOp().Set(Gf.Vec3f(*size))
    UsdPhysics.CollisionAPI.Apply(c.GetPrim())
    PhysxSchema.PhysxContactReportAPI.Apply(c.GetPrim()).CreateThresholdAttr().Set(0.0)


def angle_diff(a: float, b: float) -> float:
    d = a - b
    return math.atan2(math.sin(d), math.cos(d))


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
    # Exact version3 / step_test.py floor friction: 0.5 / 0.5, restitution 0.0
    world.scene.add_default_ground_plane(static_friction=0.5, dynamic_friction=0.5, restitution=0.0)

    sun = UsdLux.DistantLight.Define(stage, "/World/Sun")
    sun.CreateIntensityAttr(3000.0)
    UsdGeom.Xformable(sun).AddRotateXYZOp().Set(Gf.Vec3f(-40.0, 0.0, 30.0))
    UsdLux.DomeLight.Define(stage, "/World/Sky").CreateIntensityAttr(600.0)

    # Box lanes matching int4/tools/step_test.py geometry: (0.30, 2.0, h)
    box_lanes = {
        "box_10cm": {"h": 0.10, "y": 6.0, "prim": "/World/Box_10cm"},
        "box_14cm": {"h": 0.14, "y": 12.0, "prim": "/World/Box_14cm"},
    }
    for cfg in box_lanes.values():
        add_box(stage, cfg["prim"], (0.0, cfg["y"], cfg["h"] / 2.0), (0.30, 2.0, cfg["h"]))

    # Official Go2 USD (same as sim_2robots.py & step_test.py, NO foot friction override)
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
    print(f"[Step1] Go2 DOFs: {dof_names}", flush=True)

    sim_iface = get_physx_simulation_interface()
    sq = get_physx_scene_query_interface()

    state = {
        "runner": None,
        "want": np.zeros(3, dtype=np.float32),
        "cmd": np.zeros(3, dtype=np.float32),
        "step": 0,
        "fallen": False,
        "severe_tilt": False,
        "ready": False,
        "infer_ms": [],
        "foot_contacts_step": set(),
        "obs_contacts_step": [],
    }

    def on_physics(_dt: float) -> None:
        runner: PolicyRunner | None = state["runner"]
        if not state["ready"] or runner is None or state["fallen"]:
            return

        q = art.get_joint_positions().astype(np.float32)
        qd = art.get_joint_velocities().astype(np.float32)

        if state["step"] % 4 == 0:
            # sim_2robots.py exponential filter at 50 Hz
            state["cmd"][:] = 0.65 * state["cmd"] + 0.35 * state["want"]
            pos, quat = art.get_world_pose()
            R = quat_to_rot_matrix_np(quat)
            grav_z = float(-R[2, 2])  # R.T @ [0,0,-1] z-component
            if grav_z > -0.25 or float(pos[2]) < 0.08:
                state["fallen"] = True
                return
            if grav_z > -0.55 or float(pos[2]) < 0.17:
                state["severe_tilt"] = True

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

        tau = runner.compute_effort(q, qd)
        art.apply_action(ArticulationAction(joint_efforts=tau))
        state["step"] += 1

        # Contact tracking (feet on ground + robot on obstacles)
        hd, data = sim_iface.get_contact_report()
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
            link_name = links.get(me, me.rsplit("/", 1)[-1])
            if link_name in FEET:
                foot_set.add(link_name)
            if other.startswith("/World/Box_"):
                obs_hits.append((link_name, other))
        state["foot_contacts_step"] = foot_set
        if obs_hits:
            state["obs_contacts_step"].extend(obs_hits)

    world.add_physics_callback("verify_step1", on_physics)
    world.play()
    world.step(render=ARGS.window)

    def step_world() -> None:
        if ARGS.window:
            pos, _ = art.get_world_pose()
            set_camera_view(
                eye=[float(pos[0]) - 1.6, float(pos[1]) - 1.8, 0.95],
                target=[float(pos[0]) + 0.15, float(pos[1]), 0.28],
                camera_prim_path="/OmniverseKit_Persp",
            )
            world.step(render=True)
        else:
            world.step(render=False)

    def reset_robot(runner: PolicyRunner, x: float, y: float, yaw: float = 0.0, settle_s: float = 1.0) -> None:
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
        state["severe_tilt"] = False
        state["obs_contacts_step"].clear()
        state["runner"] = runner
        state["ready"] = True

        t_start = world.current_time
        while world.current_time - t_start < settle_s and not state["fallen"]:
            step_world()

    def read_pose_vel():
        pos, quat = art.get_world_pose()
        R = quat_to_rot_matrix_np(quat)
        yaw = math.atan2(float(R[1, 0]), float(R[0, 0]))
        up_z = float(R[2, 2])
        tilt_deg = math.degrees(math.acos(max(-1.0, min(1.0, up_z))))
        v_b = (R.T @ art.get_linear_velocity()).astype(np.float32)
        w_b = (R.T @ art.get_angular_velocity()).astype(np.float32)
        return pos.astype(np.float32), yaw, up_z, tilt_deg, v_b, w_b

    # ------------------------------------------------------------------
    # Test 1: Stand <-> Forward (0.35 / 1.0 m/s) <-> Emergency Stop
    # ------------------------------------------------------------------
    def run_test1_fwd_brake(runner: PolicyRunner) -> dict:
        reset_robot(runner, 0.0, 0.0, 0.0, settle_s=1.0)
        phases = [
            ("stand_init", (0.0, 0.0, 0.0), 1.5),
            ("fwd_0.35", (0.35, 0.0, 0.0), 4.0),
            ("brake_0.35", (0.0, 0.0, 0.0), 2.0),
            ("fwd_1.00", (1.00, 0.0, 0.0), 4.0),
            ("brake_1.00", (0.0, 0.0, 0.0), 2.0),
        ]
        out = {"fallen": False, "severe_tilt": False, "phases": {}}
        for name, cmd_xyz, dur in phases:
            state["want"][:] = cmd_xyz
            p0, _, _, _, _, _ = read_pose_vel()
            t0 = world.current_time
            vxs, tilts, up_low = [], [], 0
            n_samples = 0
            while world.current_time - t0 < dur:
                step_world()
                t_rel = world.current_time - t0
                pos, yaw, up_z, tilt_deg, v_b, w_b = read_pose_vel()
                tilts.append(tilt_deg)
                n_samples += 1
                if up_z < 0.97:
                    up_low += 1
                if t_rel >= 1.2:
                    vxs.append(float(v_b[0]))
                if state["fallen"]:
                    break
            p1, _, _, _, v_end, _ = read_pose_vel()
            disp = float(math.hypot(float(p1[0] - p0[0]), float(p1[1] - p0[1])))
            mean_vx = float(np.mean(vxs)) if vxs else 0.0
            entry = {
                "mean_vx_mps": round(mean_vx, 3),
                "disp_m": round(disp, 3),
                "max_tilt_deg": round(float(max(tilts)) if tilts else 0.0, 2),
                "up_z_lt_097_pct": round(100.0 * up_low / max(1, n_samples), 1),
                "end_speed_mps": round(float(math.hypot(float(v_end[0]), float(v_end[1]))), 3),
                "fallen": bool(state["fallen"]),
            }
            if cmd_xyz[0] > 0:
                entry["track_err_pct"] = round(abs(mean_vx - cmd_xyz[0]) / cmd_xyz[0] * 100.0, 1)
            out["phases"][name] = entry
            if state["fallen"]:
                out["fallen"] = True
                break
        out["severe_tilt"] = bool(state["severe_tilt"])
        out["dual_switches"] = runner.switch_count
        return out

    # ------------------------------------------------------------------
    # Test 2: Pure In-Place Rotation (vx=0, wz=+0.55, +0.90, -0.90, 5s)
    # ------------------------------------------------------------------
    def run_test2_pivot(runner: PolicyRunner) -> dict:
        results = {}
        for wz_target in (0.55, 0.90, -0.90):
            key = f"wz_{wz_target:+.2f}"
            reset_robot(runner, 0.0, 0.0, 0.0, settle_s=1.0)
            p0, prev_yaw, _, _, _, _ = read_pose_vel()
            total_yaw = 0.0
            state["want"][:] = (0.0, 0.0, wz_target)
            t0 = world.current_time
            wzs, tilts, drifts = [], [], []
            foot_air_ticks = {f: 0 for f in FEET}
            foot_toggles = {f: 0 for f in FEET}
            prev_contact = {f: True for f in FEET}
            total_ticks = 0
            while world.current_time - t0 < 5.0:
                step_world()
                t_rel = world.current_time - t0
                pos, yaw, up_z, tilt_deg, v_b, w_b = read_pose_vel()
                total_yaw += angle_diff(yaw, prev_yaw)
                prev_yaw = yaw
                tilts.append(tilt_deg)
                drifts.append(float(math.hypot(float(pos[0] - p0[0]), float(pos[1] - p0[1]))))
                if t_rel >= 0.8:
                    wzs.append(float(w_b[2]))
                    total_ticks += 1
                    cset = state["foot_contacts_step"]
                    for f in FEET:
                        in_c = f in cset
                        if not in_c:
                            foot_air_ticks[f] += 1
                        if in_c and not prev_contact[f]:
                            foot_toggles[f] += 1
                        prev_contact[f] = in_c
                if state["fallen"]:
                    break

            mean_wz = float(np.mean(wzs)) if wzs else 0.0
            err_pct = abs(mean_wz - wz_target) / abs(wz_target) * 100.0
            air_pct = 100.0 * sum(foot_air_ticks.values()) / max(1, 4 * total_ticks)
            step_hz = sum(foot_toggles.values()) / max(1e-6, 4.0 * 4.2)  # per-foot touchdown freq
            results[key] = {
                "target_wz": wz_target,
                "mean_wz": round(mean_wz, 3),
                "track_err_pct": round(err_pct, 1),
                "total_yaw_deg": round(math.degrees(total_yaw), 1),
                "max_xy_drift_m": round(float(max(drifts)) if drifts else 0.0, 3),
                "max_tilt_deg": round(float(max(tilts)) if tilts else 0.0, 2),
                "foot_air_pct": round(air_pct, 1),
                "foot_step_hz": round(step_hz, 2),
                "fallen": bool(state["fallen"]),
                "severe_tilt": bool(state["severe_tilt"]),
            }
        return results

    # ------------------------------------------------------------------
    # Test 3: Backward (-0.35, -0.15) & Lateral (+0.30, -0.30)
    # ------------------------------------------------------------------
    def run_test3_back_lat(runner: PolicyRunner) -> dict:
        trials = [
            ("back_-0.35", (-0.35, 0.0, 0.0), 0),
            ("back_-0.15", (-0.15, 0.0, 0.0), 0),
            ("lat_+0.30", (0.0, 0.30, 0.0), 1),
            ("lat_-0.30", (0.0, -0.30, 0.0), 1),
        ]
        results = {}
        for name, cmd_xyz, axis in trials:
            reset_robot(runner, 0.0, 0.0, 0.0, settle_s=1.0)
            p0, _, _, _, _, _ = read_pose_vel()
            state["want"][:] = cmd_xyz
            t0 = world.current_time
            vels, tilts = [], []
            pos_at_15 = None
            while world.current_time - t0 < 4.0:
                step_world()
                t_rel = world.current_time - t0
                pos, yaw, up_z, tilt_deg, v_b, w_b = read_pose_vel()
                tilts.append(tilt_deg)
                if t_rel >= 1.0:
                    vels.append(float(v_b[axis]))
                if pos_at_15 is None and t_rel >= 1.5:
                    pos_at_15 = pos[:2].copy()
                if state["fallen"]:
                    break
            p1, _, _, _, _, _ = read_pose_vel()
            target_v = cmd_xyz[axis]
            mean_v = float(np.mean(vels)) if vels else 0.0
            err_pct = abs(mean_v - target_v) / abs(target_v) * 100.0
            late_move = float(np.linalg.norm(p1[:2] - pos_at_15)) if pos_at_15 is not None else 0.0
            results[name] = {
                "target_v": target_v,
                "mean_v": round(mean_v, 3),
                "track_err_pct": round(err_pct, 1),
                "disp_m": round(float(np.linalg.norm(p1[:2] - p0[:2])), 3),
                "late_2.5s_move_m": round(late_move, 3),
                "stuck": bool(late_move < 0.12),
                "max_tilt_deg": round(float(max(tilts)) if tilts else 0.0, 2),
                "fallen": bool(state["fallen"]),
                "severe_tilt": bool(state["severe_tilt"]),
            }
        return results

    # ------------------------------------------------------------------
    # Test 4: Box 10 cm & 14 cm Traversal (5 reps each @ 0.9 m/s)
    # ------------------------------------------------------------------
    def run_test4_boxes(runner: PolicyRunner, reps: int) -> dict:
        results = {}
        for name, cfg in box_lanes.items():
            y_lane = cfg["y"]
            start_x = -1.8
            s_pass = 1.8 + 0.15 + 1.0  # 2.95 m (matches step_test.py)
            rep_rows = []
            passes = 0
            falls = 0
            stucks = 0
            max_tilts = []
            for rep in range(reps):
                reset_robot(runner, start_x, y_lane, 0.0, settle_s=1.0)
                t0 = world.current_time
                hist = []
                tilts = []
                shin_hits = 0
                body_hits = 0
                res_label = "timeout"
                t_pass = None
                while True:
                    t = world.current_time - t0
                    ramp = min(1.0, t / 0.5)
                    pos, yaw, up_z, tilt_deg, v_b, w_b = read_pose_vel()
                    s = float(pos[0] - start_x)
                    look_x = start_x + s + 1.0
                    look_y = y_lane
                    err = angle_diff(math.atan2(look_y - float(pos[1]), look_x - float(pos[0])), yaw)
                    state["want"][:] = (0.9 * ramp, 0.0, float(np.clip(1.25 * err, -0.95, 0.95)))

                    step_world()
                    pos, yaw, up_z, tilt_deg, v_b, w_b = read_pose_vel()
                    if t >= 0.5:
                        tilts.append(tilt_deg)
                    s = float(pos[0] - start_x)
                    hist.append((t, s))

                    if state["obs_contacts_step"]:
                        for link_name, _other in state["obs_contacts_step"]:
                            if link_name in FEET:
                                pass
                            elif "calf" in link_name:
                                shin_hits += 1
                            else:
                                body_hits += 1
                        state["obs_contacts_step"].clear()

                    if state["fallen"]:
                        res_label = "fall"
                        falls += 1
                        break
                    if s >= s_pass:
                        res_label = "pass"
                        t_pass = round(t, 2)
                        passes += 1
                        break
                    back = [q for q in hist if q[0] >= t - 3.0]
                    if t > 3.5 and back[-1][1] - back[0][1] < 0.05:
                        res_label = "stuck"
                        stucks += 1
                        break
                    if t > 10.0:
                        res_label = "timeout"
                        stucks += 1
                        break

                tmax = round(float(max(tilts)) if tilts else 0.0, 2)
                max_tilts.append(tmax)
                rep_rows.append(
                    {
                        "rep": rep,
                        "result": res_label,
                        "t_pass_s": t_pass,
                        "max_tilt_deg": tmax,
                        "shin_hits": shin_hits,
                        "body_hits": body_hits,
                        "dual_switches": runner.switch_count,
                        "end_active_policy": runner.active_policy,
                    }
                )
            results[name] = {
                "height_m": cfg["h"],
                "pass_count": passes,
                "reps": reps,
                "pass_rate": f"{passes}/{reps}",
                "falls": falls,
                "stucks": stucks,
                "max_tilt_deg_worst": round(max(max_tilts) if max_tilts else 0.0, 2),
                "max_tilt_deg_mean": round(float(np.mean(max_tilts)) if max_tilts else 0.0, 2),
                "runs": rep_rows,
            }
        return results

    modes = [m.strip() for m in ARGS.modes.split(",") if m.strip()]
    report = {
        "conditions": {
            "ground_friction": [0.5, 0.5],
            "go2_usd": go2_usd,
            "physics_hz": 200,
            "policy_hz": 50,
            "cmd_filter": "0.65*old + 0.35*new",
        },
        "modes": {},
    }

    t_wall_all = time.perf_counter()
    for mode in modes:
        print(f"\n================ [Step1] Testing mode: {mode} ================", flush=True)
        runner = PolicyRunner(
            mode=mode,
            dof_names=dof_names,
            own_prim=GO2_PRIM,
            rough_policy_path=(ARGS.rough_policy or None),
        )
        state["infer_ms"].clear()

        t1 = run_test1_fwd_brake(runner)
        print(f"[{mode}] Test1 Fwd/Brake: {json.dumps(t1, ensure_ascii=False)}", flush=True)

        t2 = run_test2_pivot(runner)
        print(f"[{mode}] Test2 Pivot:     {json.dumps(t2, ensure_ascii=False)}", flush=True)

        t3 = run_test3_back_lat(runner)
        print(f"[{mode}] Test3 Back/Lat:  {json.dumps(t3, ensure_ascii=False)}", flush=True)

        t4 = run_test4_boxes(runner, reps=ARGS.reps)
        print(f"[{mode}] Test4 Boxes:     {json.dumps({k: {kk: vv for kk, vv in v.items() if kk != 'runs'} for k, v in t4.items()}, ensure_ascii=False)}", flush=True)

        ims = state["infer_ms"]
        report["modes"][mode] = {
            "test1_fwd_brake": t1,
            "test2_pivot": t2,
            "test3_back_lat": t3,
            "test4_boxes": t4,
            "timing_ms_per_policy_step": {
                "mean": round(float(np.mean(ims)) if ims else 0.0, 3),
                "p95": round(float(np.percentile(ims, 95)) if ims else 0.0, 3),
                "count": len(ims),
            },
        }

    report["total_wall_s"] = round(time.perf_counter() - t_wall_all, 2)
    out_path = Path(ARGS.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
    print(f"\n[Step1] Report saved to {out_path} (total wall {report['total_wall_s']}s)", flush=True)
    simulation_app.close()


if __name__ == "__main__":
    main()
