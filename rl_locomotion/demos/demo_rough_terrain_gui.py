"""3rd-Person Multi-Terrain GUI Showcase for `policy_v3_matched.pt` (Unitree Go2).

Demonstrates `v3_matched` (235-D -> 12-D) live in 1.0x real-time with a smooth 3rd-person
quarter-chase camera over 6 distinct terrain & maneuver zones (floor friction 0.5/0.5):
  1. Flat Sprint, Brake & Pure In-Place Pivot (x in [-3, +3])
  2. Continuous 3D Rubble Field (4.5~11.5 cm blocks, x in [+3.5, +12.5])
  3. Vertical Step Sequence: 8 cm -> 10 cm -> 12 cm -> 14 cm (x in [+13.5, +21.5])
  4. 5-Step Staircase Up & Down (10 cm per step, 50 cm peak, x in [+22.5, +30.5])
  5. 12-deg Ramps & Alternating Asymmetric Bumps (6~13 cm, x in [+31.5, +40.5])
  6. Backward & Lateral Sidestep Finale -> Seamless Loop (close window to exit)

Usage:
  DISPLAY=:1 PYTHONPATH=/home/rokey/ares_rl_qownsdud ~/isaacsim/python.sh \
      /home/rokey/ares_rl_qownsdud/rl_locomotion/demo_rough_terrain_gui.py
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from pathlib import Path

RL_DIR = Path(__file__).resolve().parent
PARENT_DIR = RL_DIR.parent
if str(PARENT_DIR) not in sys.path:
    sys.path.insert(0, str(PARENT_DIR))

ap = argparse.ArgumentParser()
ap.add_argument("--policy", default="v3_matched", choices=("v3_matched", "rough_fast", "flat_sprint", "dual"))
ap.add_argument("--policy-path", default="")
ap.add_argument("--friction", type=float, default=0.5, help="Ground static/dynamic friction (default 0.5)")
ap.add_argument("--realtime", type=float, default=1.0, help="Playback speed multiplier (1.0 = real-time)")
ARGS, _ = ap.parse_known_args()

from isaacsim import SimulationApp  # noqa: E402

simulation_app = SimulationApp({"headless": False, "width": 1440, "height": 840})

import numpy as np  # noqa: E402
import omni.usd  # noqa: E402
import torch  # noqa: E402
from isaacsim.core.api import World  # noqa: E402
from isaacsim.core.prims import SingleArticulation  # noqa: E402
from isaacsim.core.utils.stage import add_reference_to_stage  # noqa: E402
from isaacsim.core.utils.types import ArticulationAction  # noqa: E402
from isaacsim.core.utils.viewports import set_camera_view  # noqa: E402
from isaacsim.storage.native import get_assets_root_path  # noqa: E402
from omni.physx import get_physx_scene_query_interface  # noqa: E402
from pxr import Gf, UsdGeom, UsdLux, UsdPhysics  # noqa: E402

from rl_locomotion.adapter import PolicyRunner, StandStillGate, quat_to_rot_matrix_np  # noqa: E402

GO2_PRIM = "/World/Go2"


def add_box(
    stage,
    path: str,
    centre: tuple[float, float, float],
    size: tuple[float, float, float],
    color: tuple[float, float, float],
    pitch_deg: float = 0.0,
    yaw_deg: float = 0.0,
    collider: bool = True,
) -> None:
    c = UsdGeom.Cube.Define(stage, path)
    c.CreateSizeAttr(1.0)
    xf = UsdGeom.Xformable(c)
    xf.AddTranslateOp().Set(Gf.Vec3d(*centre))
    if abs(yaw_deg) > 1e-4:
        xf.AddRotateZOp().Set(float(yaw_deg))
    if abs(pitch_deg) > 1e-4:
        xf.AddRotateYOp().Set(float(pitch_deg))
    xf.AddScaleOp().Set(Gf.Vec3f(*size))
    c.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    if collider:
        UsdPhysics.CollisionAPI.Apply(c.GetPrim())


def build_course(stage) -> None:
    # Subtle lane guide strips (visual only)
    for y_edge in (-2.0, 2.0):
        add_box(stage, f"/World/Track/Rail_{'L' if y_edge > 0 else 'R'}", (22.0, y_edge, 0.015), (56.0, 0.08, 0.03), (0.85, 0.85, 0.88), collider=False)

    # Zone divider stripes on floor (visual only)
    markers = [
        ("Z1_Start", -3.0, (0.20, 0.80, 0.35)),
        ("Z2_Rubble", 3.5, (0.90, 0.55, 0.15)),
        ("Z3_Steps", 13.5, (0.95, 0.25, 0.25)),
        ("Z4_Stairs", 22.5, (0.20, 0.65, 0.95)),
        ("Z5_Ramps", 31.5, (0.75, 0.35, 0.90)),
        ("Z6_Finish", 41.0, (0.95, 0.90, 0.20)),
    ]
    for name, zx, rgb in markers:
        add_box(stage, f"/World/Track/Marker_{name}", (zx, 0.0, 0.002), (0.14, 3.9, 0.004), rgb, collider=False)

    # Zone 2: Continuous 3D Rubble Field (x in [4.0, 12.2], heights 4.5~11.5 cm)
    rng = np.random.default_rng(2026)
    UsdGeom.Xform.Define(stage, "/World/Track/Rubble")
    idx = 0
    for rx in np.arange(4.0, 12.2, 0.38):
        for ry in np.arange(-1.55, 1.56, 0.38):
            if rng.random() < 0.72:
                h = float(rng.uniform(0.045, 0.115))
                sx = float(rng.uniform(0.28, 0.42))
                sy = float(rng.uniform(0.28, 0.42))
                yaw = float(rng.uniform(-18.0, 18.0))
                t = (h - 0.045) / 0.070
                col = (0.45 + 0.35 * t, 0.38 + 0.12 * (1.0 - t), 0.28)
                add_box(stage, f"/World/Track/Rubble/b_{idx}", (float(rx), float(ry), 0.5 * h), (sx, sy, h), col, yaw_deg=yaw)
                idx += 1

    # Zone 3: Vertical Step Sequence (8 cm -> 10 cm -> 12 cm -> 14 cm, 0.35 m deep)
    steps_spec = [
        ("Step_08cm", 14.5, 0.08, (0.25, 0.75, 0.35)),
        ("Step_10cm", 16.5, 0.10, (0.85, 0.80, 0.20)),
        ("Step_12cm", 18.5, 0.12, (0.95, 0.52, 0.15)),
        ("Step_14cm", 20.5, 0.14, (0.90, 0.22, 0.22)),
    ]
    for name, sx, h, col in steps_spec:
        add_box(stage, f"/World/Track/{name}", (sx, 0.0, 0.5 * h), (0.35, 3.6, h), col)

    # Zone 4: 5-Step Staircase Up (10 cm per step -> 50 cm peak) + Platform + 5-Step Down
    n_steps = 5
    step_h = 0.10
    tread = 0.38
    x_cur = 23.2
    for k in range(n_steps):
        h = (k + 1) * step_h
        shade = 0.30 + 0.10 * k
        add_box(stage, f"/World/Track/StairUp_{k}", (x_cur + 0.5 * tread, 0.0, 0.5 * h), (tread, 3.6, h), (0.22, shade + 0.15, 0.85))
        x_cur += tread
    # Top platform (1.2 m long, 0.50 m tall)
    plat_len = 1.20
    top_h = n_steps * step_h
    add_box(stage, "/World/Track/StairTop", (x_cur + 0.5 * plat_len, 0.0, 0.5 * top_h), (plat_len, 3.6, top_h), (0.18, 0.75, 0.92))
    x_cur += plat_len
    # 5 steps down
    for k in range(n_steps - 1, -1, -1):
        h = (k + 1) * step_h
        shade = 0.30 + 0.10 * k
        add_box(stage, f"/World/Track/StairDn_{k}", (x_cur + 0.5 * tread, 0.0, 0.5 * h), (tread, 3.6, h), (0.22, shade + 0.15, 0.85))
        x_cur += tread

    # Zone 5: Ramp Up (11 deg) + Staggered Asymmetric Bumps + Ramp Down (11 deg)
    # Ramp up: length 1.8 m, height 0.34 m (~10.8 deg)
    ramp_len = 1.80
    ramp_h = 0.34
    ramp_deg = math.degrees(math.asin(ramp_h / ramp_len))
    x_r = 32.0
    add_box(
        stage,
        "/World/Track/RampUp",
        (x_r + 0.5 * ramp_len * math.cos(math.radians(ramp_deg)), 0.0, 0.5 * ramp_h - 0.04),
        (ramp_len, 3.6, 0.08),
        (0.62, 0.34, 0.82),
        pitch_deg=-ramp_deg,
    )
    # Elevated bumpy bridge (x in [33.75, 37.55], base z = 0.34 m)
    bridge_start = 33.75
    bridge_len = 3.80
    add_box(
        stage,
        "/World/Track/BridgeDeck",
        (bridge_start + 0.5 * bridge_len, 0.0, 0.5 * ramp_h),
        (bridge_len, 3.6, ramp_h),
        (0.45, 0.28, 0.65),
    )
    # Asymmetric staggered bumps on top of bridge (6~11 cm alternating left/right)
    for k, bx in enumerate(np.arange(bridge_start + 0.45, bridge_start + bridge_len - 0.35, 0.55)):
        bh = 0.07 + 0.04 * (k % 2)
        by = -0.32 if (k % 2 == 0) else 0.32
        add_box(
            stage,
            f"/World/Track/BridgeBump_{k}",
            (float(bx), by, ramp_h + 0.5 * bh),
            (0.32, 0.85, bh),
            (0.95, 0.68, 0.20),
        )
    # Ramp down
    x_rd = bridge_start + bridge_len
    add_box(
        stage,
        "/World/Track/RampDn",
        (x_rd + 0.5 * ramp_len * math.cos(math.radians(ramp_deg)), 0.0, 0.5 * ramp_h - 0.04),
        (ramp_len, 3.6, 0.08),
        (0.62, 0.34, 0.82),
        pitch_deg=ramp_deg,
    )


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

    # Pleasant bright studio daylight
    dome = UsdLux.DomeLight.Define(stage, "/World/DomeLight")
    dome.CreateIntensityAttr(850.0)
    sun = UsdLux.DistantLight.Define(stage, "/World/SunLight")
    sun.CreateIntensityAttr(2600.0)
    UsdGeom.Xformable(sun).AddRotateXYZOp().Set(Gf.Vec3f(-42.0, 20.0, 35.0))

    world = World(stage_units_in_meters=1.0, physics_dt=1.0 / 200.0, rendering_dt=1.0 / 50.0)
    world.scene.add_default_ground_plane(static_friction=ARGS.friction, dynamic_friction=ARGS.friction, restitution=0.0)

    build_course(stage)

    go2_usd = root + "/Isaac/Robots/Unitree/Go2/go2.usd"
    add_reference_to_stage(go2_usd, GO2_PRIM)
    for p in stage.Traverse():
        if str(p.GetPath()).startswith(GO2_PRIM + "/") and p.IsA(UsdPhysics.RevoluteJoint):
            d = UsdPhysics.DriveAPI.Get(p, "angular")
            if d:
                d.CreateTypeAttr("force")
                d.CreateStiffnessAttr(0.0)
                d.CreateDampingAttr(0.0)

    art = world.scene.add(SingleArticulation(prim_path=GO2_PRIM, name="go2_demo", position=np.array([-3.0, 0.0, 0.42])))
    world.reset()

    dof_names = list(art.dof_names)
    sq = get_physx_scene_query_interface()
    runner = PolicyRunner(
        mode=ARGS.policy,
        dof_names=dof_names,
        own_prim=GO2_PRIM,
        rough_policy_path=(ARGS.policy_path or None),
        stand_gate=StandStillGate(calm_steps=10**9),  # always keep policy standing smoothly
    )

    state = {
        "want": np.zeros(3, dtype=np.float32),
        "cmd": np.zeros(3, dtype=np.float32),
        "step": 0,
        "falls": 0,
        "ready": False,
        "reset_req": None,
    }

    def put_robot(x: float, y: float, z: float, yaw: float) -> None:
        ctrl = art.get_articulation_controller()
        ctrl.set_gains(kps=np.zeros(12, dtype=np.float32), kds=np.zeros(12, dtype=np.float32))
        ctrl.set_max_efforts(runner.effort_sim)
        runner.reset(start_standing=False)
        q_orient = np.array([math.cos(yaw / 2.0), 0.0, 0.0, math.sin(yaw / 2.0)], dtype=np.float32)
        art.set_world_pose(position=np.array([x, y, z], dtype=np.float32), orientation=q_orient)
        art.set_linear_velocity(np.zeros(3, dtype=np.float32))
        art.set_angular_velocity(np.zeros(3, dtype=np.float32))
        art.set_joint_positions(runner.default_sim)
        art.set_joint_velocities(np.zeros(12, dtype=np.float32))
        state["want"][:] = 0.0
        state["cmd"][:] = 0.0
        state["step"] = 0

    def on_physics(_dt: float) -> None:
        if not state["ready"]:
            return
        if state["reset_req"] is not None:
            rx, ry, rz, ryaw = state["reset_req"]
            state["reset_req"] = None
            put_robot(rx, ry, rz, ryaw)
            return
        q = art.get_joint_positions().astype(np.float32)
        qd = art.get_joint_velocities().astype(np.float32)
        if state["step"] % 4 == 0:
            state["cmd"][:] = 0.65 * state["cmd"] + 0.35 * state["want"]
            pos, quat = art.get_world_pose()
            R = quat_to_rot_matrix_np(quat)
            if float(-R[2, 2]) > -0.25 or float(pos[2]) < 0.08:
                state["falls"] += 1
                print(f"[DEMO] Fall #{state['falls']} at x={pos[0]:.2f} -> recovering in place", flush=True)
                put_robot(float(pos[0]), 0.0, float(max(0.45, pos[2] + 0.40)), 0.0)
                return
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
        tau = runner.compute_effort(q, qd)
        art.apply_action(ArticulationAction(joint_efforts=tau))
        state["step"] += 1

    world.add_physics_callback("demo_rough_gui", on_physics)
    world.play()
    put_robot(-3.0, 0.0, 0.42, 0.0)
    state["ready"] = True

    print(f"[DEMO] 3rd-Person Multi-Terrain Showcase started (policy={ARGS.policy}, friction={ARGS.friction})", flush=True)
    print("[DEMO] Close the Isaac Sim window to exit.", flush=True)

    cam_eye = None
    cam_tgt = None
    lap = 1
    phase = "pivot_left"
    phase_t0 = world.current_time
    log_t = 0.0
    frame_dt = (1.0 / 50.0) / max(0.25, ARGS.realtime)
    last_wall = time.perf_counter()

    def zone_label(x: float, ph: str) -> str:
        if ph.startswith("pivot"):
            return "Zone 1: Pure In-Place Pivot (+0.90 / -0.90 rad/s)"
        if ph.startswith("finale"):
            return f"Zone 6: Finale ({ph})"
        if x < 3.5:
            return "Zone 1: Flat Sprint (1.0 m/s)"
        if x < 13.5:
            return "Zone 2: Continuous 3D Rubble (4.5~11.5 cm)"
        if x < 22.5:
            return "Zone 3: Vertical Steps (8 -> 10 -> 12 -> 14 cm)"
        if x < 31.5:
            return "Zone 4: 5-Step Stairs Up & Down (50 cm peak)"
        if x < 41.0:
            return "Zone 5: 11-deg Ramps & Staggered Bumps"
        return "Zone 6: Finish Zone"

    while simulation_app.is_running():
        world.step(render=True)
        if not world.is_playing():
            continue
        pos, quat = art.get_world_pose()
        lv = art.get_linear_velocity()
        if lv is None:
            break
        R = quat_to_rot_matrix_np(quat)
        yaw = math.atan2(float(R[1, 0]), float(R[0, 0]))
        tilt_deg = math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))
        v_b = R.T @ lv
        now = world.current_time
        x, y, z = float(pos[0]), float(pos[1]), float(pos[2])

        # Centerline steering helper along +X (y=0)
        look_err = angle_diff(math.atan2(0.0 - y, 1.4), yaw)
        wz_track = float(np.clip(1.35 * look_err, -0.95, 0.95))

        if phase == "pivot_left":
            state["want"][:] = (0.0, 0.0, 0.90)
            if now - phase_t0 >= 3.2:
                phase = "pivot_right"
                phase_t0 = now
        elif phase == "pivot_right":
            state["want"][:] = (0.0, 0.0, -0.90)
            if now - phase_t0 >= 3.2:
                phase = "align"
                phase_t0 = now
        elif phase == "align":
            err0 = angle_diff(0.0, yaw)
            state["want"][:] = (0.0, 0.0, float(np.clip(1.8 * err0, -0.95, 0.95)))
            if abs(err0) < 0.12 or now - phase_t0 >= 2.5:
                phase = "course"
                phase_t0 = now
        elif phase == "course":
            if x < 3.5:
                vx = 1.00
            elif x < 13.5:
                vx = 0.85
            elif x < 22.5:
                vx = 0.90
            elif x < 31.5:
                vx = 0.78
            elif x < 41.2:
                vx = 0.85
            else:
                vx = 0.0
                phase = "finale_brake"
                phase_t0 = now
            state["want"][:] = (vx, 0.0, wz_track)
        elif phase == "finale_brake":
            state["want"][:] = (0.0, 0.0, 0.0)
            if now - phase_t0 >= 1.5:
                phase = "finale_back"
                phase_t0 = now
        elif phase == "finale_back":
            state["want"][:] = (-0.35, 0.0, float(np.clip(-1.2 * yaw, -0.6, 0.6)))
            if now - phase_t0 >= 3.0:
                phase = "finale_lat_L"
                phase_t0 = now
        elif phase == "finale_lat_L":
            state["want"][:] = (0.0, 0.30, float(np.clip(-1.2 * yaw, -0.6, 0.6)))
            if now - phase_t0 >= 2.5:
                phase = "finale_lat_R"
                phase_t0 = now
        elif phase == "finale_lat_R":
            state["want"][:] = (0.0, -0.30, float(np.clip(-1.2 * yaw, -0.6, 0.6)))
            if now - phase_t0 >= 2.5:
                lap += 1
                print(f"\n[DEMO] === Lap {lap} starting (total falls so far: {state['falls']}) ===", flush=True)
                state["reset_req"] = (-3.0, 0.0, 0.42, 0.0)
                cam_eye = None
                cam_tgt = None
                phase = "pivot_left"
                phase_t0 = now

        # Smooth 3rd-person rear-quarter chase camera (fixed +X world orientation during pivot so user doesn't get dizzy!)
        if phase.startswith("pivot") or phase == "align":
            des_eye = np.array([x - 1.9, y - 1.5, z + 0.85], dtype=np.float32)
            des_tgt = np.array([x, y, z - 0.05], dtype=np.float32)
        else:
            des_eye = np.array([x - 2.35, y - 1.35, max(0.85, z + 0.90)], dtype=np.float32)
            des_tgt = np.array([x + 0.75, y, max(0.22, z - 0.04)], dtype=np.float32)

        if cam_eye is None:
            cam_eye, cam_tgt = des_eye.copy(), des_tgt.copy()
        else:
            cam_eye = cam_eye + 0.10 * (des_eye - cam_eye)
            cam_tgt = cam_tgt + 0.14 * (des_tgt - cam_tgt)
        set_camera_view(eye=cam_eye.tolist(), target=cam_tgt.tolist(), camera_prim_path="/OmniverseKit_Persp")

        if now - log_t >= 2.0:
            print(
                f"[DEMO Lap {lap}] t={now:5.1f}s | {zone_label(x, phase):46s} | "
                f"pos=({x:5.2f},{y:5.2f},{z:4.2f}) | vx={float(v_b[0]):+5.2f} vy={float(v_b[1]):+5.2f} | "
                f"tilt={tilt_deg:4.1f}deg | falls={state['falls']}",
                flush=True,
            )
            log_t = now

        # Pace smoothly to ~1.0x real-time
        now_w = time.perf_counter()
        sleep_s = frame_dt - (now_w - last_wall)
        if sleep_s > 0.001:
            time.sleep(min(sleep_s, 0.04))
        last_wall = time.perf_counter()

    simulation_app.close()


if __name__ == "__main__":
    main()
