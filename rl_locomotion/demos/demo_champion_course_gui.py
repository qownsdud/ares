"""3rd-Person Long Hospital-Grade Test Course for Champion Policy (`policy_v3_highspec.pt`).

Demonstrates the 96.02/100 champion policy (235-D -> 12-D) live in 1.0x real-time
with a smooth 3rd-person chase camera over a ~95 m, 9-zone realistic hospital-grade course
(friction 0.5/0.5, difficulty calibrated to stay realistic around the hospital map):

  Zone 1 (x = -2..12 m) : In-Place Precision & Fast Pivot -> Corridor Dash (1.0->1.75 m/s) -> Clean Brake
  Zone 2 (x = 12..23 m) : Hospital Door Sills & Thresholds (4 -> 6 -> 8 -> 10 cm)
  Zone 3 (x = 23..34 m) : Narrow Corridor Cart/Bed Slalom (smooth S-curve steering)
  Zone 4 (x = 34..45 m) : Light Floor Debris / Tiles Field (3.0~8.0 cm)
  Zone 5 (x = 45..56 m) : Gentle Wheelchair Ramp (~8.5 deg up/down) + Mild Uneven Deck (4~6 cm)
  Zone 6 (x = 56..67 m) : 4-Step Hospital Staircase Up & Down (11 cm/step, 44 cm peak)
  Zone 7 (x = 67..76 m) : Upper-End Thresholds & Floor Pipe (12 cm -> 14 cm -> 10 cm bar)
  Zone 8 (x = 76..87 m) : Emergency Corridor Sprint (1.60 m/s) + 2x Moderate Lateral Push Recovery
  Zone 9 (x = 87..93 m) : Precision Ward Maneuvers (back -0.35/-0.15, lat ±0.30, 360° check) -> Loop

Usage:
  DISPLAY=:1 PYTHONPATH=/home/rokey/ares_rl_qownsdud ~/isaacsim/python.sh \
      /home/rokey/ares_rl_qownsdud/rl_locomotion/demo_champion_course_gui.py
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

DEFAULT_CHAMPION_PT = str(RL_DIR / "policies" / "policy_v3_highspec.pt")

ap = argparse.ArgumentParser()
ap.add_argument("--policy-path", default=DEFAULT_CHAMPION_PT)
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


def slalom_target_y(x: float) -> float:
    """Smooth hospital-corridor S-curve centerline through Zone 3 (x in [23.0, 34.0])."""
    if x < 23.0 or x > 34.0:
        return 0.0
    u = (x - 23.0) / 11.0  # 0..1
    # Smooth window * sine wave: swings +0.90 m around x=25.75, -0.90 m around x=31.25
    env = math.sin(math.pi * u)
    return 0.95 * env * math.sin(2.0 * math.pi * u)


def build_course(stage) -> None:
    # Corridor side guide rails (visual only, 4.4 m wide hospital hallway)
    for y_edge, tag in ((-2.2, "R"), (2.2, "L")):
        add_box(
            stage,
            f"/World/Track/HallWall_{tag}",
            (45.0, y_edge, 0.06),
            (102.0, 0.08, 0.12),
            (0.84, 0.88, 0.92),
            collider=False,
        )

    # Zone floor divider stripes (visual only)
    markers = [
        ("Z1_Lobby", -2.0, (0.20, 0.82, 0.40)),
        ("Z2_Sills", 12.0, (0.25, 0.72, 0.90)),
        ("Z3_Slalom", 23.0, (0.95, 0.78, 0.18)),
        ("Z4_Debris", 34.0, (0.88, 0.56, 0.22)),
        ("Z5_Ramp", 45.0, (0.68, 0.38, 0.88)),
        ("Z6_Stairs", 56.0, (0.20, 0.55, 0.95)),
        ("Z7_HighSills", 67.0, (0.92, 0.32, 0.25)),
        ("Z8_SprintPush", 76.0, (0.15, 0.85, 0.72)),
        ("Z9_WardFinale", 87.0, (0.96, 0.88, 0.20)),
    ]
    for name, zx, rgb in markers:
        add_box(stage, f"/World/Track/Marker_{name}", (zx, 0.0, 0.002), (0.15, 4.2, 0.004), rgb, collider=False)

    # Zone 2: Hospital Door Sills, Cable Covers & Low Thresholds (4 -> 6 -> 8 -> 10 cm)
    sills = [
        ("Sill_04cm", 14.0, 0.04, 0.24, (0.45, 0.78, 0.85)),
        ("Sill_06cm", 16.5, 0.06, 0.28, (0.35, 0.78, 0.65)),
        ("Sill_08cm", 19.0, 0.08, 0.34, (0.75, 0.80, 0.25)),
        ("Sill_10cm", 21.5, 0.10, 0.38, (0.92, 0.62, 0.20)),
    ]
    for name, sx, h, depth, col in sills:
        add_box(stage, f"/World/Track/{name}", (sx, 0.0, 0.5 * h), (depth, 4.0, h), col)

    # Zone 3: Hospital Corridor Cart / Bed Slalom Obstacles (x in [23.0, 34.0])
    # Placed opposite the smooth S-curve so robot weaves cleanly with generous clearance
    carts = [
        ("Cart_1_R", 25.8, -0.95, 1.35, 1.05, 0.72, (0.85, 0.88, 0.94)),
        ("Cart_2_L", 28.5, 1.15, 1.10, 0.90, 0.72, (0.72, 0.84, 0.95)),
        ("Cart_3_L", 31.3, 0.95, 1.35, 1.05, 0.72, (0.85, 0.88, 0.94)),
    ]
    for name, cx, cy, sx, sy, sz, col in carts:
        add_box(stage, f"/World/Track/{name}", (cx, cy, 0.5 * sz), (sx, sy, sz), col)
        # Visual red caution base trim
        add_box(stage, f"/World/Track/{name}_Trim", (cx, cy, 0.03), (sx + 0.04, sy + 0.04, 0.06), (0.88, 0.25, 0.22), collider=False)

    # Zone 4: Light Hospital Floor Debris / Fallen Tiles (3.0~8.0 cm, x in [35.0, 44.0])
    rng = np.random.default_rng(20261217)
    UsdGeom.Xform.Define(stage, "/World/Track/Debris")
    idx = 0
    for rx in np.arange(35.0, 44.0, 0.48):
        for ry in np.arange(-1.55, 1.56, 0.46):
            if rng.random() < 0.62:
                h = float(rng.uniform(0.030, 0.080))
                sx = float(rng.uniform(0.28, 0.44))
                sy = float(rng.uniform(0.28, 0.44))
                yaw = float(rng.uniform(-22.0, 22.0))
                t = (h - 0.030) / 0.050
                col = (0.62 + 0.22 * t, 0.58 - 0.10 * t, 0.50 - 0.14 * t)
                add_box(stage, f"/World/Track/Debris/d_{idx}", (float(rx), float(ry), 0.5 * h), (sx, sy, h), col, yaw_deg=yaw)
                idx += 1

    # Zone 5: Gentle Hospital Wheelchair Ramp (~8.5 deg, peak 0.30 m) + Mild Uneven Deck (4~6 cm)
    ramp_len = 2.05
    ramp_h = 0.30
    ramp_deg = math.degrees(math.asin(ramp_h / ramp_len))
    x_r = 46.0
    add_box(
        stage,
        "/World/Track/RampUp",
        (x_r + 0.5 * ramp_len * math.cos(math.radians(ramp_deg)), 0.0, 0.5 * ramp_h - 0.04),
        (ramp_len, 4.0, 0.08),
        (0.56, 0.38, 0.78),
        pitch_deg=-ramp_deg,
    )
    deck_start = x_r + ramp_len * math.cos(math.radians(ramp_deg)) - 0.02
    deck_len = 4.20
    add_box(
        stage,
        "/World/Track/RampDeck",
        (deck_start + 0.5 * deck_len, 0.0, 0.5 * ramp_h),
        (deck_len, 4.0, ramp_h),
        (0.46, 0.34, 0.66),
    )
    # Mild staggered expansion joints / floor plates on deck (4~6.5 cm)
    for k, bx in enumerate(np.arange(deck_start + 0.60, deck_start + deck_len - 0.45, 0.75)):
        bh = 0.042 + 0.022 * (k % 2)
        by = -0.35 if (k % 2 == 0) else 0.35
        add_box(
            stage,
            f"/World/Track/DeckPlate_{k}",
            (float(bx), by, ramp_h + 0.5 * bh),
            (0.36, 1.05, bh),
            (0.92, 0.72, 0.25),
        )
    x_rd = deck_start + deck_len - 0.02
    add_box(
        stage,
        "/World/Track/RampDn",
        (x_rd + 0.5 * ramp_len * math.cos(math.radians(ramp_deg)), 0.0, 0.5 * ramp_h - 0.04),
        (ramp_len, 4.0, 0.08),
        (0.56, 0.38, 0.78),
        pitch_deg=ramp_deg,
    )

    # Zone 6: 4-Step Hospital Staircase Up & Down (11 cm/step -> 44 cm peak, wide 0.40 m tread)
    n_steps = 4
    step_h = 0.11
    tread = 0.40
    x_cur = 57.2
    for k in range(n_steps):
        h = (k + 1) * step_h
        shade = 0.34 + 0.10 * k
        add_box(stage, f"/World/Track/StairUp_{k}", (x_cur + 0.5 * tread, 0.0, 0.5 * h), (tread, 4.0, h), (0.24, shade + 0.14, 0.84))
        x_cur += tread
    plat_len = 1.60
    top_h = n_steps * step_h
    add_box(stage, "/World/Track/StairLanding", (x_cur + 0.5 * plat_len, 0.0, 0.5 * top_h), (plat_len, 4.0, top_h), (0.20, 0.74, 0.90))
    x_cur += plat_len
    for k in range(n_steps - 1, -1, -1):
        h = (k + 1) * step_h
        shade = 0.34 + 0.10 * k
        add_box(stage, f"/World/Track/StairDn_{k}", (x_cur + 0.5 * tread, 0.0, 0.5 * h), (tread, 4.0, h), (0.24, shade + 0.14, 0.84))
        x_cur += tread

    # Zone 7: Upper-End Hospital Thresholds & Floor Pipe Bar (12 cm -> 14 cm -> 10 cm narrow bar)
    high_sills = [
        ("Step_12cm", 68.8, 0.12, 0.40, (0.94, 0.54, 0.16)),
        ("Step_14cm", 71.4, 0.14, 0.40, (0.88, 0.26, 0.24)),
        ("PipeBar_10cm", 74.0, 0.10, 0.12, (0.92, 0.82, 0.18)),
    ]
    for name, sx, h, depth, col in high_sills:
        add_box(stage, f"/World/Track/{name}", (sx, 0.0, 0.5 * h), (depth, 4.0, h), col)

    # Zone 8: Open Emergency Corridor Sprint Lane (x in [76, 87]) - clean visual floor chevrons
    for k, cx in enumerate((78.0, 80.5, 83.0, 85.5)):
        add_box(stage, f"/World/Track/SprintPad_{k}", (cx, 0.0, 0.002), (0.35, 1.4, 0.004), (0.18, 0.85, 0.72), collider=False)

    # Zone 9: Precision Ward Finale Box (visual target square at x=90.5)
    add_box(stage, "/World/Track/WardPad", (90.5, 0.0, 0.002), (3.4, 3.4, 0.004), (0.92, 0.90, 0.35), collider=False)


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

    # Bright clean indoor-hospital daylight lighting
    dome = UsdLux.DomeLight.Define(stage, "/World/DomeLight")
    dome.CreateIntensityAttr(900.0)
    sun = UsdLux.DistantLight.Define(stage, "/World/SunLight")
    sun.CreateIntensityAttr(2400.0)
    UsdGeom.Xformable(sun).AddRotateXYZOp().Set(Gf.Vec3f(-42.0, 18.0, 35.0))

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

    art = world.scene.add(SingleArticulation(prim_path=GO2_PRIM, name="go2_champion", position=np.array([-2.0, 0.0, 0.42])))
    world.reset()

    dof_names = list(art.dof_names)
    sq = get_physx_scene_query_interface()
    runner = PolicyRunner(
        mode="v3_matched",
        dof_names=dof_names,
        own_prim=GO2_PRIM,
        rough_policy_path=ARGS.policy_path,
        stand_gate=StandStillGate(calm_steps=10**9),
    )

    state = {
        "want": np.zeros(3, dtype=np.float32),
        "cmd": np.zeros(3, dtype=np.float32),
        "step": 0,
        "falls": 0,
        "ready": False,
        "reset_req": None,
        "push_req": None,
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
        if state["push_req"] is not None:
            dv = state["push_req"]
            state["push_req"] = None
            cur_v = art.get_linear_velocity()
            if cur_v is not None:
                art.set_linear_velocity(cur_v + np.array(dv, dtype=np.float32))
        q = art.get_joint_positions().astype(np.float32)
        qd = art.get_joint_velocities().astype(np.float32)
        if state["step"] % 4 == 0:
            state["cmd"][:] = 0.65 * state["cmd"] + 0.35 * state["want"]
            pos, quat = art.get_world_pose()
            R = quat_to_rot_matrix_np(quat)
            if float(-R[2, 2]) > -0.25 or float(pos[2]) < 0.08:
                state["falls"] += 1
                print(f"[CHAMPION DEMO] Fall #{state['falls']} at x={pos[0]:.2f} -> recovering", flush=True)
                put_robot(float(pos[0]), float(slalom_target_y(float(pos[0]))), float(max(0.45, pos[2] + 0.40)), 0.0)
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

    world.add_physics_callback("champion_course_gui", on_physics)
    world.play()
    put_robot(-2.0, 0.0, 0.42, 0.0)
    state["ready"] = True

    print(
        f"[CHAMPION DEMO] 95m Hospital-Grade Test Course started | policy={ARGS.policy_path} | friction={ARGS.friction}",
        flush=True,
    )
    print("[CHAMPION DEMO] Close the Isaac Sim window whenever you want to exit.", flush=True)

    cam_eye = None
    cam_tgt = None
    lap = 1
    phase = "pivot_slow_L"
    phase_t0 = world.current_time
    log_t = 0.0
    z1_braked = False
    z6_paused = False
    z6_pause_t0 = 0.0
    push1_done = False
    push2_done = False
    frame_dt = (1.0 / 50.0) / max(0.25, ARGS.realtime)
    last_wall = time.perf_counter()

    def zone_label(x: float, ph: str) -> str:
        if ph.startswith("pivot") or ph == "align":
            return f"Z1 Lobby Check ({ph})"
        if ph == "z1_brake":
            return "Z1 Corridor Emergency Brake"
        if ph == "z6_landing_pause":
            return "Z6 Stair Landing Pause (44 cm)"
        if ph.startswith("finale"):
            return f"Z9 Ward Precision Finale ({ph})"
        if x < 12.0:
            return "Z1 Lobby High-Speed Dash (1.0->1.75 m/s)"
        if x < 23.0:
            return "Z2 Hospital Door Sills (4->6->8->10 cm)"
        if x < 34.0:
            return "Z3 Corridor Cart Slalom (S-Curve)"
        if x < 45.0:
            return "Z4 Light Floor Debris (3~8 cm)"
        if x < 56.0:
            return "Z5 Wheelchair Ramp (8.5 deg) & Deck"
        if x < 67.0:
            return "Z6 4-Step Hospital Stairs Up & Down"
        if x < 76.0:
            return "Z7 High Sills & Pipe Bar (12/14/10 cm)"
        if x < 87.0:
            return "Z8 Emergency Sprint + Lateral Push"
        return "Z9 Ward Precision Finale"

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

        # Lookahead path follower (handles smooth S-curve in Zone 3 and centerline elsewhere)
        look_dx = 1.45 if (22.5 <= x <= 34.5) else 1.60
        tgt_y = slalom_target_y(x + look_dx)
        look_err = angle_diff(math.atan2(tgt_y - y, look_dx), yaw)
        wz_track = float(np.clip(1.55 * look_err, -1.10, 1.10))

        if phase == "pivot_slow_L":
            state["want"][:] = (0.0, 0.0, 0.90)
            if now - phase_t0 >= 2.8:
                phase = "pivot_fast_R"
                phase_t0 = now
        elif phase == "pivot_fast_R":
            state["want"][:] = (0.0, 0.0, -1.40)
            if now - phase_t0 >= 2.4:
                phase = "align"
                phase_t0 = now
        elif phase == "align":
            err0 = angle_diff(0.0, yaw)
            state["want"][:] = (0.0, 0.0, float(np.clip(2.0 * err0, -1.0, 1.0)))
            if abs(err0) < 0.08 or now - phase_t0 >= 2.2:
                phase = "course"
                phase_t0 = now
        elif phase == "z1_brake":
            state["want"][:] = (0.0, 0.0, 0.0)
            if now - phase_t0 >= 1.4:
                phase = "course"
                phase_t0 = now
        elif phase == "z6_landing_pause":
            state["want"][:] = (0.0, 0.0, float(np.clip(-1.4 * yaw, -0.6, 0.6)))
            if now - z6_pause_t0 >= 1.1:
                phase = "course"
                phase_t0 = now
        elif phase == "course":
            # Zone 1: fast corridor dash -> clean emergency brake before Zone 2 sills
            if x < 11.2:
                if x < 1.5:
                    vx = 1.00
                elif x < 6.0:
                    vx = 1.55
                else:
                    vx = 1.75
            elif x < 12.0 and not z1_braked:
                z1_braked = True
                phase = "z1_brake"
                phase_t0 = now
                vx = 0.0
            elif x < 23.0:
                vx = 0.92
            elif x < 34.0:
                vx = 0.95
            elif x < 45.0:
                vx = 0.88
            elif x < 56.0:
                vx = 0.86
            elif x < 67.0:
                # Brief confident stop on top of the 4-step hospital staircase landing
                if (59.2 <= x <= 60.0) and not z6_paused:
                    z6_paused = True
                    z6_pause_t0 = now
                    phase = "z6_landing_pause"
                    vx = 0.0
                else:
                    vx = 0.78
            elif x < 76.0:
                vx = 0.85
            elif x < 89.0:
                vx = 1.25 if x < 79.0 else 1.60
                # Trigger 2 moderate lateral pushes (±0.45 m/s) during Zone 8 sprint
                if x >= 80.5 and not push1_done:
                    push1_done = True
                    state["push_req"] = (0.0, 0.45, 0.0)
                    print(f"[CHAMPION DEMO] Lateral push #1 (+0.45 m/s) at x={x:.2f}m!", flush=True)
                if x >= 84.5 and not push2_done:
                    push2_done = True
                    state["push_req"] = (0.0, -0.45, 0.0)
                    print(f"[CHAMPION DEMO] Lateral push #2 (-0.45 m/s) at x={x:.2f}m!", flush=True)
            else:
                vx = 0.0
                phase = "finale_brake"
                phase_t0 = now
            state["want"][:] = (vx, 0.0, wz_track)
        elif phase == "finale_brake":
            state["want"][:] = (0.0, 0.0, 0.0)
            if now - phase_t0 >= 1.6:
                phase = "finale_back_fast"
                phase_t0 = now
        elif phase == "finale_back_fast":
            state["want"][:] = (-0.35, 0.0, float(np.clip(-1.2 * yaw, -0.6, 0.6)))
            if now - phase_t0 >= 2.8:
                phase = "finale_back_slow"
                phase_t0 = now
        elif phase == "finale_back_slow":
            state["want"][:] = (-0.15, 0.0, float(np.clip(-1.2 * yaw, -0.6, 0.6)))
            if now - phase_t0 >= 2.4:
                phase = "finale_lat_L"
                phase_t0 = now
        elif phase == "finale_lat_L":
            state["want"][:] = (0.0, 0.30, float(np.clip(-1.2 * yaw, -0.6, 0.6)))
            if now - phase_t0 >= 2.6:
                phase = "finale_lat_R"
                phase_t0 = now
        elif phase == "finale_lat_R":
            state["want"][:] = (0.0, -0.30, float(np.clip(-1.2 * yaw, -0.6, 0.6)))
            if now - phase_t0 >= 2.6:
                phase = "finale_spin360"
                phase_t0 = now
        elif phase == "finale_spin360":
            state["want"][:] = (0.0, 0.0, 1.40)
            if now - phase_t0 >= 4.5:
                lap += 1
                print(f"\n[CHAMPION DEMO] === Lap {lap} starting (total falls so far: {state['falls']}) ===", flush=True)
                state["reset_req"] = (-2.0, 0.0, 0.42, 0.0)
                cam_eye = None
                cam_tgt = None
                z1_braked = False
                z6_paused = False
                push1_done = False
                push2_done = False
                phase = "pivot_slow_L"
                phase_t0 = now

        # Smooth 3rd-person rear-quarter chase camera (fixed +X world orientation so pivots stay comfortable to watch)
        if phase.startswith("pivot") or phase == "align" or phase == "finale_spin360":
            des_eye = np.array([x - 1.95, y - 1.50, z + 0.88], dtype=np.float32)
            des_tgt = np.array([x, y, z - 0.04], dtype=np.float32)
        else:
            des_eye = np.array([x - 2.45, y - 1.30, max(0.90, z + 0.95)], dtype=np.float32)
            des_tgt = np.array([x + 0.90, y, max(0.22, z - 0.04)], dtype=np.float32)

        if cam_eye is None:
            cam_eye, cam_tgt = des_eye.copy(), des_tgt.copy()
        else:
            cam_eye = cam_eye + 0.09 * (des_eye - cam_eye)
            cam_tgt = cam_tgt + 0.13 * (des_tgt - cam_tgt)
        set_camera_view(eye=cam_eye.tolist(), target=cam_tgt.tolist(), camera_prim_path="/OmniverseKit_Persp")

        if now - log_t >= 2.5:
            print(
                f"[CHAMPION Lap {lap}] t={now:5.1f}s | {zone_label(x, phase):40s} | "
                f"pos=({x:5.2f},{y:+5.2f},{z:4.2f}) | vx={float(v_b[0]):+5.2f} vy={float(v_b[1]):+5.2f} | "
                f"tilt={tilt_deg:4.1f}deg | falls={state['falls']}",
                flush=True,
            )
            log_t = now

        now_w = time.perf_counter()
        sleep_s = frame_dt - (now_w - last_wall)
        if sleep_s > 0.001:
            time.sleep(min(sleep_s, 0.04))
        last_wall = time.perf_counter()

    simulation_app.close()


if __name__ == "__main__":
    main()
