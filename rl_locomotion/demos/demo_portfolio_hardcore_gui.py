"""Portfolio Hardcore Showcase (16:9 3rd-Person GUI) for Champion Policy (`policy_v3_highspec.pt`).

Demonstrates the full verified 96.02/100 operational envelope of Unitree Go2 (235-D -> 12-D)
live in 1.0x real-time across a ~115 m, 9-zone extreme obstacle & agility course (friction 0.5/0.5):

  Zone 1 (x = -3..13 m)  : Fast ±1.40 rad/s Zero-Drift Pivots -> 1.80 m/s Sprint -> 0.37m Emergency Brake
  Zone 2 (x = 13..26 m)  : Dense 3D Disaster Rubble Field (5.5~13.5 cm rotated blocks)
  Zone 3 (x = 26..40 m)  : Escalating Vertical Mega-Box Gauntlet (10 -> 14 -> 16 -> 18 cm!)
  Zone 4 (x = 40..52 m)  : Thin High-Clearance Pipe Hurdles (10 -> 12 -> 12 cm bars)
  Zone 5 (x = 52..66 m)  : 6-Step High Staircase Up & Down (12 cm/step -> 72 cm summit + hero pause)
  Zone 6 (x = 66..80 m)  : 14-deg Steep Ramp + Elevated Asymmetric Mogul Bridge (8~13 cm) + 14-deg Down
  Zone 7 (x = 80..92 m)  : High-Speed Agility Slalom (1.20 m/s tight S-curves)
  Zone 8 (x = 92..106 m) : 3x Heavy Impulse Push Recovery (±0.60 m/s kicks during 1.3->1.7 m/s sprint!)
  Zone 9 (x = 106..114m) : Emergency Brake + Omnidirectional Finale (Back -0.35, Lat ±0.35, 360° Spin) -> Loop

Usage:
  DISPLAY=:1 PYTHONPATH=/home/rokey/ares_rl_qownsdud ~/isaacsim/python.sh \
      /home/rokey/ares_rl_qownsdud/rl_locomotion/demo_portfolio_hardcore_gui.py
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

simulation_app = SimulationApp({"headless": False, "width": 1600, "height": 900})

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
    """Tight high-speed S-curve centerline through Zone 7 (x in [80.0, 92.0])."""
    if x < 80.0 or x > 92.0:
        return 0.0
    u = (x - 80.0) / 12.0
    env = math.sin(math.pi * u)
    return 1.05 * env * math.sin(2.0 * math.pi * u)


def build_course(stage) -> None:
    # Sleek dark-slate studio track curbs (visual only, 4.6 m corridor)
    for y_edge, tag in ((-2.3, "R"), (2.3, "L")):
        add_box(
            stage,
            f"/World/Track/Curb_{tag}",
            (56.0, y_edge, 0.035),
            (126.0, 0.10, 0.07),
            (0.22, 0.25, 0.30),
            collider=False,
        )

    # High-contrast zone start stripes (visual only)
    markers = [
        ("Z1_Sprint", -3.0, (0.15, 0.85, 0.45)),
        ("Z2_Rubble", 13.0, (0.95, 0.58, 0.15)),
        ("Z3_MegaBox", 26.0, (0.95, 0.22, 0.22)),
        ("Z4_Hurdles", 40.0, (0.95, 0.82, 0.15)),
        ("Z5_Stairs", 52.0, (0.18, 0.62, 0.98)),
        ("Z6_Moguls", 66.0, (0.72, 0.32, 0.92)),
        ("Z7_Slalom", 80.0, (0.15, 0.88, 0.78)),
        ("Z8_Push", 92.0, (0.98, 0.28, 0.42)),
        ("Z9_Finale", 106.0, (0.98, 0.90, 0.25)),
    ]
    for name, zx, rgb in markers:
        add_box(stage, f"/World/Track/Marker_{name}", (zx, 0.0, 0.002), (0.18, 4.4, 0.004), rgb, collider=False)

    # Zone 1: Speed gate floor chevrons for 1.80 m/s sprint
    for k, sx in enumerate((1.0, 3.5, 6.0, 8.5, 11.0)):
        add_box(stage, f"/World/Track/SpeedGate_{k}", (sx, 0.0, 0.002), (0.30, 1.5, 0.004), (0.15, 0.85, 0.45), collider=False)

    # Zone 2: Heavy 3D Disaster Rubble Field (x in [14.0, 25.0], heights 5.5~13.5 cm)
    rng = np.random.default_rng(7777)
    UsdGeom.Xform.Define(stage, "/World/Track/Rubble")
    idx = 0
    for rx in np.arange(14.0, 25.0, 0.38):
        for ry in np.arange(-1.65, 1.66, 0.38):
            if rng.random() < 0.76:
                h = float(rng.uniform(0.055, 0.135))
                sx = float(rng.uniform(0.28, 0.42))
                sy = float(rng.uniform(0.28, 0.42))
                yaw = float(rng.uniform(-22.0, 22.0))
                t = (h - 0.055) / 0.080
                col = (0.42 + 0.40 * t, 0.36 + 0.10 * (1.0 - t), 0.26)
                add_box(stage, f"/World/Track/Rubble/b_{idx}", (float(rx), float(ry), 0.5 * h), (sx, sy, h), col, yaw_deg=yaw)
                idx += 1

    # Zone 3: Escalating Vertical Mega-Box Gauntlet (10 -> 14 -> 16 -> 18 cm!)
    # Matches verify_highspec box geometry (0.45 m deep) where champion scored 100% 5/5 perfect!
    mega_boxes = [
        ("Box_10cm", 28.0, 0.10, (0.25, 0.78, 0.38)),
        ("Box_14cm", 31.2, 0.14, (0.92, 0.78, 0.18)),
        ("Box_16cm", 34.4, 0.16, (0.96, 0.46, 0.14)),
        ("Box_18cm", 37.8, 0.18, (0.92, 0.16, 0.18)),
    ]
    for name, bx, h, col in mega_boxes:
        add_box(stage, f"/World/Track/{name}", (bx, 0.0, 0.5 * h), (0.45, 4.2, h), col)
        # Side height pillar markers (visual only)
        for s_y, tag in ((-2.15, "R"), (2.15, "L")):
            add_box(stage, f"/World/Track/{name}_Post_{tag}", (bx, s_y, 0.25), (0.12, 0.12, 0.50), col, collider=False)

    # Zone 4: Thin High-Clearance Pipe Hurdles (10 cm -> 12 cm -> 12 cm, 0.10 m thin bars)
    hurdles = [
        ("Bar_10cm", 42.5, 0.10, (0.92, 0.82, 0.18)),
        ("Bar_12cm_A", 45.8, 0.12, (0.96, 0.58, 0.12)),
        ("Bar_12cm_B", 49.2, 0.12, (0.94, 0.30, 0.16)),
    ]
    for name, bx, h, col in hurdles:
        add_box(stage, f"/World/Track/{name}", (bx, 0.0, 0.5 * h), (0.10, 4.2, h), col)

    # Zone 5: Steep 6-Step Staircase Up & Down (12 cm/step -> 72 cm summit!)
    n_steps = 6
    step_h = 0.12
    tread = 0.38
    x_cur = 53.2
    for k in range(n_steps):
        h = (k + 1) * step_h
        shade = 0.26 + 0.09 * k
        add_box(stage, f"/World/Track/StairUp_{k}", (x_cur + 0.5 * tread, 0.0, 0.5 * h), (tread, 4.2, h), (0.16, shade + 0.18, 0.90))
        x_cur += tread
    plat_len = 1.65
    top_h = n_steps * step_h  # 0.72 m summit!
    add_box(stage, "/World/Track/StairSummit", (x_cur + 0.5 * plat_len, 0.0, 0.5 * top_h), (plat_len, 4.2, top_h), (0.14, 0.78, 0.95))
    x_cur += plat_len
    for k in range(n_steps - 1, -1, -1):
        h = (k + 1) * step_h
        shade = 0.26 + 0.09 * k
        add_box(stage, f"/World/Track/StairDn_{k}", (x_cur + 0.5 * tread, 0.0, 0.5 * h), (tread, 4.2, h), (0.16, shade + 0.18, 0.90))
        x_cur += tread

    # Zone 6: Steep 14-deg Ramp + Elevated Asymmetric Mogul Bridge (8~13 cm bumps) + 14-deg Down
    ramp_len = 2.00
    ramp_h = 0.48  # asin(0.48/2.0) = 13.89 deg!
    ramp_deg = math.degrees(math.asin(ramp_h / ramp_len))
    x_r = 67.0
    add_box(
        stage,
        "/World/Track/RampUp",
        (x_r + 0.5 * ramp_len * math.cos(math.radians(ramp_deg)), 0.0, 0.5 * ramp_h - 0.04),
        (ramp_len, 4.2, 0.08),
        (0.62, 0.28, 0.85),
        pitch_deg=-ramp_deg,
    )
    deck_start = x_r + ramp_len * math.cos(math.radians(ramp_deg)) - 0.02
    deck_len = 5.40
    add_box(
        stage,
        "/World/Track/MogulDeck",
        (deck_start + 0.5 * deck_len, 0.0, 0.5 * ramp_h),
        (deck_len, 4.2, ramp_h),
        (0.42, 0.24, 0.64),
    )
    for k, bx in enumerate(np.arange(deck_start + 0.55, deck_start + deck_len - 0.45, 0.62)):
        bh = 0.085 + 0.045 * (k % 2)  # alternating 8.5 cm / 13.0 cm moguls!
        by = -0.34 if (k % 2 == 0) else 0.34
        add_box(
            stage,
            f"/World/Track/Mogul_{k}",
            (float(bx), by, ramp_h + 0.5 * bh),
            (0.36, 0.95, bh),
            (0.96, 0.65, 0.16),
        )
    x_rd = deck_start + deck_len - 0.02
    add_box(
        stage,
        "/World/Track/RampDn",
        (x_rd + 0.5 * ramp_len * math.cos(math.radians(ramp_deg)), 0.0, 0.5 * ramp_h - 0.04),
        (ramp_len, 4.2, 0.08),
        (0.62, 0.28, 0.85),
        pitch_deg=ramp_deg,
    )

    # Zone 7: High-Speed Agility Slalom Pylons (x in [80, 92])
    pylons = [
        ("Pylon_1", 83.0, -0.85, (0.98, 0.42, 0.12)),
        ("Pylon_2", 86.0, 1.15, (0.98, 0.72, 0.12)),
        ("Pylon_3", 89.0, 0.85, (0.98, 0.42, 0.12)),
    ]
    for name, px, py, col in pylons:
        add_box(stage, f"/World/Track/{name}", (px, py, 0.55), (0.65, 0.65, 1.10), col)

    # Zone 8: Triple Heavy Impulse Push Zone (red warning floor strips at push triggers)
    for k, px in enumerate((95.0, 99.0, 103.0)):
        add_box(stage, f"/World/Track/PushStrip_{k}", (px, 0.0, 0.003), (0.35, 3.8, 0.006), (0.98, 0.18, 0.28), collider=False)

    # Zone 9: Victory Precision Pad
    add_box(stage, "/World/Track/VictoryPad", (110.0, 0.0, 0.002), (3.8, 3.8, 0.004), (0.96, 0.88, 0.22), collider=False)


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

    # Crisp cinematic daylight studio lighting
    dome = UsdLux.DomeLight.Define(stage, "/World/DomeLight")
    dome.CreateIntensityAttr(820.0)
    sun = UsdLux.DistantLight.Define(stage, "/World/SunLight")
    sun.CreateIntensityAttr(2900.0)
    UsdGeom.Xformable(sun).AddRotateXYZOp().Set(Gf.Vec3f(-38.0, 22.0, 32.0))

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

    art = world.scene.add(SingleArticulation(prim_path=GO2_PRIM, name="go2_portfolio", position=np.array([-3.0, 0.0, 0.42])))
    world.reset()

    dof_names = list(art.dof_names)
    sq = get_physx_scene_query_interface()
    runner = PolicyRunner(
        mode="v3_highspec",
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
            state["cmd"][:] = 0.45 * state["cmd"] + 0.55 * state["want"]
            pos, quat = art.get_world_pose()
            R = quat_to_rot_matrix_np(quat)
            if float(-R[2, 2]) > -0.25 or float(pos[2]) < 0.08:
                state["falls"] += 1
                print(f"[PORTFOLIO] Fall #{state['falls']} at x={pos[0]:.2f} -> recovering", flush=True)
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

    world.add_physics_callback("portfolio_hardcore_gui", on_physics)
    world.play()
    put_robot(-3.0, 0.0, 0.42, 0.0)
    state["ready"] = True

    print(
        f"[PORTFOLIO] 115m Hardcore Showcase LIVE | policy={ARGS.policy_path} (96.02/100) | 1600x900 1.0x RT",
        flush=True,
    )
    print("[PORTFOLIO] Ready for screen recording! Close Isaac Sim window to exit.", flush=True)

    cam_eye = None
    cam_tgt = None
    lap = 1
    phase = "intro_stand"
    phase_t0 = world.current_time
    log_t = 0.0
    z1_braked = False
    z5_paused = False
    z5_pause_t0 = 0.0
    pushes_done = [False, False, False]
    frame_dt = (1.0 / 50.0) / max(0.25, ARGS.realtime)
    last_wall = time.perf_counter()

    def zone_label(x: float, ph: str) -> str:
        if ph == "intro_stand":
            return "Z1 Ready Stance"
        if ph.startswith("pivot") or ph == "align":
            return f"Z1 Fast Pivot ({ph})"
        if ph == "z1_brake":
            return "Z1 1.80->0.0 Emergency Brake!"
        if ph == "z5_summit_pause":
            return "Z5 72cm Stair Summit Hero Pause"
        if ph.startswith("finale"):
            return f"Z9 Omnidirectional Finale ({ph})"
        if x < 13.0:
            return "Z1 1.80 m/s Full-Speed Sprint!"
        if x < 26.0:
            return "Z2 Heavy 3D Rubble (5.5~13.5 cm)"
        if x < 40.0:
            return "Z3 Mega-Box Gauntlet (10->14->16->18 cm!)"
        if x < 52.0:
            return "Z4 High Pipe Hurdles (10->12->12 cm)"
        if x < 66.0:
            return "Z5 6-Step High Stairs (72 cm Peak)"
        if x < 80.0:
            return "Z6 14-deg Ramp + Mogul Bridge (8~13 cm)"
        if x < 92.0:
            return "Z7 High-Speed Slalom (1.20 m/s)"
        if x < 106.0:
            return "Z8 3x Heavy Impulse Push (±0.60 m/s!)"
        return "Z9 Omnidirectional Finale"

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

        look_dx = 1.40 if (79.5 <= x <= 92.5) else 1.65
        tgt_y = slalom_target_y(x + look_dx)
        look_err = angle_diff(math.atan2(tgt_y - y, look_dx), yaw)
        wz_track = float(np.clip(1.65 * look_err, -1.25, 1.25))

        if phase == "intro_stand":
            state["want"][:] = (0.0, 0.0, 0.0)
            if now - phase_t0 >= 1.5:
                phase = "pivot_L_140"
                phase_t0 = now
        elif phase == "pivot_L_140":
            state["want"][:] = (0.0, 0.0, 1.40)
            if now - phase_t0 >= 2.6:
                phase = "pivot_R_140"
                phase_t0 = now
        elif phase == "pivot_R_140":
            state["want"][:] = (0.0, 0.0, -1.40)
            if now - phase_t0 >= 2.6:
                phase = "align"
                phase_t0 = now
        elif phase == "align":
            err0 = angle_diff(0.0, yaw)
            state["want"][:] = (0.0, 0.0, float(np.clip(2.2 * err0, -1.2, 1.2)))
            if abs(err0) < 0.06 or now - phase_t0 >= 2.0:
                phase = "course"
                phase_t0 = now
        elif phase == "z1_brake":
            state["want"][:] = (0.0, 0.0, 0.0)
            if now - phase_t0 >= 1.5:
                phase = "course"
                phase_t0 = now
        elif phase == "z5_summit_pause":
            state["want"][:] = (0.0, 0.0, float(np.clip(-1.4 * yaw, -0.6, 0.6)))
            if now - z5_pause_t0 >= 1.2:
                phase = "course"
                phase_t0 = now
        elif phase == "course":
            if x < 11.8:
                if x < 0.5:
                    vx = 1.20
                elif x < 4.5:
                    vx = 1.60
                else:
                    vx = 1.80
            elif x < 12.6 and not z1_braked:
                z1_braked = True
                phase = "z1_brake"
                phase_t0 = now
                vx = 0.0
            elif x < 26.0:
                vx = 0.90
            elif x < 40.0:
                vx = 0.88 if x < 33.0 else 0.80  # crisp stride over 16cm & 18cm mega-boxes!
            elif x < 52.0:
                vx = 0.85
            elif x < 66.0:
                if (55.9 <= x <= 56.8) and not z5_paused:
                    z5_paused = True
                    z5_pause_t0 = now
                    phase = "z5_summit_pause"
                    vx = 0.0
                else:
                    vx = 0.78
            elif x < 80.0:
                vx = 0.85
            elif x < 92.0:
                vx = 1.20
            elif x < 108.5:
                vx = 1.30 if x < 97.5 else 1.70
                # 3 heavy verified ±0.60 m/s kicks!
                if x >= 95.0 and not pushes_done[0]:
                    pushes_done[0] = True
                    state["push_req"] = (0.0, 0.60, 0.0)
                    print(f"[PORTFOLIO] HEAVY PUSH #1 (+0.60 m/s lateral) at x={x:.2f}m!", flush=True)
                if x >= 99.0 and not pushes_done[1]:
                    pushes_done[1] = True
                    state["push_req"] = (0.0, -0.60, 0.0)
                    print(f"[PORTFOLIO] HEAVY PUSH #2 (-0.60 m/s lateral) at x={x:.2f}m!", flush=True)
                if x >= 103.0 and not pushes_done[2]:
                    pushes_done[2] = True
                    state["push_req"] = (-0.25, 0.55, 0.0)
                    print(f"[PORTFOLIO] HEAVY PUSH #3 (-0.25, +0.55 m/s diagonal) at x={x:.2f}m!", flush=True)
            else:
                vx = 0.0
                phase = "finale_brake"
                phase_t0 = now
            state["want"][:] = (vx, 0.0, wz_track)
        elif phase == "finale_brake":
            state["want"][:] = (0.0, 0.0, 0.0)
            if now - phase_t0 >= 1.6:
                phase = "finale_back"
                phase_t0 = now
        elif phase == "finale_back":
            state["want"][:] = (-0.35, 0.0, float(np.clip(-1.4 * yaw, -0.7, 0.7)))
            if now - phase_t0 >= 2.8:
                phase = "finale_lat_L"
                phase_t0 = now
        elif phase == "finale_lat_L":
            state["want"][:] = (0.0, 0.35, float(np.clip(-1.4 * yaw, -0.7, 0.7)))
            if now - phase_t0 >= 2.5:
                phase = "finale_lat_R"
                phase_t0 = now
        elif phase == "finale_lat_R":
            state["want"][:] = (0.0, -0.35, float(np.clip(-1.4 * yaw, -0.7, 0.7)))
            if now - phase_t0 >= 2.5:
                phase = "finale_victory_spin"
                phase_t0 = now
        elif phase == "finale_victory_spin":
            state["want"][:] = (0.0, 0.0, 1.40)
            if now - phase_t0 >= 4.5:
                lap += 1
                print(f"\n[PORTFOLIO] === Lap {lap} starting (total falls: {state['falls']}) ===", flush=True)
                state["reset_req"] = (-3.0, 0.0, 0.42, 0.0)
                cam_eye = None
                cam_tgt = None
                z1_braked = False
                z5_paused = False
                pushes_done = [False, False, False]
                phase = "intro_stand"
                phase_t0 = now

        # Cinematic 3rd-person camera framing adapted per showcase zone
        if phase in ("intro_stand", "align", "finale_victory_spin") or phase.startswith("pivot"):
            des_eye = np.array([x - 1.80, y - 1.55, z + 0.78], dtype=np.float32)
            des_tgt = np.array([x, y, z - 0.03], dtype=np.float32)
        elif 26.0 <= x <= 52.0:
            # Lower dramatic hero quarter-angle to highlight 16/18 cm vertical wall & 12 cm hurdle leg lift!
            des_eye = np.array([x - 2.05, y - 1.65, max(0.68, z + 0.52)], dtype=np.float32)
            des_tgt = np.array([x + 0.70, y, max(0.24, z - 0.02)], dtype=np.float32)
        elif 52.0 <= x <= 80.0:
            # Elevated scenic side-quarter angle for the 72 cm staircase & 14-deg mogul bridge
            des_eye = np.array([x - 2.40, y - 1.95, max(0.95, z + 0.88)], dtype=np.float32)
            des_tgt = np.array([x + 0.80, y, max(0.28, z - 0.02)], dtype=np.float32)
        else:
            # Dynamic chase cam for 1.80 m/s sprint, rubble, slalom & heavy push survival
            des_eye = np.array([x - 2.35, y - 1.35, max(0.85, z + 0.85)], dtype=np.float32)
            des_tgt = np.array([x + 0.95, y, max(0.22, z - 0.04)], dtype=np.float32)

        if cam_eye is None:
            cam_eye, cam_tgt = des_eye.copy(), des_tgt.copy()
        else:
            cam_eye = cam_eye + 0.08 * (des_eye - cam_eye)
            cam_tgt = cam_tgt + 0.12 * (des_tgt - cam_tgt)
        set_camera_view(eye=cam_eye.tolist(), target=cam_tgt.tolist(), camera_prim_path="/OmniverseKit_Persp")

        if now - log_t >= 2.0:
            print(
                f"[PORTFOLIO Lap {lap}] t={now:5.1f}s | {zone_label(x, phase):42s} | "
                f"pos=({x:6.2f},{y:+5.2f},{z:4.2f}) | vx={float(v_b[0]):+5.2f} vy={float(v_b[1]):+5.2f} | "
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
