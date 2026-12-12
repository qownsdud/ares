"""Interactive Isaac Sim 5.1 GUI Visual Demo for PoC-02 Dual-Policy 4-Mode Locomotion.

Demonstrates live in real-time (1.0x) with a 3rd-person chase camera:
  1. FLAT_NORMAL  (x in [-18, -11] m) : Policy_Flat  @ vx = 0.80 m/s
  2. FLAT_SPRINT  (x in [-11,  +1] m) : Policy_Flat  @ vx = 2.20 m/s
  3. ROUGH_FAST   (x in [ +1,  +9] m) : Policy_Rough @ vx = 1.40 m/s (with 5-step action cross-fade into 3D rubble)
  4. ROUGH_NORMAL (x in [ +9, +15] m) : Policy_Rough @ vx = 0.60 m/s

Close the Isaac Sim window (or Ctrl-C) to exit.
"""

from __future__ import annotations

import math
import sys
import time
from pathlib import Path

POC_DIR = Path(__file__).resolve().parent
REPO_DIR = POC_DIR.parent
sys.path.insert(0, str(POC_DIR))
sys.path.insert(0, str(REPO_DIR / "isaacpjt" / "scripts"))

from isaacsim import SimulationApp  # noqa: E402

simulation_app = SimulationApp({"headless": False, "width": 1280, "height": 720})

import numpy as np  # noqa: E402
import omni.physx  # noqa: E402
import omni.usd  # noqa: E402
import torch  # noqa: E402
from isaacsim.core.api import World  # noqa: E402
from isaacsim.core.prims import SingleArticulation  # noqa: E402
from isaacsim.core.utils.rotations import quat_to_rot_matrix  # noqa: E402
from isaacsim.core.utils.stage import add_reference_to_stage  # noqa: E402
from isaacsim.core.utils.viewports import set_camera_view  # noqa: E402
from pxr import Gf, UsdGeom, UsdLux, UsdPhysics  # noqa: E402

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


def raycast_height_scan(sq, pos, yaw, own_prim: str) -> np.ndarray:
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
                hit = sq.raycast_closest((wx, wy, z_cur), (0.0, 0.0, -1.0), 2.5)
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


def main():
    torch.set_num_threads(2)
    ctx = omni.usd.get_context()
    ctx.new_stage()
    stage = ctx.get_stage()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)

    # Bright daylight lighting
    dome = UsdLux.DomeLight.Define(stage, "/World/DomeLight")
    dome.CreateIntensityAttr(900.0)
    sun = UsdLux.DistantLight.Define(stage, "/World/SunLight")
    sun.CreateIntensityAttr(2200.0)
    sun.AddRotateXYZOp().Set(Gf.Vec3f(45.0, -30.0, 0.0))

    # Physics ground collider (200m x 200m) + visible dark-slate floor
    hospital_patch.add_continuous_ground_collider(stage, floor_z=0.0, static_friction=0.90, dynamic_friction=0.85)
    vis_floor = UsdGeom.Cube.Define(stage, "/World/VisualFloor")
    vis_floor.CreateSizeAttr(1.0)
    vis_floor.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, -0.02))
    vis_floor.AddScaleOp().Set(Gf.Vec3f(80.0, 30.0, 0.04))
    vis_floor.CreateDisplayColorAttr([(0.22, 0.25, 0.28)])

    # Zone strips (visual only, no collision) so user clearly sees mode boundaries
    zone_strips = [
        ("StartLine", -18.0, (0.2, 0.8, 0.3)),
        ("SprintLine", -11.0, (0.1, 0.7, 1.0)),
        ("RoughFastLine", 1.5, (1.0, 0.55, 0.1)),
        ("RoughNormLine", 9.0, (0.95, 0.25, 0.25)),
        ("FinishLine", 15.5, (0.9, 0.9, 0.2)),
    ]
    for name, zx, rgb in zone_strips:
        st = UsdGeom.Cube.Define(stage, f"/World/Marker_{name}")
        st.CreateSizeAttr(1.0)
        st.AddTranslateOp().Set(Gf.Vec3d(zx, 0.0, 0.002))
        st.AddScaleOp().Set(Gf.Vec3f(0.15, 3.6, 0.004))
        st.CreateDisplayColorAttr([rgb])

    # Colored 3D rubble field (x in [2.0, 15.0], y in [-1.5, 1.5], heights 4.5~10.5 cm)
    rng = np.random.default_rng(2026)
    UsdGeom.Xform.Define(stage, "/World/RubbleZone")
    idx = 0
    for rx in np.arange(2.0, 15.0, 0.36):
        for ry in np.arange(-1.45, 1.46, 0.36):
            if rng.random() < 0.72:
                h = float(rng.uniform(0.045, 0.105))
                sx = float(rng.uniform(0.28, 0.40))
                sy = float(rng.uniform(0.28, 0.40))
                c = UsdGeom.Cube.Define(stage, f"/World/RubbleZone/b_{idx}")
                c.CreateSizeAttr(1.0)
                c.AddTranslateOp().Set(Gf.Vec3d(float(rx), float(ry), 0.5 * h))
                c.AddScaleOp().Set(Gf.Vec3f(sx, sy, h))
                shade = 0.42 + 0.25 * (h / 0.105)
                c.CreateDisplayColorAttr([(shade, shade * 0.78, shade * 0.60)])
                UsdPhysics.CollisionAPI.Apply(c.GetPrim())
                idx += 1

    world = World(stage_units_in_meters=1.0, physics_dt=1.0 / 200.0, rendering_dt=1.0 / 50.0)
    go2_usd = (
        "https://omniverse-content-production.s3-us-west-2.amazonaws.com/"
        "Assets/Isaac/6.1/Isaac/IsaacLab/Robots/Unitree/Go2/go2.usd"
    )
    prim_p = "/World/Go2_Demo"
    add_reference_to_stage(go2_usd, prim_p)
    art = SingleArticulation(
        prim_path=prim_p, name="go2_demo",
        position=np.array([-18.0, 0.0, 0.42], dtype=np.float32),
        orientation=np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float32),
    )
    world.scene.add(art)

    for prim in stage.Traverse():
        if prim.IsA(UsdPhysics.RevoluteJoint) and is_own_body(str(prim.GetPath()), prim_p):
            drv = UsdPhysics.DriveAPI.Get(prim, "angular")
            if drv:
                drv.CreateTypeAttr("force")
    friction_utils.apply_train_friction(stage, prim_p, static=0.85, dynamic=0.65, foot_only=True)
    match_items = physx_match.parse_items("ext_forces,damping,depenetration,solver")
    physx_match.apply_scene(stage, world.get_physics_context().prim_path, match_items)
    physx_match.apply_robot(stage, prim_p, match_items)

    world.reset()
    dofs = list(art.dof_names)
    sim_to_pol = np.array([dofs.index(n) for n in POLICY_JOINT_ORDER], dtype=np.int64)
    pol_to_sim = np.array([POLICY_JOINT_ORDER.index(n) for n in dofs], dtype=np.int64)
    default_pol = np.array([DEFAULT_POS_BY_NAME[n] for n in POLICY_JOINT_ORDER], dtype=np.float32)
    default_sim = default_pol[pol_to_sim]
    effort_sim = np.array(per_joint(TRAIN_EFFORT_LIMIT, dofs), dtype=np.float32)
    sat_sim = np.array(per_joint(TRAIN_SATURATION_EFFORT, dofs), dtype=np.float64)
    vlim_sim = np.array(per_joint(TRAIN_VELOCITY_LIMIT, dofs), dtype=np.float64)
    target_sim = default_sim.copy()
    last_action = np.zeros(12, dtype=np.float32)
    first_flag = {"first": True}

    def reset_to_start():
        art.set_world_pose(
            position=np.array([-18.0, 0.0, 0.42], dtype=np.float32),
            orientation=np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float32),
        )
        art.set_linear_velocity(np.zeros(3, dtype=np.float32))
        art.set_angular_velocity(np.zeros(3, dtype=np.float32))
        art.set_joint_positions(default_sim)
        art.set_joint_velocities(np.zeros(12, dtype=np.float32))
        last_action.fill(0.0)
        target_sim[:] = default_sim

    def on_phys(_dt):
        if not world.is_playing():
            first_flag["first"] = True
            return
        q = art.get_joint_positions()
        qd = art.get_joint_velocities()
        if q is None or qd is None:
            first_flag["first"] = True
            return
        if first_flag["first"]:
            ctrl = art.get_articulation_controller()
            ctrl.set_gains(kps=np.zeros(12, dtype=np.float32), kds=np.zeros(12, dtype=np.float32))
            ctrl.set_max_efforts(effort_sim)
            reset_to_start()
            first_flag["first"] = False
            q = default_sim
            qd = np.zeros(12, dtype=np.float32)
        tau = dc_motor_effort(target_sim, q, qd, TRAIN_STIFFNESS, TRAIN_DAMPING, sat_sim, vlim_sim, effort_sim)
        art.set_joint_efforts(tau.astype(np.float32))

    world.add_physics_callback("dcmotor", on_phys)

    # Dedicated FollowCam prim so viewport smoothly tracks Go2 across all 34 m (switch to Perspective to orbit freely)
    from omni.kit.viewport.utility import get_active_viewport
    follow_cam_path = "/World/FollowCam"
    fcam = UsdGeom.Camera.Define(stage, follow_cam_path)
    fcam.CreateFocalLengthAttr(18.0)
    fcam.CreateClippingRangeAttr(Gf.Vec2f(0.1, 300.0))
    fcam_op = UsdGeom.Xformable(fcam).AddTransformOp()

    def update_follow_cam(tx: float, ty: float):
        eye = np.array([tx - 2.9, ty - 2.6, 1.45], dtype=np.float64)
        tgt = np.array([tx + 0.8, ty, 0.32], dtype=np.float64)
        fwd = tgt - eye
        fwd /= np.linalg.norm(fwd)
        right = np.cross(fwd, np.array([0.0, 0.0, 1.0]))
        right /= np.linalg.norm(right)
        up = np.cross(right, fwd)
        # USD Camera looks along -Z
        m = Gf.Matrix4d(
            right[0], right[1], right[2], 0.0,
            up[0], up[1], up[2], 0.0,
            -fwd[0], -fwd[1], -fwd[2], 0.0,
            eye[0], eye[1], eye[2], 1.0,
        )
        fcam_op.Set(m)

    update_follow_cam(-18.0, 0.0)
    vp = get_active_viewport()
    if vp is not None:
        vp.set_active_camera(follow_cam_path)

    pol_unified = torch.jit.load(str(POC_DIR / "policies" / "policy_rough_fast.pt"), map_location="cpu").eval()
    sq = omni.physx.get_physx_scene_query_interface()

    step = 0
    cam_x_smooth = -18.0
    was_stopped = False
    print("[GUI Demo] Live 4-Mode Demo running with policy_rough_fast.pt + FollowCam!", flush=True)

    while simulation_app.is_running():
        t0 = time.perf_counter()
        if world.is_stopped():
            was_stopped = True
            first_flag["first"] = True
            step = 0
            simulation_app.update()
            continue

        if was_stopped and world.is_playing():
            # Rebuild PhysX Articulation SimulationView destroyed by GUI Stop button!
            world.reset()
            first_flag["first"] = True
            was_stopped = False
            cam_x_smooth = -18.0
            step = 0
            print("[GUI Demo] Recovered cleanly from GUI STOP -> PLAY!", flush=True)

        world.step(render=True)
        if not world.is_playing():
            continue
        lv = art.get_linear_velocity()
        if lv is None:
            world.reset()
            first_flag["first"] = True
            continue
        pos, quat = art.get_world_pose()
        R = quat_to_rot_matrix(quat)
        lin_b = R.T @ lv
        ang_b = R.T @ art.get_angular_velocity()
        grav_b = R.T @ np.array([0.0, 0.0, -1.0], dtype=np.float32)
        yaw = math.atan2(float(R[1, 0]), float(R[0, 0]))
        rx, ry, rz = float(pos[0]), float(pos[1]), float(pos[2])

        if rx >= 15.5 or (step > 35 and (float(grav_b[2]) > -0.45 or rz < 0.16)):
            reset_to_start()
            cam_x_smooth = -18.0
            step = 0
            continue

        cam_x_smooth = 0.85 * cam_x_smooth + 0.15 * rx
        update_follow_cam(cam_x_smooth, 0.0)

        # 0.4s upright settle at start of each lap, then 4 modes
        if step < 20:
            mode_name, vx_cmd = "SETTLE", 0.0
        elif rx < -11.0:
            mode_name, vx_cmd = "FLAT_NORMAL", 0.80
        elif rx < 1.2:
            mode_name, vx_cmd = "FLAT_SPRINT", 2.20
        elif rx < 9.0:
            mode_name, vx_cmd = "ROUGH_FAST", 1.40
        else:
            mode_name, vx_cmd = "ROUGH_NORMAL", 0.60

        wz_cmd = float(np.clip(-1.2 * yaw - 0.55 * ry, -0.7, 0.7))
        cmd = np.array([vx_cmd, 0.0, wz_cmd], dtype=np.float32)
        qp = art.get_joint_positions()[sim_to_pol] - default_pol
        qdp = art.get_joint_velocities()[sim_to_pol]
        hs = raycast_height_scan(sq, pos, yaw, prim_p)
        obs235 = np.concatenate([lin_b, ang_b, grav_b, cmd, qp, qdp, last_action, hs])[None, :].astype(np.float32)

        with torch.no_grad():
            act = pol_unified(torch.from_numpy(obs235)).numpy()[0]

        last_action[:] = np.clip(act.astype(np.float32), -10.0, 10.0)
        target_sim[:] = (default_pol + ACTION_SCALE * last_action)[pol_to_sim]

        if step % 25 == 0:
            vx_actual = float(art.get_linear_velocity()[0])
            print(
                f"[GUI Demo] x={rx:6.2f}m | mode={mode_name:12s} | cmd_vx={vx_cmd:.2f} -> actual_vx={vx_actual:.2f} m/s | z={rz:.3f}m",
                flush=True,
            )
        step += 1

        # Pace to ~1.0x real-time (20 ms per step)
        dt_sleep = 0.02 - (time.perf_counter() - t0)
        if dt_sleep > 0.0:
            time.sleep(dt_sleep)

    simulation_app.close()


if __name__ == "__main__":
    main()
