"""Run URDF-imported Unitree Go2 with the 2026 pretrained rough-terrain RL policy
inside the full-hospital NVIDIA Flow fire & collapse disaster scene.

- Robot: Unitree Go2 imported from go2_description.urdf -> go2_from_urdf.usd
- RL Policy: cagataydev/strands-isaaclab-go2-rough-policy (2026-09-29, Isaac Lab
  Isaac-Velocity-Rough-Unitree-Go2, 97.9% success rate, 235-dim obs w/ 187-ray height_scan)
- Scene: Full 75m x 42m hospital_fire_disaster.usd (42 NVIDIA Flow fires, 73 rooms w/ obstacles)

Usage:
  ~/isaacsim/python.sh ~/ares/isaacpjt/scripts/run_go2_hospital_disaster.py
"""

import math
import os
import time
from pathlib import Path

from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": False})

import carb.settings
import numpy as np
import omni.physx
import omni.timeline
import omni.usd
import torch
from isaacsim.core.api import World
from isaacsim.core.prims import SingleArticulation
from isaacsim.core.utils.extensions import enable_extension
from isaacsim.core.utils.rotations import quat_to_rot_matrix
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.core.utils.types import ArticulationAction
from isaacsim.core.utils.viewports import set_camera_view
from pxr import UsdGeom, UsdLux, UsdPhysics

ISAACPJT_DIR = Path(__file__).resolve().parent.parent
HOSPITAL_USD = str(ISAACPJT_DIR / "scenes" / "hospital_fire_disaster.usd")
GO2_URDF_USD = str(ISAACPJT_DIR / "assets" / "go2" / "go2_from_urdf.usd")
POLICY_PATH = ISAACPJT_DIR / "policies" / "go2" / "rough_2026" / "policy.pt"
SNAP_PATH = os.environ.get("GO2_HOSPITAL_SNAP", "")

# Isaac Lab standard Go2 joint order (breadth-first)
POLICY_JOINT_ORDER = [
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
]

DEFAULT_POS_BY_NAME = {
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

ACTION_SCALE = 0.25
SPAWN_POS = np.array([2.4, 1.8, 0.44], dtype=np.float32)
# Facing toward the burning lobby & central corridor (-X, +Y direction, ~148 deg)
SPAWN_YAW = math.radians(148.0)
SPAWN_QUAT = np.array([math.cos(SPAWN_YAW * 0.5), 0.0, 0.0, math.sin(SPAWN_YAW * 0.5)], dtype=np.float32)

# Patrol waypoints: Burning Lobby -> Reception Passage -> Central Corridor -> Exam Rooms & back
WAYPOINTS = [
    np.array([1.2, 2.8], dtype=np.float32),
    np.array([-2.8, 4.6], dtype=np.float32),
    np.array([-8.5, 5.0], dtype=np.float32),
    np.array([-15.0, 5.0], dtype=np.float32),
    np.array([-22.0, 5.1], dtype=np.float32),
    np.array([-15.0, 5.0], dtype=np.float32),
    np.array([-5.0, 4.8], dtype=np.float32),
    np.array([2.5, 2.2], dtype=np.float32),
]

GX = np.linspace(-0.8, 0.8, 17, dtype=np.float32)
GY = np.linspace(-0.5, 0.5, 11, dtype=np.float32)


def apply_rtx_disaster_settings():
    settings = carb.settings.get_settings()
    settings.set("/rtx/flow/enabled", True)
    settings.set("/rtx/flow/pathTracingEnabled", True)
    settings.set("/rtx/flow/rayTracedReflectionsEnabled", True)
    settings.set("/rtx/flow/rayTracedTranslucencyEnabled", True)
    settings.set("/rtx/flow/rayTracedShadowsEnabled", True)
    settings.set("/rtx/flow/maxBlocks", 8192)

    settings.set("/rtx/fog/enabled", True)
    settings.set("/rtx/fog/fogZup/enabled", True)
    settings.set_float_array("/rtx/fog/fogColor", [0.070, 0.045, 0.032])
    settings.set("/rtx/fog/fogColorIntensity", 1.25)
    settings.set("/rtx/fog/fogStartDist", 1.8)
    settings.set("/rtx/fog/fogEndDist", 16.5)
    settings.set("/rtx/fog/fogDistanceDensity", 0.78)
    settings.set("/rtx/fog/fogStartHeight", 3.4)
    settings.set("/rtx/fog/fogHeightDensity", 0.35)
    settings.set("/rtx/fog/fogHeightFalloff", 0.40)


def raycast_height_scan(scene_query, pos: np.ndarray, yaw: float) -> np.ndarray:
    """17x11 (187-ray) PhysX downward height scan starting below low overhead slabs (pos.z + 0.24m)."""
    cy, sy = math.cos(yaw), math.sin(yaw)
    scan = np.empty(11 * 17, dtype=np.float32)
    idx = 0
    ray_dir = (0.0, 0.0, -1.0)
    # Start just above Go2's back so overhead collapsed beams (~0.75m+) don't occlude floor scan!
    start_z = float(pos[2]) + 0.24

    for dy in GY:
        for dx in GX:
            wx = float(pos[0]) + cy * float(dx) - sy * float(dy)
            wy = float(pos[1]) + sy * float(dx) + cy * float(dy)
            z_cur = start_z
            hit_z = 0.0
            for _ in range(3):
                hit = scene_query.raycast_closest((wx, wy, z_cur), ray_dir, 2.5)
                if not hit["hit"]:
                    hit_z = 0.0
                    break
                col_path = hit.get("collision", "")
                if "/World/Go2" in col_path:
                    z_cur = float(hit["position"][2]) - 0.02
                    continue
                hit_z = float(hit["position"][2])
                break
            scan[idx] = float(np.clip(float(pos[2]) - hit_z - 0.5, -1.0, 1.0))
            idx += 1
    return scan


def compute_obstacle_avoid_command(
    scene_query,
    pos: np.ndarray,
    yaw: float,
    goal_xy: np.ndarray,
    height_scan: np.ndarray,
    proj_gravity: np.ndarray,
    prev_vx: float,
) -> np.ndarray:
    """Waypoint tracking + horizontal front RayCast obstacle avoidance + terrain-adaptive speed."""
    to_goal = goal_xy - pos[:2]
    if float(np.linalg.norm(to_goal)) < 1e-3:
        return np.zeros(3, dtype=np.float32)

    target_yaw = math.atan2(float(to_goal[1]), float(to_goal[0]))
    yaw_err = math.atan2(math.sin(target_yaw - yaw), math.cos(target_yaw - yaw))

    # Horizontal 5-ray fan ahead of Go2 to steer around overturned beds, carts, and low walls
    ray_origin = (float(pos[0]), float(pos[1]), float(pos[2]) + 0.04)
    angles = [-0.65, -0.30, 0.0, 0.30, 0.65]
    dists = []
    for a in angles:
        ang = yaw + a
        d_vec = (math.cos(ang), math.sin(ang), 0.0)
        hit = scene_query.raycast_closest(ray_origin, d_vec, 2.2)
        if hit["hit"] and "/World/Go2" not in hit.get("collision", ""):
            dists.append(float(hit["distance"]))
        else:
            dists.append(2.2)

    left_clear = 0.5 * (dists[3] + dists[4])
    right_clear = 0.5 * (dists[0] + dists[1])
    center_clear = dists[2]

    avoid_wz = 0.0
    if center_clear < 1.25 or min(dists[1], dists[3]) < 0.95:
        avoid_wz = 1.05 if left_clear >= right_clear else -1.05

    wz = float(np.clip(1.15 * yaw_err + avoid_wz, -0.95, 0.95))

    # Terrain difficulty from front half of height_scan
    front_grid = height_scan.reshape(11, 17)[:, 9:]
    front_std = float(np.std(front_grid))
    tilt = float(np.linalg.norm(proj_gravity[:2]))
    difficulty = float(np.clip(front_std * 5.0 + tilt * 1.1, 0.0, 1.0))

    target_vx = (0.95 - 0.45 * difficulty) - 0.20 * abs(yaw_err)
    if center_clear < 0.65:
        target_vx = 0.25
    target_vx = float(np.clip(target_vx, 0.25, 1.05))
    vx = 0.85 * prev_vx + 0.15 * target_vx
    return np.array([vx, 0.0, wz], dtype=np.float32)


def main():
    # 1. Enable NVIDIA Flow & RTX disaster settings BEFORE loading stage
    enable_extension("omni.flowusd")
    simulation_app.update()
    apply_rtx_disaster_settings()

    # 2. Load the full-hospital mega-fire disaster stage
    ctx = omni.usd.get_context()
    ctx.open_stage(HOSPITAL_USD)
    for _ in range(5):
        simulation_app.update()
    apply_rtx_disaster_settings()

    stage = ctx.get_stage()

    # Dim original bright lights inside /World/Hospital & clear any debris overlapping Go2 spawn pad / camera view
    if stage:
        xf_cache = UsdGeom.XformCache()
        to_remove = []
        for prim in stage.Traverse():
            pstr = str(prim.GetPath())
            if pstr.startswith("/World/Hospital/"):
                if prim.IsA(UsdLux.LightAPI) or "Light" in prim.GetTypeName():
                    inten = prim.GetAttribute("inputs:intensity") or prim.GetAttribute("intensity")
                    if inten and inten.IsValid():
                        val = inten.Get()
                        if isinstance(val, (int, float)) and val > 25.0:
                            inten.Set(float(val) * 0.06)
            elif pstr.startswith("/World/Disaster/OverturnedProps/") or pstr.startswith("/World/Disaster/Collapse/"):
                if prim.GetParent().GetName() in ("OverturnedProps", "Collapse"):
                    t = xf_cache.GetLocalToWorldTransform(prim).ExtractTranslation()
                    d_spawn = math.hypot(float(t[0]) - float(SPAWN_POS[0]), float(t[1]) - float(SPAWN_POS[1]))
                    d_cam = math.hypot(float(t[0]) - 4.8, float(t[1]) - 0.9)
                    if d_spawn < 1.55 or d_cam < 1.35:
                        to_remove.append(prim.GetPath())
        for rp in to_remove:
            stage.RemovePrim(rp)

    # 3. Create World on the loaded hospital stage (200Hz physics, 50Hz rendering -> decimation=4)
    world = World(stage_units_in_meters=1.0, physics_dt=1.0 / 200.0, rendering_dt=1.0 / 50.0)

    # 4. Spawn URDF-imported Unitree Go2 and switch URDF angular drives to "force" mode!
    add_reference_to_stage(GO2_URDF_USD, "/World/Go2")
    if stage:
        for prim in stage.Traverse():
            if "/World/Go2" in str(prim.GetPath()) and prim.IsA(UsdPhysics.RevoluteJoint):
                drv = UsdPhysics.DriveAPI.Get(prim, "angular")
                if drv:
                    drv.CreateTypeAttr("force")
    robot = SingleArticulation(
        prim_path="/World/Go2",
        name="go2",
        position=SPAWN_POS,
        orientation=SPAWN_QUAT,
    )
    world.scene.add(robot)
    world.reset()

    # Map robot DOF names explicitly to Isaac Lab policy joint order!
    dof_names = list(robot.dof_names)
    print("URDF Go2 DOF order:", dof_names, flush=True)
    sim_to_pol = np.array([dof_names.index(n) for n in POLICY_JOINT_ORDER], dtype=np.int64)
    pol_to_sim = np.array([POLICY_JOINT_ORDER.index(n) for n in dof_names], dtype=np.int64)

    default_pos_pol = np.array([DEFAULT_POS_BY_NAME[n] for n in POLICY_JOINT_ORDER], dtype=np.float32)
    default_pos_sim = default_pos_pol[pol_to_sim]
    kps = np.full(12, 25.0, dtype=np.float32)
    kds = np.full(12, 0.5, dtype=np.float32)

    # 5. Load 2026 pretrained rough-terrain RL policy
    policy = torch.jit.load(str(POLICY_PATH), map_location="cpu")
    policy.eval()
    print("Loaded 2026 Go2 rough-terrain RL policy:", POLICY_PATH, flush=True)

    scene_query = omni.physx.get_physx_scene_query_interface()

    # Collect flickering fire & emergency lights
    fire_lights = []
    emergency_lights = []
    if stage:
        lights_root = stage.GetPrimAtPath("/World/Disaster/Lights")
        if lights_root and lights_root.IsValid():
            for idx, child in enumerate(lights_root.GetChildren()):
                light = UsdLux.SphereLight(child)
                inten_attr = light.GetIntensityAttr()
                if not inten_attr or not inten_attr.IsValid():
                    continue
                base_val = float(inten_attr.Get() or 36000.0)
                if child.GetName().startswith("FireLight_"):
                    fire_lights.append((inten_attr, base_val, idx * 1.37))
                elif child.GetName().startswith("EmergencyRed_"):
                    emergency_lights.append((inten_attr, base_val, idx * 0.9))

    # Position initial camera in clear lobby vantage behind Go2 looking straight down the burning corridor!
    set_camera_view(
        eye=np.array([4.8, 0.9, 1.40]),
        target=np.array([0.8, 2.7, 0.45]),
    )

    goal_idx = 0
    last_action_pol = np.zeros(12, dtype=np.float32)
    base_command = np.array([0.65, 0.0, 0.0], dtype=np.float32)
    physics_step = 0
    decimation = 4
    first_step = True
    reset_needed = False
    t0 = time.monotonic()

    def reset_robot_state():
        nonlocal goal_idx, last_action_pol, base_command, physics_step
        ctrl = robot.get_articulation_controller()
        ctrl.set_gains(kps=kps, kds=kds)
        ctrl.set_max_efforts(np.full(12, 35.0, dtype=np.float32))
        robot.set_world_pose(position=SPAWN_POS, orientation=SPAWN_QUAT)
        robot.set_linear_velocity(np.zeros(3, dtype=np.float32))
        robot.set_angular_velocity(np.zeros(3, dtype=np.float32))
        robot.set_joint_positions(default_pos_sim)
        robot.set_joint_velocities(np.zeros(12, dtype=np.float32))
        goal_idx = 0
        last_action_pol = np.zeros(12, dtype=np.float32)
        base_command = np.array([0.65, 0.0, 0.0], dtype=np.float32)
        physics_step = 0

    def on_physics_step(step_size: float):
        nonlocal first_step, physics_step, goal_idx, last_action_pol, base_command

        if first_step:
            reset_robot_state()
            first_step = False

        if physics_step % decimation == 0:
            pos, quat = robot.get_world_pose()
            R_wb = quat_to_rot_matrix(quat)
            R_bw = R_wb.T

            lin_vel_b = (R_bw @ robot.get_linear_velocity()).astype(np.float32)
            ang_vel_b = (R_bw @ robot.get_angular_velocity()).astype(np.float32)
            proj_gravity = (R_bw @ np.array([0.0, 0.0, -1.0], dtype=np.float32)).astype(np.float32)
            yaw = math.atan2(float(R_wb[1, 0]), float(R_wb[0, 0]))

            # Auto-recover if tipped over severely on steep debris
            if float(proj_gravity[2]) > -0.25 or float(pos[2]) < 0.05:
                reset_robot_state()
                return

            height_scan = raycast_height_scan(scene_query, pos, yaw)

            goal_xy = WAYPOINTS[goal_idx]
            if float(np.linalg.norm(goal_xy - pos[:2])) < 0.85:
                goal_idx = (goal_idx + 1) % len(WAYPOINTS)
                goal_xy = WAYPOINTS[goal_idx]

            base_command = compute_obstacle_avoid_command(
                scene_query, pos, yaw, goal_xy, height_scan, proj_gravity, float(base_command[0])
            )

            q_sim = robot.get_joint_positions().astype(np.float32)
            qd_sim = robot.get_joint_velocities().astype(np.float32)
            q_pol = q_sim[sim_to_pol]
            qd_pol = qd_sim[sim_to_pol]

            obs = np.concatenate(
                [
                    lin_vel_b,
                    ang_vel_b,
                    proj_gravity,
                    base_command,
                    q_pol - default_pos_pol,
                    qd_pol,
                    last_action_pol,
                    height_scan,
                ]
            ).astype(np.float32)

            with torch.no_grad():
                action_pol = policy(torch.from_numpy(obs).unsqueeze(0)).squeeze(0).numpy().astype(np.float32)
            action_pol = np.clip(action_pol, -10.0, 10.0)
            last_action_pol = action_pol

            target_pol = default_pos_pol + ACTION_SCALE * action_pol
            target_sim = target_pol[pol_to_sim]
            robot.apply_action(ArticulationAction(joint_positions=target_sim))

        physics_step += 1

    world.add_physics_callback("go2_hospital_rl", on_physics_step)
    world.play()

    render_frame = 0
    captured = False

    while simulation_app.is_running():
        world.step(render=True)
        render_frame += 1

        if world.is_stopped():
            reset_needed = True
        elif world.is_playing():
            if reset_needed:
                world.reset()
                first_step = True
                reset_needed = False

        # Live firelight flicker & emergency red beacon pulse
        if render_frame % 3 == 0:
            t = time.monotonic() - t0
            for attr, base, phase in fire_lights:
                flicker = 1.0 + 0.22 * math.sin(7.0 * t + phase) + 0.12 * math.sin(14.3 * t + phase * 1.9)
                attr.Set(base * flicker)
            for attr, base, phase in emergency_lights:
                pulse = 0.20 + 0.80 * (0.5 + 0.5 * math.sin(4.0 * t + phase))
                attr.Set(base * pulse)

        if render_frame % 100 == 0:
            p, _ = robot.get_world_pose()
            print(
                f"[Go2] frame={render_frame} pos=({p[0]:.2f}, {p[1]:.2f}, {p[2]:.2f}) "
                f"cmd=({base_command[0]:.2f}, {base_command[2]:.2f}) wp={goal_idx}",
                flush=True,
            )

        if SNAP_PATH and not captured and render_frame == 120:
            try:
                from omni.kit.viewport.utility import capture_viewport_to_file, get_active_viewport

                vp = get_active_viewport()
                if vp is not None:
                    capture_viewport_to_file(vp, SNAP_PATH)
                    print(f"[SNAPSHOT] Captured Go2 hospital view to {SNAP_PATH}", flush=True)
            except Exception as exc:
                print(f"[SNAPSHOT] Failed: {exc}", flush=True)
            captured = True

    simulation_app.close()


if __name__ == "__main__":
    main()
