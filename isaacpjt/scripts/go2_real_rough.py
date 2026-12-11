"""Unitree Go2 실제 3D 험지(요철 지형 + 계단 + 경사 + 장애물) 강화학습 보행 데모 (Isaac Sim 5.1.0).

사용 정책: Isaac Lab Rough-Terrain Policy (235-dim: 48 proprio + 187 height_scan)
실행:
  isaac_python ~/ares/isaacpjt/scripts/go2_real_rough.py
"""

import argparse
import math
from pathlib import Path

parser = argparse.ArgumentParser()
parser.add_argument("--headless", action="store_true", help="Run without GUI")
parser.add_argument("--test", action="store_true", help="Run 16s test and exit")
args, _ = parser.parse_known_args()

from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": args.headless})

import numpy as np
import torch
from isaacsim.core.api import World
from isaacsim.core.api.objects import FixedCuboid
from isaacsim.core.prims import SingleArticulation
from isaacsim.core.utils.rotations import quat_to_rot_matrix
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.core.utils.types import ArticulationAction
from isaacsim.storage.native import get_assets_root_path
from pxr import Gf, UsdGeom, UsdLux, UsdPhysics

ISAACPJT_DIR = Path(__file__).resolve().parent.parent
POLICY_PATH = ISAACPJT_DIR / "policies" / "go2" / "rough" / "policy.pt"

# Isaac Lab Go2 default joint angles by name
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

# Precompute deterministic random noise grid for rocky bumps
RNG = np.random.default_rng(42)
NOISE_GRID = RNG.uniform(-0.075, 0.075, size=(160, 80))

WAYPOINTS = [
    np.array([3.5, 0.35], dtype=np.float32),
    np.array([7.0, -0.35], dtype=np.float32),
    np.array([11.2, 0.0], dtype=np.float32),
]


def terrain_height(x: float, y: float) -> float:
    """연속적인 고저차가 큰 3D 험지 높이 함수 (평지 스폰 -> 큰 암반/요철 -> 높은 계단 -> 가파른 경사+요철)."""
    if x < 0.9:
        return 0.0

    # Smooth fade-in from 0.9 to 1.5
    fade = min(1.0, max(0.0, (x - 0.9) / 0.6))

    # Strong rocky undulation + discrete grid noise
    ix = int(np.clip((x + 2.0) / 0.1, 0, NOISE_GRID.shape[0] - 1))
    iy = int(np.clip((y + 4.0) / 0.1, 0, NOISE_GRID.shape[1] - 1))
    rocky = 0.11 * math.sin(1.8 * x) * math.cos(2.0 * y) + float(NOISE_GRID[ix, iy]) * 1.1

    if x < 4.5:
        # Section 1: Dramatic uneven rocky terrain
        h = rocky
    elif x < 8.0:
        # Section 2: Higher stepped stairs (up 3 steps to ~0.29m, then down)
        s = x - 4.5
        if s < 1.8:
            step_idx = int(s / 0.45)  # 0..3
            stair_h = 0.095 * step_idx
        else:
            step_idx = max(0, 3 - int((s - 1.8) / 0.45))
            stair_h = 0.095 * step_idx
        h = stair_h + 0.30 * rocky
    elif x < 12.0:
        # Section 3: Steeper hill + bumpy terrain
        slope = 0.24 * math.sin(math.pi * (x - 8.0) / 4.0)
        h = slope + rocky * 1.2
    else:
        h = 0.0

    return fade * h


def build_rough_terrain_mesh(stage) -> None:
    """UsdGeom.Mesh로 3D 험지 메쉬와 TriangleMesh 충돌체를 생성."""
    xs = np.linspace(-1.5, 13.5, 151)  # 0.1m resolution
    ys = np.linspace(-3.5, 3.5, 71)
    nx, ny = len(xs), len(ys)

    points = []
    colors = []
    for ix, x in enumerate(xs):
        for iy, y in enumerate(ys):
            z = terrain_height(float(x), float(y))
            points.append(Gf.Vec3f(float(x), float(y), float(z)))
            # Color by elevation & section (ash/concrete/charred tones)
            shade = float(np.clip(0.32 + z * 1.4, 0.18, 0.58))
            if 4.5 <= x < 8.0:
                colors.append(Gf.Vec3f(shade * 0.95, shade * 0.92, shade * 0.90))
            else:
                colors.append(Gf.Vec3f(shade, shade * 0.90, shade * 0.82))

    face_vertex_counts = []
    face_vertex_indices = []
    for ix in range(nx - 1):
        for iy in range(ny - 1):
            v0 = ix * ny + iy
            v1 = (ix + 1) * ny + iy
            v2 = (ix + 1) * ny + (iy + 1)
            v3 = ix * ny + (iy + 1)
            face_vertex_counts.extend([3, 3])
            face_vertex_indices.extend([v0, v1, v2, v0, v2, v3])

    mesh = UsdGeom.Mesh.Define(stage, "/World/RoughTerrain")
    mesh.CreatePointsAttr(points)
    mesh.CreateFaceVertexCountsAttr(face_vertex_counts)
    mesh.CreateFaceVertexIndicesAttr(face_vertex_indices)
    mesh.CreateDisplayColorAttr(colors)
    mesh.CreateSubdivisionSchemeAttr("none")

    UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
    mesh_col = UsdPhysics.MeshCollisionAPI.Apply(mesh.GetPrim())
    mesh_col.CreateApproximationAttr("none")


def compute_height_scan(pos: np.ndarray, yaw: float) -> np.ndarray:
    """Isaac Lab grid_pattern(resolution=0.1, size=(1.6, 1.0), ordering='xy') 계산."""
    gx = np.linspace(-0.8, 0.8, 17, dtype=np.float32)
    gy = np.linspace(-0.5, 0.5, 11, dtype=np.float32)
    cy, sy = math.cos(yaw), math.sin(yaw)

    scan = np.empty(17 * 11, dtype=np.float32)
    idx = 0
    for dx in gx:
        for dy in gy:
            wx = float(pos[0]) + cy * float(dx) - sy * float(dy)
            wy = float(pos[1]) + sy * float(dx) + cy * float(dy)
            hz = terrain_height(wx, wy)
            scan[idx] = float(np.clip(float(pos[2]) - hz - 0.5, -1.0, 1.0))
            idx += 1
    return scan


def compute_nav_command(pos_xy: np.ndarray, yaw: float, goal_xy: np.ndarray) -> np.ndarray:
    to_goal = goal_xy - pos_xy
    if float(np.linalg.norm(to_goal)) < 1e-3:
        return np.zeros(3, dtype=np.float32)
    target_yaw = math.atan2(float(to_goal[1]), float(to_goal[0]))
    yaw_err = math.atan2(math.sin(target_yaw - yaw), math.cos(target_yaw - yaw))
    wz = float(np.clip(1.2 * yaw_err, -0.85, 0.85))
    # 66% speed of previous 1.75 m/s -> ~0.75 ~ 1.15 m/s
    vx = float(np.clip(1.15 - 0.25 * abs(yaw_err), 0.75, 1.15))
    return np.array([vx, 0.0, wz], dtype=np.float32)


def main():
    world = World(stage_units_in_meters=1.0, physics_dt=1.0 / 200.0, rendering_dt=1.0 / 50.0)
    stage = world.stage

    # Lighting
    if not stage.GetPrimAtPath("/World/defaultLight").IsValid():
        light = UsdLux.DistantLight.Define(stage, "/World/defaultLight")
        light.CreateIntensityAttr(2500.0)
        UsdGeom.XformCommonAPI(light).SetRotate((315.0, 20.0, 0.0))
    if not stage.GetPrimAtPath("/World/DomeLight").IsValid():
        dome = UsdLux.DomeLight.Define(stage, "/World/DomeLight")
        dome.CreateIntensityAttr(800.0)

    # 3D Rough terrain mesh
    build_rough_terrain_mesh(stage)

    # Spawn Go2
    assets_root = get_assets_root_path()
    add_reference_to_stage(assets_root + "/Isaac/Robots/Unitree/Go2/go2.usd", "/World/Go2")
    robot = SingleArticulation(
        prim_path="/World/Go2",
        name="go2",
        position=np.array([0.0, 0.0, 0.42]),
    )
    world.scene.add(robot)
    world.reset()

    if not args.headless:
        try:
            from isaacsim.core.utils.viewports import set_camera_view

            set_camera_view(eye=np.array([-1.8, -3.4, 2.5]), target=np.array([4.5, 0.0, 0.2]))
        except Exception:
            pass

    dof_names = list(robot.dof_names)
    default_pos = np.array([DEFAULT_POS_BY_NAME[n] for n in dof_names], dtype=np.float32)
    kps = np.full(12, 25.0, dtype=np.float32)
    kds = np.full(12, 0.5, dtype=np.float32)
    robot.get_articulation_controller().set_gains(kps=kps, kds=kds)
    robot.set_joint_positions(default_pos)
    robot.set_joint_velocities(np.zeros(12, dtype=np.float32))

    policy = torch.jit.load(str(POLICY_PATH), map_location="cpu")
    policy.eval()

    goals = WAYPOINTS + list(reversed(WAYPOINTS[:-1])) + [np.array([0.0, 0.0], dtype=np.float32)]
    goal_idx = 0
    last_action = np.zeros(12, dtype=np.float32)
    base_command = np.array([0.7, 0.0, 0.0], dtype=np.float32)
    physics_step = 0
    decimation = 4
    first_step = True
    reset_needed = False

    def reset_robot_state():
        nonlocal goal_idx, last_action, physics_step
        robot.get_articulation_controller().set_gains(kps=kps, kds=kds)
        robot.set_joint_positions(default_pos)
        robot.set_joint_velocities(np.zeros(12, dtype=np.float32))
        last_action = np.zeros(12, dtype=np.float32)
        goal_idx = 0
        physics_step = 0

    def on_physics_step(_dt):
        nonlocal physics_step, last_action, goal_idx, base_command, first_step, reset_needed
        if first_step:
            robot.initialize()
            reset_robot_state()
            first_step = False
            return
        if reset_needed:
            world.reset(True)
            reset_robot_state()
            reset_needed = False
            first_step = True
            return

        if physics_step % decimation == 0:
            pos, quat = robot.get_world_pose()
            lin_vel_w = robot.get_linear_velocity()
            ang_vel_w = robot.get_angular_velocity()
            R_wb = quat_to_rot_matrix(quat)
            R_bw = R_wb.T
            yaw = math.atan2(float(R_wb[1, 0]), float(R_wb[0, 0]))

            pos_xy = np.array([pos[0], pos[1]], dtype=np.float32)
            if np.linalg.norm(goals[goal_idx] - pos_xy) < 0.55:
                goal_idx = (goal_idx + 1) % len(goals)
                print(f"[{world.current_time:5.2f}s] Waypoint reached! Next -> {goals[goal_idx]}", flush=True)

            base_command = compute_nav_command(pos_xy, yaw, goals[goal_idx])

            lin_vel_b = R_bw @ lin_vel_w
            ang_vel_b = R_bw @ ang_vel_w
            proj_gravity = R_bw @ np.array([0.0, 0.0, -1.0], dtype=np.float32)
            q_rel = robot.get_joint_positions() - default_pos
            dq = robot.get_joint_velocities()
            height_scan = compute_height_scan(pos, yaw)

            obs = np.concatenate(
                [lin_vel_b, ang_vel_b, proj_gravity, base_command, q_rel, dq, last_action, height_scan],
                axis=0,
            ).astype(np.float32)
            with torch.no_grad():
                last_action = policy(torch.from_numpy(obs).unsqueeze(0)).squeeze(0).numpy()

        target = default_pos + last_action * ACTION_SCALE
        robot.apply_action(ArticulationAction(joint_positions=target))
        physics_step += 1

    world.add_physics_callback("go2_real_rough", on_physics_step)
    world.play()

    last_log = -2.0
    while simulation_app.is_running():
        world.step(render=True)
        if world.is_stopped():
            reset_needed = True
        if world.is_playing():
            if world.current_time - last_log >= 2.0:
                pos, _ = robot.get_world_pose()
                print(f"[{world.current_time:5.2f}s] pos={np.round(pos, 2)} ground_z={terrain_height(pos[0], pos[1]):.3f}", flush=True)
                last_log = world.current_time
            if args.test and world.current_time >= 16.0:
                pos, _ = robot.get_world_pose()
                print(f"[TEST DONE @ {world.current_time:5.2f}s] final pos={np.round(pos, 2)}", flush=True)
                break

    simulation_app.close()


if __name__ == "__main__":
    main()
