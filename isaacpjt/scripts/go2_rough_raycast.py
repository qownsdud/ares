"""Unitree Go2 Phase 1: PhysX RayCast 기반 height_scan + 동적 잔해 + 저마찰 험지 데모.

특징:
  1. 수식 치팅 없이 omni.physx RayCast로 17x11(187개) 지형/잔해 높이를 실시간 스캔
  2. 밟으면 밀리거나 구르는 동적 잔해(DynamicCuboid) 배치
  3. 물/재 구간을 모사한 저마찰(friction=0.25) 패치 추가

실행:
  isaac_python ~/ares/isaacpjt/scripts/go2_rough_raycast.py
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
import omni.physx
import torch
from isaacsim.core.api import World
from isaacsim.core.api.materials import PhysicsMaterial
from isaacsim.core.api.objects import DynamicCuboid, FixedCuboid
from isaacsim.core.prims import SingleArticulation
from isaacsim.core.utils.rotations import quat_to_rot_matrix
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.core.utils.types import ArticulationAction
from isaacsim.storage.native import get_assets_root_path
from pxr import Gf, UsdGeom, UsdLux, UsdPhysics

ISAACPJT_DIR = Path(__file__).resolve().parent.parent
POLICY_PATH = ISAACPJT_DIR / "policies" / "go2" / "rough" / "policy.pt"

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

RNG = np.random.default_rng(42)
NOISE_GRID = RNG.uniform(-0.025, 0.025, size=(160, 120))

WAYPOINTS = [
    np.array([3.5, 0.45], dtype=np.float32),
    np.array([7.0, -0.45], dtype=np.float32),
    np.array([11.2, 0.0], dtype=np.float32),
]


def terrain_height(x: float, y: float) -> float:
    """현실적인 고저차와 완만한 파장을 가진 3D 재난 험지 높이 함수."""
    if x < 0.9:
        return 0.0
    fade = min(1.0, max(0.0, (x - 0.9) / 0.8))
    ix = int(np.clip((x + 2.0) / 0.1, 0, NOISE_GRID.shape[0] - 1))
    iy = int(np.clip((y + 6.0) / 0.1, 0, NOISE_GRID.shape[1] - 1))
    rocky = 0.045 * math.sin(0.95 * x) * math.cos(1.05 * y) + float(NOISE_GRID[ix, iy]) * 0.8

    if x < 4.5:
        h = rocky
    elif x < 8.0:
        s = x - 4.5
        if s < 1.8:
            step_idx = int(s / 0.55)
            stair_h = 0.055 * step_idx
        else:
            step_idx = max(0, 3 - int((s - 1.8) / 0.55))
            stair_h = 0.055 * step_idx
        h = stair_h + 0.25 * rocky
    elif x < 12.0:
        slope = 0.12 * math.sin(math.pi * (x - 8.0) / 4.0)
        h = slope + rocky
    else:
        h = 0.0
    return fade * h


def build_rough_terrain_mesh(stage) -> None:
    xs = np.linspace(-2.0, 14.0, 161)
    ys = np.linspace(-5.0, 5.0, 101)
    nx, ny = len(xs), len(ys)

    points = []
    colors = []
    for x in xs:
        for y in ys:
            z = terrain_height(float(x), float(y))
            points.append(Gf.Vec3f(float(x), float(y), float(z)))
            # Charred concrete / ash colors with subtle ember glow patches
            ember = max(0.0, math.sin(1.9 * x + 0.7 * y) * math.cos(1.3 * y))
            base = float(np.clip(0.14 + z * 0.75, 0.08, 0.32))
            if ember > 0.72 and x > 1.5:
                colors.append(Gf.Vec3f(base + 0.35, base * 0.55, base * 0.20))
            else:
                colors.append(Gf.Vec3f(base * 0.95, base * 0.90, base * 0.88))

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


def raycast_height_scan(scene_query, pos: np.ndarray, yaw: float) -> np.ndarray:
    """PhysX raycast_closest로 로봇 주변 17x11(187점) 실제 지형/잔해 높이 스캔 (Isaac Lab ordering='xy')."""
    gx = np.linspace(-0.8, 0.8, 17, dtype=np.float32)
    gy = np.linspace(-0.5, 0.5, 11, dtype=np.float32)
    cy, sy = math.cos(yaw), math.sin(yaw)

    scan = np.empty(11 * 17, dtype=np.float32)
    idx = 0
    ray_dir = (0.0, 0.0, -1.0)
    start_z = float(pos[2]) + 0.6

    # Isaac Lab grid_pattern(ordering='xy') -> meshgrid(gx, gy, indexing='xy') -> y outer, x inner
    for dy in gy:
        for dx in gx:
            wx = float(pos[0]) + cy * float(dx) - sy * float(dy)
            wy = float(pos[1]) + sy * float(dx) + cy * float(dy)
            z_cur = start_z
            hit_z = 0.0
            for _ in range(3):
                hit = scene_query.raycast_closest((wx, wy, z_cur), ray_dir, 4.0)
                if not hit["hit"]:
                    hit_z = float(pos[2]) - 1.5
                    break
                col_path = hit.get("collision", "")
                if "/World/Go2" in col_path:
                    z_cur = float(hit["position"][2]) - 0.02
                    continue
                hit_z = float(hit["position"][2])
                break
            hit_z += float(RNG.uniform(-0.005, 0.005))
            scan[idx] = float(np.clip(float(pos[2]) - hit_z - 0.5, -1.0, 1.0))
            idx += 1
    return scan


def compute_nav_command(
    pos_xy: np.ndarray,
    yaw: float,
    goal_xy: np.ndarray,
    height_scan: np.ndarray,
    proj_gravity: np.ndarray,
    prev_vx: float,
) -> np.ndarray:
    """전방 RayCast 지형 거칠기/단차 + 자세 기울기에 따라 이동 속도를 유기적으로 조절."""
    to_goal = goal_xy - pos_xy
    if float(np.linalg.norm(to_goal)) < 1e-3:
        return np.zeros(3, dtype=np.float32)

    target_yaw = math.atan2(float(to_goal[1]), float(to_goal[0]))
    yaw_err = math.atan2(math.sin(target_yaw - yaw), math.cos(target_yaw - yaw))
    wz = float(np.clip(1.2 * yaw_err, -0.85, 0.85))

    # Front region of 11x17 height_scan (dx in [+0.1, +0.8] m)
    front_grid = height_scan.reshape(11, 17)[:, 9:]
    front_std = float(np.std(front_grid))
    front_span = float(np.max(front_grid) - np.min(front_grid))
    tilt = float(np.linalg.norm(proj_gravity[:2]))

    # Difficulty score [0..1]: 0 = flat, 1 = steep stairs / heavy rubble / tilted
    difficulty = float(np.clip(front_std * 6.5 + max(0.0, front_span - 0.06) * 2.2 + tilt * 1.2, 0.0, 1.0))

    # Smoothly map difficulty + turn angle to target speed [0.55 .. 1.45 m/s]
    target_vx = (1.45 - 0.85 * difficulty) - 0.25 * abs(yaw_err)
    target_vx = float(np.clip(target_vx, 0.55, 1.45))

    # EMA smoothing for organic acceleration/deceleration
    vx = 0.85 * prev_vx + 0.15 * target_vx
    return np.array([vx, 0.0, wz], dtype=np.float32)


def build_disaster_props(stage, world, assets_root: str) -> None:
    """화재/붕괴 건물 내부 느낌의 에셋(팔레트, 박스, 안전콘, 무너진 벽/들보, 화재 조명) 배치."""
    # Dim smoky ambient + warm fire/emergency lights
    for idx, (lx, ly, lz, col, intensity) in enumerate([
        (2.8, 1.4, 1.3, (1.0, 0.32, 0.06), 18000.0),
        (6.5, -1.5, 1.5, (1.0, 0.25, 0.05), 20000.0),
        (10.2, 1.2, 1.4, (1.0, 0.40, 0.10), 16000.0),
    ]):
        sp = UsdLux.SphereLight.Define(stage, f"/World/Lights/FireGlow_{idx}")
        sp.CreateIntensityAttr(intensity)
        sp.CreateRadiusAttr(0.25)
        sp.CreateColorAttr(Gf.Vec3f(*col))
        UsdGeom.XformCommonAPI(sp).SetTranslate(Gf.Vec3d(lx, ly, lz))

    # Collapsed building side walls / tilted concrete beams framing a wider 6m corridor
    beams = [
        (2.2, 3.6, 0.7, 3.2, 0.28, 1.5, (0.0, 0.0, 8.0), (0.18, 0.17, 0.17)),
        (5.5, -3.7, 0.8, 3.5, 0.28, 1.6, (0.0, 0.0, -6.0), (0.16, 0.15, 0.15)),
        (9.0, 3.6, 0.7, 3.2, 0.28, 1.5, (0.0, 0.0, 5.0), (0.18, 0.16, 0.15)),
        # Fallen tilted steel/concrete beam on the side
        (4.3, 2.45, 0.30, 2.0, 0.24, 0.24, (10.0, 14.0, -25.0), (0.28, 0.18, 0.14)),
        (7.8, -2.50, 0.28, 1.9, 0.22, 0.22, (-8.0, -12.0, 20.0), (0.24, 0.20, 0.18)),
    ]
    for idx, (bx, by, bz, sx, sy, sz, rot, col) in enumerate(beams):
        gz = terrain_height(bx, by)
        prim = world.scene.add(
            FixedCuboid(
                prim_path=f"/World/Disaster/beam_{idx}",
                name=f"beam_{idx}",
                position=np.array([bx, by, gz + bz]),
                scale=np.array([sx, sy, sz]),
                color=np.array(col),
            )
        )
        UsdGeom.XformCommonAPI(prim.prim).SetRotate(Gf.Vec3f(*rot))

    # Official Isaac Sim S3 props (pallets, cardboard boxes, knocked-over traffic cones)
    s3_props = [
        ("pallet_0", "/Isaac/Props/Pallet/pallet.usd", (1.8, -2.1, 0.0), (4.0, -10.0, 35.0), (1.0, 1.0, 1.0)),
        ("pallet_1", "/Isaac/Environments/Simple_Warehouse/Props/SM_PaletteA_01.usd", (5.8, 2.2, 0.0), (-6.0, 8.0, -40.0), (1.0, 1.0, 1.0)),
        ("box_0", "/Isaac/Environments/Simple_Warehouse/Props/SM_CardBoxA_01.usd", (3.2, -2.3, 0.0), (0.0, 0.0, 22.0), (1.0, 1.0, 1.0)),
        ("box_1", "/Isaac/Environments/Simple_Warehouse/Props/SM_CardBoxA_01.usd", (7.4, 2.1, 0.0), (6.0, -5.0, -15.0), (1.0, 1.0, 1.0)),
        ("cone_0", "/Isaac/Environments/Simple_Warehouse/Props/S_TrafficCone.usd", (1.4, 1.9, 0.0), (78.0, 10.0, 25.0), (1.0, 1.0, 1.0)),
        ("cone_1", "/Isaac/Environments/Simple_Warehouse/Props/S_TrafficCone.usd", (4.8, -1.9, 0.0), (0.0, 0.0, 0.0), (1.0, 1.0, 1.0)),
        ("cone_2", "/Isaac/Environments/Simple_Warehouse/Props/S_TrafficCone.usd", (9.6, -2.0, 0.0), (-82.0, 5.0, -30.0), (1.0, 1.0, 1.0)),
    ]
    for pname, rel_url, (px, py, pz), rot, scl in s3_props:
        p_prim = stage.DefinePrim(f"/World/Disaster/{pname}", "Xform")
        p_prim.GetReferences().AddReference(assets_root + rel_url)
        gz = terrain_height(px, py)
        xf = UsdGeom.XformCommonAPI(p_prim)
        xf.SetTranslate(Gf.Vec3d(px, py, gz + pz))
        xf.SetRotate(Gf.Vec3f(*rot))
        xf.SetScale(Gf.Vec3f(*scl))


def main():
    world = World(stage_units_in_meters=1.0, physics_dt=1.0 / 200.0, rendering_dt=1.0 / 50.0)
    stage = world.stage
    assets_root = get_assets_root_path()

    if not stage.GetPrimAtPath("/World/defaultLight").IsValid():
        light = UsdLux.DistantLight.Define(stage, "/World/defaultLight")
        light.CreateIntensityAttr(650.0)
        light.CreateColorAttr(Gf.Vec3f(0.75, 0.78, 0.88))
        UsdGeom.XformCommonAPI(light).SetRotate((315.0, 20.0, 0.0))
    if not stage.GetPrimAtPath("/World/DomeLight").IsValid():
        dome = UsdLux.DomeLight.Define(stage, "/World/DomeLight")
        dome.CreateIntensityAttr(240.0)
        dome.CreateColorAttr(Gf.Vec3f(0.45, 0.48, 0.58))

    build_rough_terrain_mesh(stage)
    build_disaster_props(stage, world, assets_root)

    # Low-friction slick patch (simulating water/ash)
    slick_mat = PhysicsMaterial(
        prim_path="/World/Materials/SlickMaterial",
        static_friction=0.25,
        dynamic_friction=0.22,
        restitution=0.0,
    )
    world.scene.add(
        FixedCuboid(
            prim_path="/World/SlickPatch",
            name="slick_patch",
            position=np.array([2.4, 0.15, terrain_height(2.4, 0.15) + 0.015]),
            scale=np.array([1.4, 1.4, 0.03]),
            color=np.array([0.20, 0.35, 0.45]),
            physics_material=slick_mat,
        )
    )

    # Dynamic rubble blocks that roll/shift when stepped on
    rubble_coords = [
        (1.6, 0.1, 0.16, 0.14, 0.05),
        (2.1, -0.2, 0.18, 0.15, 0.06),
        (3.1, 0.3, 0.15, 0.18, 0.05),
        (3.8, -0.1, 0.20, 0.14, 0.06),
        (5.2, 0.0, 0.18, 0.16, 0.05),
        (6.4, -0.25, 0.16, 0.16, 0.06),
        (7.5, 0.15, 0.19, 0.15, 0.05),
        (8.9, -0.1, 0.17, 0.17, 0.06),
        (9.7, 0.1, 0.16, 0.14, 0.05),
    ]
    for idx, (rx, ry, sx, sy, sz) in enumerate(rubble_coords):
        gz = terrain_height(rx, ry)
        world.scene.add(
            DynamicCuboid(
                prim_path=f"/World/DynamicRubble/deb_{idx}",
                name=f"deb_{idx}",
                position=np.array([rx, ry, gz + sz * 0.5 + 0.02]),
                scale=np.array([sx, sy, sz]),
                mass=0.6,
                color=np.array([0.45, 0.32, 0.24]),
            )
        )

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

    policy = torch.jit.load(str(POLICY_PATH), map_location="cpu")
    policy.eval()
    scene_query = omni.physx.get_physx_scene_query_interface()

    goals = WAYPOINTS + list(reversed(WAYPOINTS[:-1])) + [np.array([0.0, 0.0], dtype=np.float32)]
    goal_idx = 0
    last_action = np.zeros(12, dtype=np.float32)
    base_command = np.array([0.8, 0.0, 0.0], dtype=np.float32)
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

            lin_vel_b = R_bw @ lin_vel_w
            ang_vel_b = R_bw @ ang_vel_w
            proj_gravity = R_bw @ np.array([0.0, 0.0, -1.0], dtype=np.float32)
            q_rel = robot.get_joint_positions() - default_pos
            dq = robot.get_joint_velocities()
            height_scan = raycast_height_scan(scene_query, pos, yaw)
            base_command = compute_nav_command(
                pos_xy, yaw, goals[goal_idx], height_scan, proj_gravity, float(base_command[0])
            )

            obs = np.concatenate(
                [lin_vel_b, ang_vel_b, proj_gravity, base_command, q_rel, dq, last_action, height_scan],
                axis=0,
            ).astype(np.float32)
            with torch.no_grad():
                last_action = policy(torch.from_numpy(obs).unsqueeze(0)).squeeze(0).numpy()

        target = default_pos + last_action * ACTION_SCALE
        robot.apply_action(ArticulationAction(joint_positions=target))
        physics_step += 1

    world.add_physics_callback("go2_rough_raycast", on_physics_step)
    world.play()

    last_log = -2.0
    while simulation_app.is_running():
        world.step(render=True)
        if world.is_stopped():
            reset_needed = True
        if world.is_playing():
            if world.current_time - last_log >= 2.0:
                pos, _ = robot.get_world_pose()
                print(f"[{world.current_time:5.2f}s] pos={np.round(pos, 2)} adaptive_vx={base_command[0]:.2f} m/s", flush=True)
                last_log = world.current_time
            if args.test and world.current_time >= 16.0:
                pos, _ = robot.get_world_pose()
                print(f"[TEST DONE @ {world.current_time:5.2f}s] final pos={np.round(pos, 2)}", flush=True)
                break

    simulation_app.close()


if __name__ == "__main__":
    main()
