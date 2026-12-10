"""Unitree Go2 재난 험지/장애물 회피 보행 데모 (Isaac Sim 5.1.0).

실행:
  isaac_python ~/ares/isaacpjt/scripts/go2_rough_avoid.py
"""

import argparse
import math
from pathlib import Path

parser = argparse.ArgumentParser()
parser.add_argument("--headless", action="store_true", help="Run without GUI")
parser.add_argument("--test", action="store_true", help="Run 18s test and exit")
args, _ = parser.parse_known_args()

from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": args.headless})

import numpy as np
import torch
import torch.nn as nn
from isaacsim.core.api import World
from isaacsim.core.api.objects import FixedCuboid, VisualCylinder
from isaacsim.core.prims import SingleArticulation
from isaacsim.core.utils.prims import define_prim
from isaacsim.core.utils.rotations import quat_to_rot_matrix
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.core.utils.types import ArticulationAction
from isaacsim.storage.native import get_assets_root_path

ISAACPJT_DIR = Path(__file__).resolve().parent.parent
POLICY_PATH = ISAACPJT_DIR / "policies" / "go2" / "flat" / "model_500.pt"

POLICY_JOINT_NAMES = [
    "FL_hip_joint",
    "FL_thigh_joint",
    "FL_calf_joint",
    "FR_hip_joint",
    "FR_thigh_joint",
    "FR_calf_joint",
    "RL_hip_joint",
    "RL_thigh_joint",
    "RL_calf_joint",
    "RR_hip_joint",
    "RR_thigh_joint",
    "RR_calf_joint",
]
DEFAULT_POS_POLICY = np.array(
    [0.1, 0.9, -1.8, -0.1, 0.9, -1.8, 0.1, 0.9, -1.8, -0.1, 0.9, -1.8],
    dtype=np.float32,
)
KP_POLICY = np.array([20, 20, 40, 20, 20, 40, 20, 20, 40, 20, 20, 40], dtype=np.float32)
KD_POLICY = np.array([1, 1, 2, 1, 1, 2, 1, 1, 2, 1, 1, 2], dtype=np.float32)
ACTION_SCALE = 0.5

# (cx, cy, sx, sy, sz, color) - tall obstacles to weave around
TALL_OBSTACLES = [
    (2.2, 0.15, 0.45, 0.45, 0.60, (0.35, 0.35, 0.38)),
    (4.0, -0.45, 0.50, 0.50, 0.65, (0.55, 0.25, 0.15)),
    (5.8, 0.45, 0.50, 0.50, 0.70, (0.30, 0.30, 0.32)),
    (7.6, -0.40, 0.50, 0.50, 0.60, (0.65, 0.28, 0.12)),
    (9.4, 0.30, 0.45, 0.45, 0.75, (0.28, 0.28, 0.30)),
    # Side corridor walls/debris to frame the disaster zone
    (3.5, 2.1, 1.0, 0.4, 0.8, (0.25, 0.25, 0.27)),
    (7.0, -2.1, 1.0, 0.4, 0.9, (0.25, 0.25, 0.27)),
]

# Low rough-terrain plates/debris (step-over height 2~3cm)
LOW_RUBBLE = [
    (1.2, -0.35, 0.70, 0.70, 0.020, (0.45, 0.42, 0.38)),
    (3.0, 0.45, 0.80, 0.80, 0.025, (0.42, 0.38, 0.35)),
    (4.9, -0.25, 0.85, 0.75, 0.025, (0.48, 0.44, 0.40)),
    (6.7, 0.35, 0.80, 0.80, 0.025, (0.40, 0.38, 0.36)),
    (8.5, -0.25, 0.90, 0.70, 0.025, (0.45, 0.40, 0.35)),
]

# Slalom waypoints weaving cleanly around every obstacle
WAYPOINTS = [
    np.array([1.9, -0.85], dtype=np.float32),
    np.array([3.6, 0.85], dtype=np.float32),
    np.array([5.4, -0.85], dtype=np.float32),
    np.array([7.2, 0.85], dtype=np.float32),
    np.array([9.0, -0.85], dtype=np.float32),
    np.array([10.8, 0.0], dtype=np.float32),
]


class Go2ActorPolicy(nn.Module):
    def __init__(self, ckpt_path: Path):
        super().__init__()
        ckpt = torch.load(str(ckpt_path), map_location="cpu", weights_only=False)
        sd = ckpt["model_state_dict"]
        self.actor = nn.Sequential(
            nn.Linear(45, 512),
            nn.ELU(),
            nn.Linear(512, 256),
            nn.ELU(),
            nn.Linear(256, 128),
            nn.ELU(),
            nn.Linear(128, 12),
        )
        for i in (0, 2, 4, 6):
            self.actor[i].weight.data.copy_(sd[f"actor.{i}.weight"])
            self.actor[i].bias.data.copy_(sd[f"actor.{i}.bias"])
        self.register_buffer("obs_mean", sd["actor_obs_normalizer._mean"].squeeze(0).float())
        self.register_buffer("obs_std", sd["actor_obs_normalizer._std"].squeeze(0).float())
        self.eval()

    @torch.no_grad()
    def act(self, obs_np: np.ndarray) -> np.ndarray:
        x = torch.from_numpy(obs_np).float()
        x = (x - self.obs_mean) / (self.obs_std + 1e-8)
        return self.actor(x).numpy()


def compute_avoidance_command(pos_xy: np.ndarray, yaw: float, goal_xy: np.ndarray) -> np.ndarray:
    """웨이포인트 방향을 따라 부드럽게 조향하는 속도 명령 [vx, vy, wz]."""
    to_goal = goal_xy - pos_xy
    dist_goal = float(np.linalg.norm(to_goal))
    if dist_goal < 1e-3:
        return np.zeros(3, dtype=np.float32)

    target_yaw = math.atan2(float(to_goal[1]), float(to_goal[0]))
    yaw_err = math.atan2(math.sin(target_yaw - yaw), math.cos(target_yaw - yaw))

    wz = float(np.clip(1.3 * yaw_err, -0.85, 0.85))
    vx = float(np.clip(0.90 - 0.35 * abs(yaw_err), 0.50, 0.90))
    return np.array([vx, 0.0, wz], dtype=np.float32)


def main():
    world = World(stage_units_in_meters=1.0, physics_dt=1.0 / 200.0, rendering_dt=1.0 / 50.0)
    assets_root = get_assets_root_path()

    ground_prim = define_prim("/World/Ground", "Xform")
    ground_prim.GetReferences().AddReference(assets_root + "/Isaac/Environments/Grid/default_environment.usd")

    # Build rough terrain & disaster debris
    for idx, (cx, cy, sx, sy, sz, col) in enumerate(LOW_RUBBLE):
        world.scene.add(
            FixedCuboid(
                prim_path=f"/World/Rough/rubble_{idx}",
                name=f"rubble_{idx}",
                position=np.array([cx, cy, sz * 0.5]),
                scale=np.array([sx, sy, sz]),
                color=np.array(col),
            )
        )

    for idx, (cx, cy, sx, sy, sz, col) in enumerate(TALL_OBSTACLES):
        world.scene.add(
            FixedCuboid(
                prim_path=f"/World/Obstacles/obs_{idx}",
                name=f"obs_{idx}",
                position=np.array([cx, cy, sz * 0.5]),
                scale=np.array([sx, sy, sz]),
                color=np.array(col),
            )
        )

    # Goal markers
    goals = WAYPOINTS + list(reversed(WAYPOINTS[:-1])) + [np.array([0.0, 0.0], dtype=np.float32)]
    world.scene.add(
        VisualCylinder(
            prim_path="/World/GoalBeacon",
            name="goal_beacon",
            position=np.array([10.8, 0.0, 0.4]),
            radius=0.18,
            height=0.8,
            color=np.array([0.1, 0.85, 0.25]),
        )
    )

    # Spawn Go2
    go2_usd = assets_root + "/Isaac/Robots/Unitree/Go2/go2.usd"
    add_reference_to_stage(go2_usd, "/World/Go2")
    robot = SingleArticulation(
        prim_path="/World/Go2",
        name="go2",
        position=np.array([0.0, 0.0, 0.42]),
    )
    world.scene.add(robot)
    world.reset()

    # Set nice overview camera angle in GUI
    if not args.headless:
        try:
            from isaacsim.core.utils.viewports import set_camera_view

            set_camera_view(eye=np.array([-2.2, -3.6, 2.8]), target=np.array([4.5, 0.0, 0.2]))
        except Exception:
            pass

    sim_names = list(robot.dof_names)
    sim_to_policy = np.array([sim_names.index(n) for n in POLICY_JOINT_NAMES], dtype=np.int64)
    policy_to_sim = np.array([POLICY_JOINT_NAMES.index(n) for n in sim_names], dtype=np.int64)

    default_pos_sim = DEFAULT_POS_POLICY[policy_to_sim]
    robot.get_articulation_controller().set_gains(
        kps=KP_POLICY[policy_to_sim],
        kds=KD_POLICY[policy_to_sim],
    )
    robot.set_joint_positions(default_pos_sim)
    robot.set_joint_velocities(np.zeros(12, dtype=np.float32))

    policy = Go2ActorPolicy(POLICY_PATH)
    last_action = np.zeros(12, dtype=np.float32)
    goal_idx = 0
    physics_step = 0
    decimation = 4
    base_command = np.array([0.6, 0.0, 0.0], dtype=np.float32)

    def on_physics_step(_dt):
        nonlocal physics_step, last_action, goal_idx, base_command
        if physics_step % decimation == 0:
            pos, quat = robot.get_world_pose()
            ang_vel_w = robot.get_angular_velocity()
            R_wb = quat_to_rot_matrix(quat)
            R_bw = R_wb.T

            yaw = math.atan2(float(R_wb[1, 0]), float(R_wb[0, 0]))
            pos_xy = np.array([pos[0], pos[1]], dtype=np.float32)
            if np.linalg.norm(goals[goal_idx] - pos_xy) < 0.48:
                goal_idx = (goal_idx + 1) % len(goals)
                print(f"[{world.current_time:5.2f}s] Waypoint reached! Next -> {goals[goal_idx]}", flush=True)

            base_command = compute_avoidance_command(pos_xy, yaw, goals[goal_idx])

            ang_vel_b = R_bw @ ang_vel_w
            proj_gravity = R_bw @ np.array([0.0, 0.0, -1.0], dtype=np.float32)
            q_rel_pol = robot.get_joint_positions()[sim_to_policy] - DEFAULT_POS_POLICY
            dq_pol = robot.get_joint_velocities()[sim_to_policy]

            obs = np.concatenate(
                [ang_vel_b, proj_gravity, base_command, q_rel_pol, dq_pol, last_action],
                axis=0,
            ).astype(np.float32)
            last_action = policy.act(obs)

        target_sim = (DEFAULT_POS_POLICY + last_action * ACTION_SCALE)[policy_to_sim]
        robot.apply_action(ArticulationAction(joint_positions=target_sim))
        physics_step += 1

    world.add_physics_callback("go2_rough_avoid", on_physics_step)
    world.play()

    last_log = -2.0
    while simulation_app.is_running():
        world.step(render=True)
        if world.is_playing():
            if world.current_time - last_log >= 2.0:
                pos, _ = robot.get_world_pose()
                print(f"[{world.current_time:5.2f}s] pos={np.round(pos, 2)} cmd={np.round(base_command, 2)}", flush=True)
                last_log = world.current_time
            if args.test and world.current_time >= 16.0:
                pos, _ = robot.get_world_pose()
                print(f"[TEST DONE @ {world.current_time:5.2f}s] final pos={np.round(pos, 2)}", flush=True)
                break

    simulation_app.close()


if __name__ == "__main__":
    main()
