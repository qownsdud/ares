"""Unitree Go2 평지 걷기/뛰기 RL 정책 실행 스크립트 (Isaac Sim 5.1.0).

실행:
  isaac_python ~/ares/isaacpjt/scripts/go2_walk_run.py
"""

import argparse
from pathlib import Path

parser = argparse.ArgumentParser()
parser.add_argument("--headless", action="store_true", help="Run without GUI")
parser.add_argument("--test", action="store_true", help="Run 11s test and exit")
args, _ = parser.parse_known_args()

from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": args.headless})

import numpy as np
import torch
import torch.nn as nn
from isaacsim.core.api import World
from isaacsim.core.prims import SingleArticulation
from isaacsim.core.utils.prims import define_prim
from isaacsim.core.utils.rotations import quat_to_rot_matrix
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.core.utils.types import ArticulationAction
from isaacsim.core.utils.viewports import set_camera_view
from isaacsim.storage.native import get_assets_root_path

ISAACPJT_DIR = Path(__file__).resolve().parent.parent
POLICY_PATH = ISAACPJT_DIR / "policies" / "go2" / "flat" / "model_500.pt"

# 정책 관절 순서 (FL, FR, RL, RR 각 hip/thigh/calf)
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


class Go2ActorPolicy(nn.Module):
    """RSL-RL 체크포인트(model_500.pt)의 Actor MLP 및 관측 정규화기."""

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


def main():
    # physics_dt = 1/200 (0.005s), decimation = 4 -> policy_dt = 0.02s (50 Hz)
    world = World(stage_units_in_meters=1.0, physics_dt=1.0 / 200.0, rendering_dt=1.0 / 50.0)
    assets_root = get_assets_root_path()

    ground_prim = define_prim("/World/Ground", "Xform")
    ground_prim.GetReferences().AddReference(assets_root + "/Isaac/Environments/Grid/default_environment.usd")

    go2_usd = assets_root + "/Isaac/Robots/Unitree/Go2/go2.usd"
    add_reference_to_stage(go2_usd, "/World/Go2")
    robot = SingleArticulation(
        prim_path="/World/Go2",
        name="go2",
        position=np.array([0.0, 0.0, 0.42]),
    )
    world.scene.add(robot)
    world.reset()

    sim_names = list(robot.dof_names)
    sim_to_policy = np.array([sim_names.index(n) for n in POLICY_JOINT_NAMES], dtype=np.int64)
    policy_to_sim = np.array([POLICY_JOINT_NAMES.index(n) for n in sim_names], dtype=np.int64)

    default_pos_sim = DEFAULT_POS_POLICY[policy_to_sim]
    kp_sim = KP_POLICY[policy_to_sim]
    kd_sim = KD_POLICY[policy_to_sim]

    robot.get_articulation_controller().set_gains(kps=kp_sim, kds=kd_sim)
    robot.set_joint_positions(default_pos_sim)
    robot.set_joint_velocities(np.zeros(12, dtype=np.float32))

    policy = Go2ActorPolicy(POLICY_PATH)
    last_action = np.zeros(12, dtype=np.float32)
    base_command = np.array([0.6, 0.0, 0.0], dtype=np.float32)

    policy_step = 0
    decimation = 4
    physics_step = 0

    def on_physics_step(_dt):
        nonlocal physics_step, policy_step, last_action
        if physics_step % decimation == 0:
            ang_vel_w = robot.get_angular_velocity()
            _, quat_w = robot.get_world_pose()
            R_wb = quat_to_rot_matrix(quat_w)
            R_bw = R_wb.T

            ang_vel_b = R_bw @ ang_vel_w
            proj_gravity = R_bw @ np.array([0.0, 0.0, -1.0], dtype=np.float32)

            q_sim = robot.get_joint_positions()
            dq_sim = robot.get_joint_velocities()
            q_rel_pol = q_sim[sim_to_policy] - DEFAULT_POS_POLICY
            dq_pol = dq_sim[sim_to_policy]

            obs = np.concatenate(
                [ang_vel_b, proj_gravity, base_command, q_rel_pol, dq_pol, last_action],
                axis=0,
            ).astype(np.float32)
            last_action = policy.act(obs)
            policy_step += 1

        target_pol = DEFAULT_POS_POLICY + last_action * ACTION_SCALE
        target_sim = target_pol[policy_to_sim]
        robot.apply_action(ArticulationAction(joint_positions=target_sim))
        physics_step += 1

    world.add_physics_callback("go2_rl", on_physics_step)
    world.play()

    last_phase = ""
    while simulation_app.is_running():
        world.step(render=True)
        if world.is_playing():
            base_command[:] = [1.8, 0.0, 0.0]
            phase = "RUN  (1.8 m/s)"

            if not args.headless:
                pos, _ = robot.get_world_pose()
                set_camera_view(
                    eye=np.array([pos[0] - 2.6, pos[1] - 1.8, pos[2] + 1.1]),
                    target=np.array([pos[0] + 0.6, pos[1], pos[2] + 0.15]),
                )

            if phase != last_phase:
                pos, _ = robot.get_world_pose()
                vel = robot.get_linear_velocity()
                print(f"[{world.current_time:5.2f}s] {phase} | pos={np.round(pos, 2)} vel={np.round(vel, 2)}", flush=True)
                last_phase = phase

            if args.test and world.current_time >= 11.0:
                pos, _ = robot.get_world_pose()
                vel = robot.get_linear_velocity()
                print(f"[TEST DONE @ {world.current_time:5.2f}s] final pos={np.round(pos, 2)} vel={np.round(vel, 2)}", flush=True)
                break

    simulation_app.close()


if __name__ == "__main__":
    main()
