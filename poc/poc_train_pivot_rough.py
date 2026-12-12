"""Warm-Start RL Fine-Tuning for Crisp In-Place Pivot Turning + High-Speed Rough Locomotion (235-D Go2).

Fixes the two root causes in official Isaac Lab Go2 Rough velocity training:
  1. Official `mdp.feet_air_time` gated reward strictly on `||cmd_xy|| > 0.1`, giving ZERO foot-lift reward
     during pure in-place rotation (`vx ~= 0, |wz| > 0.4`) and causing foot scrubbing on high-friction floors.
  2. Official `UniformVelocityCommand` rarely sampled pure pivot (`|vx| <= 0.04, |wz| in [0.45, 1.45]`).

Warm-starts from `poc/results/rsl_rl_rough/model_179.pt` (high-speed rough Actor+Critic) and exports
TorchScript MLP `poc/policies/policy_rough_pivot.pt` (235-D input -> 12-D joint action).
"""

from __future__ import annotations

import argparse
from collections.abc import Sequence
import json
import sys
import time
from pathlib import Path

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser()
parser.add_argument("--num-envs", type=int, default=1024)
parser.add_argument("--iters", type=int, default=135)
AppLauncher.add_app_launcher_args(parser)
args_cli, hydra_args = parser.parse_known_args()
sys.argv = [sys.argv[0]] + hydra_args

app_launcher = AppLauncher(args_cli)
simulation_app = app_launcher.app

import torch  # noqa: E402
import torch.utils._pytree as _pt  # noqa: E402

if not hasattr(_pt, "is_structseq_instance"):
    _pt.is_structseq_instance = lambda x: isinstance(x, tuple) and hasattr(x, "n_fields")
if not hasattr(_pt, "tree_is_leaf"):
    _pt.tree_is_leaf = getattr(
        _pt,
        "_is_leaf",
        lambda x, is_leaf=None: (is_leaf(x) if is_leaf else False) or not isinstance(x, (list, tuple, dict)),
    )

import gymnasium as gym  # noqa: E402
from rsl_rl.runners import OnPolicyRunner  # noqa: E402

import isaaclab_tasks  # noqa: F401, E402
from isaaclab.envs.mdp.commands.velocity_command import UniformVelocityCommand  # noqa: E402
from isaaclab.managers import SceneEntityCfg  # noqa: E402
from isaaclab.sensors import ContactSensor  # noqa: E402
from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper  # noqa: E402
from isaaclab_tasks.manager_based.locomotion.velocity.config.go2.agents.rsl_rl_ppo_cfg import (  # noqa: E402
    UnitreeGo2RoughPPORunnerCfg,
)
from isaaclab_tasks.manager_based.locomotion.velocity.config.go2.rough_env_cfg import (  # noqa: E402
    UnitreeGo2RoughEnvCfg,
)

torch.backends.cuda.matmul.allow_tf32 = True
torch.backends.cudnn.allow_tf32 = True


class PivotAwareVelocityCommand(UniformVelocityCommand):
    """Allocates 24% of non-standing environments to dedicated in-place / tight-pivot yaw rotation."""

    def __init__(self, cfg, env):
        super().__init__(cfg, env)
        self.is_pivot_env = torch.zeros(self.num_envs, dtype=torch.bool, device=self.device)

    def _resample_command(self, env_ids: Sequence[int]):
        super()._resample_command(env_ids)
        n = len(env_ids)
        if n == 0:
            return
        ids_t = torch.as_tensor(env_ids, device=self.device, dtype=torch.long)
        u = torch.rand(n, device=self.device)
        piv_mask = (u < 0.24) & (~self.is_standing_env[ids_t])
        self.is_pivot_env[ids_t] = piv_mask
        if torch.any(piv_mask):
            piv_ids = ids_t[piv_mask]
            m = int(piv_ids.numel())
            self.is_heading_env[piv_ids] = False
            self.vel_command_b[piv_ids, 0] = (torch.rand(m, device=self.device) - 0.5) * 0.08
            self.vel_command_b[piv_ids, 1] = 0.0
            signs = torch.where(torch.rand(m, device=self.device) < 0.5, -1.0, 1.0)
            mags = 0.45 + torch.rand(m, device=self.device) * 1.00
            self.vel_command_b[piv_ids, 2] = signs * mags


def feet_air_time_with_yaw(
    env, command_name: str, sensor_cfg: SceneEntityCfg, threshold: float
) -> torch.Tensor:
    """Rewards crisp foot swing clearance during BOTH linear locomotion AND pure yaw rotation."""
    contact_sensor: ContactSensor = env.scene.sensors[sensor_cfg.name]
    first_contact = contact_sensor.compute_first_contact(env.step_dt)[:, sensor_cfg.body_ids]
    last_air_time = contact_sensor.data.last_air_time[:, sensor_cfg.body_ids]
    reward = torch.sum((last_air_time - threshold) * first_contact, dim=1)
    cmd = env.command_manager.get_command(command_name)
    active = (torch.norm(cmd[:, :2], dim=1) > 0.10) | (torch.abs(cmd[:, 2]) > 0.25)
    return reward * active.float()


def export_clean_mlp_jit(ckpt_or_sd: dict, dst_path: Path) -> int:
    sd = ckpt_or_sd.get("actor_state_dict") or ckpt_or_sd.get("model_state_dict") or ckpt_or_sd
    keys = sorted(
        [k for k in sd if k.endswith(".weight") and sd[k].ndim == 2 and "critic" not in k],
        key=lambda x: int([p for p in x.split(".") if p.isdigit()][0]),
    )
    layers = []
    for k in keys:
        w = sd[k].detach().cpu()
        b = sd[k[:-6] + "bias"].detach().cpu()
        lin = torch.nn.Linear(w.shape[1], w.shape[0])
        lin.weight.data, lin.bias.data = w.clone(), b.clone()
        layers += [lin, torch.nn.ELU()]
    net = torch.nn.Sequential(*layers[:-1]).eval()
    in_dim = net[0].in_features
    traced = torch.jit.trace(net, torch.zeros(1, in_dim))
    torch.jit.save(traced, str(dst_path))
    return in_dim


def main() -> None:
    poc_dir = Path(__file__).resolve().parent
    pol_dir = poc_dir / "policies"
    log_root = poc_dir / "results" / "rsl_rl_rough_pivot"
    pol_dir.mkdir(parents=True, exist_ok=True)
    log_root.mkdir(parents=True, exist_ok=True)

    t0 = time.perf_counter()
    base_task = "Isaac-Velocity-Rough-Unitree-Go2-v0"
    env_cfg = UnitreeGo2RoughEnvCfg()
    agent_cfg = UnitreeGo2RoughPPORunnerCfg()

    env_cfg.scene.num_envs = int(args_cli.num_envs)
    env_cfg.commands.base_velocity.class_type = PivotAwareVelocityCommand
    env_cfg.commands.base_velocity.ranges.lin_vel_x = (-0.65, 1.85)
    env_cfg.commands.base_velocity.ranges.lin_vel_y = (-0.40, 0.40)
    env_cfg.commands.base_velocity.ranges.ang_vel_z = (-1.45, 1.45)
    env_cfg.commands.base_velocity.rel_heading_envs = 0.18
    env_cfg.commands.base_velocity.rel_standing_envs = 0.05

    env_cfg.scene.terrain.terrain_generator.sub_terrains["boxes"].grid_height_range = (0.025, 0.12)
    env_cfg.scene.terrain.terrain_generator.sub_terrains["random_rough"].noise_range = (0.015, 0.07)
    env_cfg.events.physics_material.params["static_friction_range"] = (0.75, 0.95)
    env_cfg.events.physics_material.params["dynamic_friction_range"] = (0.55, 0.75)

    env_cfg.rewards.track_lin_vel_xy_exp.weight = 1.90
    env_cfg.rewards.track_ang_vel_z_exp.weight = 1.35
    env_cfg.rewards.feet_air_time.func = feet_air_time_with_yaw
    env_cfg.rewards.feet_air_time.params["threshold"] = 0.24
    env_cfg.rewards.feet_air_time.weight = 0.18

    agent_cfg.algorithm.learning_rate = 2.0e-4
    env_cfg.seed = 42
    agent_cfg.seed = 42
    env_cfg.log_dir = str(log_root)

    env = gym.make(base_task, cfg=env_cfg)
    vec_env = RslRlVecEnvWrapper(env, clip_actions=agent_cfg.clip_actions)
    runner = OnPolicyRunner(vec_env, agent_cfg.to_dict(), log_dir=str(log_root), device=agent_cfg.device)

    warm_candidates = [
        poc_dir / "results" / "rsl_rl_rough" / "model_179.pt",
        pol_dir / "nvidia_raw_rsl_rl.pt",
    ]
    used_ckpt = None
    for ck_path in warm_candidates:
        if ck_path.is_file():
            used_ckpt = ck_path
            print(f"[Pivot-RL] Warm-starting from {ck_path}", flush=True)
            raw_ck = torch.load(str(ck_path), map_location=agent_cfg.device, weights_only=False)
            if "model_state_dict" in raw_ck:
                runner.alg.policy.load_state_dict(raw_ck["model_state_dict"], strict=False)
            else:
                pol_sd = runner.alg.policy.state_dict()
                for k, v in raw_ck.get("actor_state_dict", {}).items():
                    if k.startswith("mlp."):
                        ak = "actor." + k[len("mlp."):]
                        if ak in pol_sd and pol_sd[ak].shape == v.shape:
                            pol_sd[ak] = v
                for k, v in raw_ck.get("critic_state_dict", {}).items():
                    if k.startswith("mlp."):
                        ck_name = "critic." + k[len("mlp."):]
                        if ck_name in pol_sd and pol_sd[ck_name].shape == v.shape:
                            pol_sd[ck_name] = v
                runner.alg.policy.load_state_dict(pol_sd, strict=True)
            with torch.no_grad():
                for p_name, param in runner.alg.policy.named_parameters():
                    if "std" in p_name:
                        param.fill_(0.22)
            break

    runner.learn(num_learning_iterations=int(args_cli.iters), init_at_random_ep_len=True)

    dst_pt = pol_dir / "policy_rough_pivot.pt"
    pol_cpu_sd = {k: v.detach().cpu() for k, v in runner.alg.policy.state_dict().items() if k.startswith("actor.")}
    in_dim = export_clean_mlp_jit(pol_cpu_sd, dst_pt)

    elapsed = round(time.perf_counter() - t0, 2)
    meta = {
        "mode": "rough_pivot",
        "obs_dim": in_dim,
        "num_envs": env_cfg.scene.num_envs,
        "warm_start": str(used_ckpt),
        "iterations": int(args_cli.iters),
        "train_elapsed_s": elapsed,
        "exported_pt": str(dst_pt),
    }
    meta_path = poc_dir / "results" / "poc_train_pivot_rough.json"
    meta_path.write_text(json.dumps(meta, indent=2), encoding="utf-8")
    print(f"[Pivot-RL] DONE in {elapsed:.1f}s -> {dst_pt} (obs_dim={in_dim})", flush=True)
    env.close()


if __name__ == "__main__":
    main()
    simulation_app.close()
