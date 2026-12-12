"""PoC-02 Step A: Warm-Start High-Speed PPO Fine-Tuning in Local Isaac Lab v2.3.2 (RTX 5060 Ti 8GB).

Warm-starts from official NVIDIA Isaac Lab Go2 checkpoints and expands velocity tracking ranges:
  1. flat  (48-D obs):  nvidia_flat_raw_rsl_rl.pt -> lin_vel_x=(-0.6, 2.7) m/s -> policy_flat_sprint.pt
  2. rough (235-D obs): nvidia_raw_rsl_rl.pt      -> lin_vel_x=(-0.6, 1.85) m/s -> policy_rough_fast.pt
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import time
from pathlib import Path

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser()
parser.add_argument("--mode", choices=("flat", "rough"), required=True)
parser.add_argument("--num-envs", type=int, default=0)
parser.add_argument("--iters", type=int, default=180)
AppLauncher.add_app_launcher_args(parser)
args_cli, hydra_args = parser.parse_known_args()
sys.argv = [sys.argv[0]] + hydra_args

app_launcher = AppLauncher(args_cli)
simulation_app = app_launcher.app

import torch  # noqa: E402
import torch.utils._pytree as _pt  # noqa: E402

# Runtime compatibility shim for tensordict on Isaac Sim 5.1 bundled torch 2.7.0+cu128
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
from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper  # noqa: E402
from isaaclab_tasks.manager_based.locomotion.velocity.config.go2.agents.rsl_rl_ppo_cfg import (  # noqa: E402
    UnitreeGo2FlatPPORunnerCfg,
    UnitreeGo2RoughPPORunnerCfg,
)
from isaaclab_tasks.manager_based.locomotion.velocity.config.go2.flat_env_cfg import (  # noqa: E402
    UnitreeGo2FlatEnvCfg,
)
from isaaclab_tasks.manager_based.locomotion.velocity.config.go2.rough_env_cfg import (  # noqa: E402
    UnitreeGo2RoughEnvCfg,
)

torch.backends.cuda.matmul.allow_tf32 = True
torch.backends.cudnn.allow_tf32 = True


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


def main():
    poc_dir = Path(__file__).resolve().parent
    pol_dir = poc_dir / "policies"
    log_root = poc_dir / "results" / f"rsl_rl_{args_cli.mode}"
    pol_dir.mkdir(parents=True, exist_ok=True)
    log_root.mkdir(parents=True, exist_ok=True)

    t0 = time.perf_counter()
    if args_cli.mode == "flat":
        base_task = "Isaac-Velocity-Flat-Unitree-Go2-v0"
        env_cfg = UnitreeGo2FlatEnvCfg()
        agent_cfg = UnitreeGo2FlatPPORunnerCfg()
        env_cfg.scene.num_envs = args_cli.num_envs or 1536
        env_cfg.commands.base_velocity.ranges.lin_vel_x = (-0.6, 2.7)
        env_cfg.commands.base_velocity.ranges.lin_vel_y = (-0.5, 0.5)
        env_cfg.commands.base_velocity.ranges.ang_vel_z = (-1.4, 1.4)
        env_cfg.commands.base_velocity.rel_heading_envs = 0.20
        env_cfg.commands.base_velocity.rel_standing_envs = 0.06
        env_cfg.rewards.track_lin_vel_xy_exp.weight = 2.2
        env_cfg.rewards.track_ang_vel_z_exp.weight = 1.0
        agent_cfg.algorithm.learning_rate = 3.0e-4
        pretrained_path = pol_dir / "nvidia_flat_raw_rsl_rl.pt"
        out_name = "policy_flat_sprint.pt"
    else:
        base_task = "Isaac-Velocity-Rough-Unitree-Go2-v0"
        env_cfg = UnitreeGo2RoughEnvCfg()
        agent_cfg = UnitreeGo2RoughPPORunnerCfg()
        env_cfg.scene.num_envs = args_cli.num_envs or 1024
        env_cfg.commands.base_velocity.ranges.lin_vel_x = (-0.6, 1.85)
        env_cfg.commands.base_velocity.ranges.lin_vel_y = (-0.4, 0.4)
        env_cfg.commands.base_velocity.ranges.ang_vel_z = (-1.2, 1.2)
        env_cfg.commands.base_velocity.rel_heading_envs = 0.25
        env_cfg.commands.base_velocity.rel_standing_envs = 0.06
        env_cfg.scene.terrain.terrain_generator.sub_terrains["boxes"].grid_height_range = (0.025, 0.12)
        env_cfg.scene.terrain.terrain_generator.sub_terrains["random_rough"].noise_range = (0.015, 0.07)
        env_cfg.rewards.track_lin_vel_xy_exp.weight = 2.0
        env_cfg.rewards.track_ang_vel_z_exp.weight = 1.0
        agent_cfg.algorithm.learning_rate = 3.0e-4
        pretrained_path = pol_dir / "nvidia_raw_rsl_rl.pt"
        out_name = "policy_rough_fast.pt"

    env_cfg.seed = 42
    agent_cfg.seed = 42
    env_cfg.log_dir = str(log_root)

    env = gym.make(base_task, cfg=env_cfg)
    vec_env = RslRlVecEnvWrapper(env, clip_actions=agent_cfg.clip_actions)
    runner = OnPolicyRunner(vec_env, agent_cfg.to_dict(), log_dir=str(log_root), device=agent_cfg.device)

    resumed = False
    if pretrained_path.is_file():
        print(f"[PoC-02 Train] Warm-starting from {pretrained_path}", flush=True)
        raw_ck = torch.load(str(pretrained_path), map_location=agent_cfg.device, weights_only=False)
        pol_sd = runner.alg.policy.state_dict()
        if "model_state_dict" in raw_ck:
            runner.alg.policy.load_state_dict(raw_ck["model_state_dict"], strict=False)
        else:
            new_sd = {}
            for k, v in raw_ck.get("actor_state_dict", {}).items():
                if k.startswith("mlp."):
                    ak = "actor." + k[len("mlp."):]
                    if ak in pol_sd and pol_sd[ak].shape == v.shape:
                        new_sd[ak] = v
            for k, v in raw_ck.get("critic_state_dict", {}).items():
                if k.startswith("mlp."):
                    ck_name = "critic." + k[len("mlp."):]
                    if ck_name in pol_sd and pol_sd[ck_name].shape == v.shape:
                        new_sd[ck_name] = v
            print(f"[PoC-02 Train] Transferred {len(new_sd)} pretrained MLP tensors into ActorCritic!", flush=True)
            pol_sd.update(new_sd)
            runner.alg.policy.load_state_dict(pol_sd, strict=True)
        with torch.no_grad():
            for p_name, param in runner.alg.policy.named_parameters():
                if "std" in p_name:
                    param.fill_(0.28)
        resumed = True

    runner.learn(num_learning_iterations=args_cli.iters, init_at_random_ep_len=True)

    dst_pt = pol_dir / out_name
    pol_cpu_sd = {k: v.detach().cpu() for k, v in runner.alg.policy.state_dict().items() if k.startswith("actor.")}
    in_dim = export_clean_mlp_jit(pol_cpu_sd, dst_pt)

    elapsed = round(time.perf_counter() - t0, 2)
    meta = {
        "mode": args_cli.mode,
        "obs_dim": in_dim,
        "num_envs": env_cfg.scene.num_envs,
        "resumed_pretrained": resumed,
        "iterations": args_cli.iters,
        "train_elapsed_s": elapsed,
        "exported_pt": str(dst_pt),
    }
    (poc_dir / "results" / f"poc_02_train_{args_cli.mode}.json").write_text(
        json.dumps(meta, indent=2), encoding="utf-8"
    )
    print(f"[PoC-02 Train] Exported {dst_pt} (obs_dim={in_dim}) in {elapsed}s", flush=True)
    env.close()


if __name__ == "__main__":
    main()
    simulation_app.close()
