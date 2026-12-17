"""Plan B: version3-Matched RL Fine-Tuning for Unitree Go2 (235-D -> 12-D).

Targets exact version3 physical and operational requirements:
  - Friction domain randomization (0.35..1.20 static / 0.35..1.10 dynamic) covering version3 0.5/0.5 floor
  - Terrain mix including pure flat (15%) + sharp vertical boxes/stairs up to 0.155 m (for 14 cm depth_z_min)
  - Reduced height_scan noise (±0.02 m) for crisp step-edge perception in Isaac Sim
  - V3MatchedVelocityCommand: 10% stand, 25% pure in-place pivot, 15% slow back/diag, 10% lateral, 50% general
  - Rewards fixing all 3 UnitreeGo2RoughEnvCfg gaps:
      * feet_air_time_with_yaw (active on linear OR yaw command)
      * flat_orientation_l2 (-1.20 default) to protect Depth sensor (up_z >= 0.97)
      * undesired_contacts (-1.0 default) on thighs & calves to avoid shin catching on 10-14 cm steps
      * stand_still_joint_deviation (-0.25) for calm stops

Always runs with GUI viewport visible unless --headless is explicitly passed.
"""

from __future__ import annotations

import argparse
from collections.abc import Sequence
import json
import sys
import time
from pathlib import Path

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser(description="Train version3-matched Go2 235-D RL policy")
parser.add_argument("--num-envs", type=int, default=1536)
parser.add_argument("--iters", type=int, default=500)
parser.add_argument("--save-interval", type=int, default=100)
parser.add_argument("--render-interval", type=int, default=12, help="Physics steps per GUI render frame (4=50Hz, 12=16.7Hz)")
parser.add_argument("--warm-start", choices=("model1499", "hybrid", "none"), default="model1499")
parser.add_argument("--resume", default="", help="Path to an rsl_rl checkpoint (.pt) to resume from")
parser.add_argument("--lr", type=float, default=2.5e-4)
parser.add_argument("--init-std", type=float, default=0.28)
parser.add_argument("--flat-ori-weight", type=float, default=-1.20)
parser.add_argument("--undesired-weight", type=float, default=-1.00)
parser.add_argument("--air-time-weight", type=float, default=0.25)
parser.add_argument("--lin-vel-weight", type=float, default=1.85)
parser.add_argument("--lin-vel-std", type=float, default=0.50)
parser.add_argument("--ang-vel-weight", type=float, default=1.40)
parser.add_argument("--no-curriculum", action="store_true", help="Disable terrain level curriculum so robots train on full box/stair heights every iter")
parser.add_argument("--min-step-h", type=float, default=0.03, help="Min box/stair height [m]")
parser.add_argument("--max-step-h", type=float, default=0.155, help="Max box/stair height [m]")
parser.add_argument("--run-name", default="v3_matched_r1")
parser.add_argument("--out-pt", default="")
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

import isaaclab.terrains as terrain_gen  # noqa: E402
import isaaclab_tasks  # noqa: F401, E402
import isaaclab_tasks.manager_based.locomotion.velocity.mdp as mdp  # noqa: E402
from isaaclab.envs.mdp.commands.velocity_command import UniformVelocityCommand  # noqa: E402
from isaaclab.managers import RewardTermCfg as RewTerm  # noqa: E402
from isaaclab.managers import SceneEntityCfg  # noqa: E402
from isaaclab.sensors import ContactSensor  # noqa: E402
from isaaclab.utils.noise import AdditiveUniformNoiseCfg as Unoise  # noqa: E402
from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper  # noqa: E402
from isaaclab_tasks.manager_based.locomotion.velocity.config.go2.agents.rsl_rl_ppo_cfg import (  # noqa: E402
    UnitreeGo2RoughPPORunnerCfg,
)
from isaaclab_tasks.manager_based.locomotion.velocity.config.go2.rough_env_cfg import (  # noqa: E402
    UnitreeGo2RoughEnvCfg,
)

torch.backends.cuda.matmul.allow_tf32 = True
torch.backends.cudnn.allow_tf32 = True


class V3MatchedVelocityCommand(UniformVelocityCommand):
    """Command distribution matched to version3 DWA + Nav2 + SCAN/DEAD_END operations.

    Non-standing environments (90%) are explicitly allocated as:
      - 25% Pure in-place pivot:   vx ~ U(-0.02, 0.02), vy = 0, |wz| ~ U(0.45, 1.15)
      - 15% Slow back / diagonal:  vx ~ U(-0.45, -0.12), vy ~ U(-0.35, 0.35), wz ~ U(-0.85, 0.85)
      - 10% Pure lateral sidestep: vx ~ U(-0.04, 0.04), |vy| ~ U(0.20, 0.40), wz ~ U(-0.15, 0.15)
      - 50% General fwd/lat/turn:  vx ~ U(0.15, 1.20), vy ~ U(-0.35, 0.35), wz ~ U(-1.05, 1.05)
    """

    def _resample_command(self, env_ids: Sequence[int]) -> None:
        super()._resample_command(env_ids)
        n = len(env_ids)
        if n == 0:
            return
        ids_t = torch.as_tensor(env_ids, device=self.device, dtype=torch.long)
        moving_mask = ~self.is_standing_env[ids_t]
        if not torch.any(moving_mask):
            return

        mov_ids = ids_t[moving_mask]
        m_all = int(mov_ids.numel())
        u = torch.rand(m_all, device=self.device)

        # 1) Pure in-place pivot (25%)
        piv_ids = mov_ids[u < 0.25]
        if piv_ids.numel() > 0:
            m = int(piv_ids.numel())
            self.is_heading_env[piv_ids] = False
            self.vel_command_b[piv_ids, 0] = (torch.rand(m, device=self.device) - 0.5) * 0.04
            self.vel_command_b[piv_ids, 1] = 0.0
            signs = torch.where(torch.rand(m, device=self.device) < 0.5, -1.0, 1.0)
            mags = 0.45 + torch.rand(m, device=self.device) * 0.70
            self.vel_command_b[piv_ids, 2] = signs * mags

        # 2) Slow backward & diagonal retreat (15%)
        back_ids = mov_ids[(u >= 0.25) & (u < 0.40)]
        if back_ids.numel() > 0:
            m = int(back_ids.numel())
            self.is_heading_env[back_ids] = False
            self.vel_command_b[back_ids, 0] = -0.45 + torch.rand(m, device=self.device) * 0.33
            self.vel_command_b[back_ids, 1] = (torch.rand(m, device=self.device) * 2.0 - 1.0) * 0.35
            self.vel_command_b[back_ids, 2] = (torch.rand(m, device=self.device) * 2.0 - 1.0) * 0.85

        # 3) Pure lateral sidestep (10%)
        lat_ids = mov_ids[(u >= 0.40) & (u < 0.50)]
        if lat_ids.numel() > 0:
            m = int(lat_ids.numel())
            self.is_heading_env[lat_ids] = False
            self.vel_command_b[lat_ids, 0] = (torch.rand(m, device=self.device) - 0.5) * 0.08
            signs = torch.where(torch.rand(m, device=self.device) < 0.5, -1.0, 1.0)
            self.vel_command_b[lat_ids, 1] = signs * (0.20 + torch.rand(m, device=self.device) * 0.20)
            self.vel_command_b[lat_ids, 2] = (torch.rand(m, device=self.device) * 2.0 - 1.0) * 0.15

        # 4) General forward / cornering / approach (50%)
        fwd_ids = mov_ids[u >= 0.50]
        if fwd_ids.numel() > 0:
            m = int(fwd_ids.numel())
            self.vel_command_b[fwd_ids, 0] = 0.15 + torch.rand(m, device=self.device) * 1.05
            self.vel_command_b[fwd_ids, 1] = (torch.rand(m, device=self.device) * 2.0 - 1.0) * 0.35
            self.vel_command_b[fwd_ids, 2] = (torch.rand(m, device=self.device) * 2.0 - 1.0) * 1.05


def feet_air_time_with_yaw(
    env, command_name: str, sensor_cfg: SceneEntityCfg, threshold: float
) -> torch.Tensor:
    """Rewards crisp foot swing clearance during linear locomotion AND pure yaw rotation."""
    contact_sensor: ContactSensor = env.scene.sensors[sensor_cfg.name]
    first_contact = contact_sensor.compute_first_contact(env.step_dt)[:, sensor_cfg.body_ids]
    last_air_time = contact_sensor.data.last_air_time[:, sensor_cfg.body_ids]
    reward = torch.sum((last_air_time - threshold) * first_contact, dim=1)
    cmd = env.command_manager.get_command(command_name)
    active = (torch.norm(cmd[:, :2], dim=1) > 0.08) | (torch.abs(cmd[:, 2]) > 0.20)
    return reward * active.float()


def stand_still_joint_deviation(env, command_name: str, asset_cfg: SceneEntityCfg) -> torch.Tensor:
    """Penalizes deviation from default joint pose when commanded velocity is near zero."""
    asset = env.scene[asset_cfg.name]
    cmd = env.command_manager.get_command(command_name)
    standing = (torch.norm(cmd[:, :2], dim=1) < 0.05) & (torch.abs(cmd[:, 2]) < 0.05)
    diff = asset.data.joint_pos[:, asset_cfg.joint_ids] - asset.data.default_joint_pos[:, asset_cfg.joint_ids]
    return torch.sum(torch.abs(diff), dim=1) * standing.float()


def export_clean_mlp_jit(actor_sd: dict, dst_path: Path) -> int:
    keys = sorted(
        [k for k in actor_sd if k.endswith(".weight") and actor_sd[k].ndim == 2 and "critic" not in k],
        key=lambda x: int([p for p in x.split(".") if p.isdigit()][0]),
    )
    layers = []
    for k in keys:
        w = actor_sd[k].detach().cpu()
        b = actor_sd[k[:-6] + "bias"].detach().cpu()
        lin = torch.nn.Linear(w.shape[1], w.shape[0])
        lin.weight.data, lin.bias.data = w.clone(), b.clone()
        layers += [lin, torch.nn.ELU()]
    net = torch.nn.Sequential(*layers[:-1]).eval()
    in_dim = net[0].in_features
    traced = torch.jit.trace(net, torch.zeros(1, in_dim))
    dst_path.parent.mkdir(parents=True, exist_ok=True)
    torch.jit.save(traced, str(dst_path))
    return in_dim


def load_warm_start(runner: OnPolicyRunner, device: str, repo_dir: Path, pkg_dir: Path) -> str:
    if args_cli.resume:
        ck_path = Path(args_cli.resume).resolve()
        print(f"[V3-RL] Resuming from checkpoint: {ck_path}", flush=True)
        raw = torch.load(str(ck_path), map_location=device, weights_only=False)
        runner.alg.policy.load_state_dict(raw["model_state_dict"], strict=True)
        with torch.no_grad():
            for p_name, param in runner.alg.policy.named_parameters():
                if "std" in p_name:
                    param.fill_(float(args_cli.init_std))
        return f"resume:{ck_path}"

    if args_cli.warm_start == "none":
        print("[V3-RL] Training from scratch (no warm-start)", flush=True)
        return "none"

    m1499 = repo_dir / "isaacpjt" / "policies" / "go2" / "rough_2026" / "model_1499.pt"
    raw1499 = torch.load(str(m1499), map_location=device, weights_only=False)
    pol_sd = runner.alg.policy.state_dict()
    loaded = 0

    if args_cli.warm_start == "model1499":
        for k, v in raw1499["actor_state_dict"].items():
            if k.startswith("mlp."):
                ak = "actor." + k[len("mlp."):]
                if ak in pol_sd and pol_sd[ak].shape == v.shape:
                    pol_sd[ak] = v.to(device)
                    loaded += 1
        for k, v in raw1499["critic_state_dict"].items():
            if k.startswith("mlp."):
                ck = "critic." + k[len("mlp."):]
                if ck in pol_sd and pol_sd[ck].shape == v.shape:
                    pol_sd[ck] = v.to(device)
                    loaded += 1
        runner.alg.policy.load_state_dict(pol_sd, strict=True)
        src_desc = f"model1499:{m1499} ({loaded} tensors)"
    else:
        # hybrid: Actor from policy_rough_fast.pt + Critic from model_1499.pt
        rf_path = pkg_dir / "policies" / "policy_rough_fast.pt"
        jit_sd = torch.jit.load(str(rf_path), map_location=device).state_dict()
        for k, v in jit_sd.items():
            ak = "actor." + k
            if ak in pol_sd and pol_sd[ak].shape == v.shape:
                pol_sd[ak] = v.to(device)
                loaded += 1
        for k, v in raw1499["critic_state_dict"].items():
            if k.startswith("mlp."):
                ck = "critic." + k[len("mlp."):]
                if ck in pol_sd and pol_sd[ck].shape == v.shape:
                    pol_sd[ck] = v.to(device)
                    loaded += 1
        runner.alg.policy.load_state_dict(pol_sd, strict=True)
        src_desc = f"hybrid:{rf_path}+{m1499} ({loaded} tensors)"

    with torch.no_grad():
        for p_name, param in runner.alg.policy.named_parameters():
            if "std" in p_name:
                param.fill_(float(args_cli.init_std))
    print(f"[V3-RL] Warm-start loaded: {src_desc} (init_std={args_cli.init_std})", flush=True)
    return src_desc


def main() -> None:
    script_dir = Path(__file__).resolve().parent
    pkg_dir = script_dir.parent
    repo_dir = pkg_dir.parent
    pol_dir = pkg_dir / "policies"
    log_root = pkg_dir / "results" / "rsl_rl_runs" / args_cli.run_name
    pol_dir.mkdir(parents=True, exist_ok=True)
    log_root.mkdir(parents=True, exist_ok=True)

    t0 = time.perf_counter()
    env_cfg = UnitreeGo2RoughEnvCfg()
    agent_cfg = UnitreeGo2RoughPPORunnerCfg()

    # Scene & GUI viewer
    env_cfg.scene.num_envs = int(args_cli.num_envs)
    env_cfg.sim.render_interval = int(args_cli.render_interval)
    env_cfg.viewer.eye = (4.5, 4.5, 3.2)
    env_cfg.viewer.lookat = (0.0, 0.0, 0.3)
    env_cfg.viewer.origin_type = "env"
    env_cfg.viewer.env_index = 0

    # Terrain tailored to version3 hospital (flat + vertical boxes/stairs + rubble)
    min_h = float(args_cli.min_step_h)
    max_h = float(args_cli.max_step_h)
    tg = env_cfg.scene.terrain.terrain_generator
    tg.sub_terrains = {
        "flat": terrain_gen.MeshPlaneTerrainCfg(proportion=0.15),
        "boxes": terrain_gen.MeshRandomGridTerrainCfg(
            proportion=0.30,
            grid_width=0.35,
            grid_height_range=(min_h, max_h),
            platform_width=2.0,
        ),
        "pyramid_stairs": terrain_gen.MeshPyramidStairsTerrainCfg(
            proportion=0.20,
            step_height_range=(min_h, max_h),
            step_width=0.30,
            platform_width=3.0,
            border_width=1.0,
            holes=False,
        ),
        "pyramid_stairs_inv": terrain_gen.MeshInvertedPyramidStairsTerrainCfg(
            proportion=0.15,
            step_height_range=(min_h, max_h),
            step_width=0.30,
            platform_width=3.0,
            border_width=1.0,
            holes=False,
        ),
        "random_rough": terrain_gen.HfRandomUniformTerrainCfg(
            proportion=0.15,
            noise_range=(0.015, 0.08),
            noise_step=0.01,
            border_width=0.25,
        ),
        "hf_pyramid_slope": terrain_gen.HfPyramidSlopedTerrainCfg(
            proportion=0.05,
            slope_range=(0.0, 0.25),
            platform_width=2.0,
            border_width=0.25,
        ),
    }
    if args_cli.no_curriculum:
        env_cfg.curriculum.terrain_levels = None
        tg.curriculum = False
        env_cfg.scene.terrain.max_init_terrain_level = None
    else:
        env_cfg.scene.terrain.max_init_terrain_level = 8

    # Friction randomization covering version3 low-friction 0.5/0.5 floor
    env_cfg.events.physics_material.params["static_friction_range"] = (0.35, 1.20)
    env_cfg.events.physics_material.params["dynamic_friction_range"] = (0.35, 1.10)

    # Sharper height_scan perception for 10-14 cm box edges (default ±0.10 m washed out 10 cm boxes)
    env_cfg.observations.policy.height_scan.noise = Unoise(n_min=-0.02, n_max=0.02)

    # version3-matched velocity command sampler
    cmd_cfg = env_cfg.commands.base_velocity
    cmd_cfg.class_type = V3MatchedVelocityCommand
    cmd_cfg.resampling_time_range = (3.5, 6.0)
    cmd_cfg.ranges.lin_vel_x = (-0.50, 1.25)
    cmd_cfg.ranges.lin_vel_y = (-0.40, 0.40)
    cmd_cfg.ranges.ang_vel_z = (-1.20, 1.20)
    cmd_cfg.rel_standing_envs = 0.10
    cmd_cfg.rel_heading_envs = 0.15

    # Rewards fixing all 3 UnitreeGo2RoughEnvCfg gaps
    env_cfg.rewards.track_lin_vel_xy_exp.weight = float(args_cli.lin_vel_weight)
    env_cfg.rewards.track_lin_vel_xy_exp.params["std"] = float(args_cli.lin_vel_std)
    env_cfg.rewards.track_ang_vel_z_exp.weight = float(args_cli.ang_vel_weight)
    env_cfg.rewards.feet_air_time.func = feet_air_time_with_yaw
    env_cfg.rewards.feet_air_time.params["threshold"] = 0.22
    env_cfg.rewards.feet_air_time.weight = float(args_cli.air_time_weight)
    env_cfg.rewards.flat_orientation_l2.weight = float(args_cli.flat_ori_weight)
    env_cfg.rewards.ang_vel_xy_l2.weight = -0.08
    env_cfg.rewards.action_rate_l2.weight = -0.015
    env_cfg.rewards.undesired_contacts = RewTerm(
        func=mdp.undesired_contacts,
        weight=float(args_cli.undesired_weight),
        params={
            "sensor_cfg": SceneEntityCfg("contact_forces", body_names=".*_thigh|.*_calf"),
            "threshold": 1.0,
        },
    )
    env_cfg.rewards.stand_still_joint_deviation = RewTerm(
        func=stand_still_joint_deviation,
        weight=-0.25,
        params={
            "command_name": "base_velocity",
            "asset_cfg": SceneEntityCfg("robot", joint_names=".*"),
        },
    )

    agent_cfg.save_interval = int(args_cli.save_interval)
    agent_cfg.algorithm.learning_rate = float(args_cli.lr)
    env_cfg.seed = 42
    agent_cfg.seed = 42
    env_cfg.log_dir = str(log_root)

    env = gym.make("Isaac-Velocity-Rough-Unitree-Go2-v0", cfg=env_cfg)
    vec_env = RslRlVecEnvWrapper(env, clip_actions=agent_cfg.clip_actions)
    runner = OnPolicyRunner(vec_env, agent_cfg.to_dict(), log_dir=str(log_root), device=agent_cfg.device)

    warm_desc = load_warm_start(runner, agent_cfg.device, repo_dir, pkg_dir)
    print(
        f"[V3-RL] Starting {args_cli.iters} iters | num_envs={args_cli.num_envs} | "
        f"render_interval={args_cli.render_interval} | lr={args_cli.lr} | "
        f"flat_ori={args_cli.flat_ori_weight} | undesired={args_cli.undesired_weight} | "
        f"air_time={args_cli.air_time_weight}",
        flush=True,
    )

    runner.learn(num_learning_iterations=int(args_cli.iters), init_at_random_ep_len=True)

    dst_pt = Path(args_cli.out_pt) if args_cli.out_pt else (pol_dir / "policy_v3_matched.pt")
    pol_cpu_sd = {k: v.detach().cpu() for k, v in runner.alg.policy.state_dict().items() if k.startswith("actor.")}
    in_dim = export_clean_mlp_jit(pol_cpu_sd, dst_pt)

    elapsed = round(time.perf_counter() - t0, 2)
    meta = {
        "run_name": args_cli.run_name,
        "obs_dim": in_dim,
        "num_envs": int(args_cli.num_envs),
        "iterations": int(args_cli.iters),
        "render_interval": int(args_cli.render_interval),
        "warm_start": warm_desc,
        "lr": float(args_cli.lr),
        "init_std": float(args_cli.init_std),
        "weights": {
            "lin_vel": float(args_cli.lin_vel_weight),
            "ang_vel": float(args_cli.ang_vel_weight),
            "air_time": float(args_cli.air_time_weight),
            "flat_ori": float(args_cli.flat_ori_weight),
            "undesired": float(args_cli.undesired_weight),
        },
        "train_elapsed_s": elapsed,
        "log_dir": str(log_root),
        "exported_pt": str(dst_pt),
    }
    meta_path = pkg_dir / "results" / f"{args_cli.run_name}_meta.json"
    meta_path.write_text(json.dumps(meta, indent=2, ensure_ascii=False), encoding="utf-8")
    print(f"[V3-RL] DONE in {elapsed:.1f}s -> {dst_pt} (obs_dim={in_dim})", flush=True)
    env.close()


if __name__ == "__main__":
    main()
    simulation_app.close()
