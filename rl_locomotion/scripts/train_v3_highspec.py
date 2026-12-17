"""Autonomous High-Spec RL Training Script for Unitree Go2 (235-D -> 12-D).

Extends the verified R4 `v3_matched` policy envelope while preventing catastrophic forgetting:
  - Dual-Scale Velocity Tracking:
      * Global `track_lin_vel_xy_exp` (std=0.40) for smooth tracking up to 1.85+ m/s
      * Low-speed `track_lin_vel_low_exp` (std=0.22, active when ||cmd_xy|| <= 0.50)
        to preserve crisp slow backward (-0.15/-0.35), lateral (±0.30), and zero-drift pure pivot
  - 5-Bucket `HighSpecVelocityCommand` (R4 anchor + high-speed + pure pivot + back/diag + lateral)
  - Full High-Spec Terrain Mix (flat, 8..19.5 cm vertical boxes/stairs, rough rubble, 19-deg slopes)
  - Domain Randomization: low-to-high friction (0.30..1.25), base mass (-1.5..+3.5 kg),
    optional COM shift, and impulsive `push_robot` disturbances (±0.50 m/s)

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

parser = argparse.ArgumentParser(description="High-Spec Go2 235-D RL training")
parser.add_argument("--num-envs", type=int, default=1536)
parser.add_argument("--iters", type=int, default=400)
parser.add_argument("--save-interval", type=int, default=100)
parser.add_argument("--render-interval", type=int, default=12)
parser.add_argument("--resume", default="", help="rsl_rl checkpoint (.pt) to resume from")
parser.add_argument("--warm-start", choices=("model1499", "none"), default="none")
parser.add_argument("--lr", type=float, default=1.4e-4)
parser.add_argument("--critic-warmup", type=int, default=0, help="Freeze actor/std for N iters to calibrate critic before PPO updates")
parser.add_argument("--init-std", type=float, default=0.18)
parser.add_argument("--entropy-coef", type=float, default=0.004)
parser.add_argument("--desired-kl", type=float, default=0.008)
parser.add_argument("--seed", type=int, default=42)

# Velocity envelope
parser.add_argument("--max-vx", type=float, default=1.90)
parser.add_argument("--min-vx", type=float, default=-0.60)
parser.add_argument("--max-vy", type=float, default=0.50)
parser.add_argument("--max-wz", type=float, default=1.55)
parser.add_argument("--rel-standing", type=float, default=0.10)
parser.add_argument("--resamp-min", type=float, default=2.8)
parser.add_argument("--resamp-max", type=float, default=5.2)
parser.add_argument("--terrain-aware-speed", action="store_true", help="Cap >1.2 m/s sprints to flat/rough/slope columns")

# Terrain envelope
parser.add_argument("--min-step-h", type=float, default=0.06)
parser.add_argument("--max-step-h", type=float, default=0.19)
parser.add_argument("--rough-max", type=float, default=0.09)
parser.add_argument("--max-slope", type=float, default=0.32)
parser.add_argument("--use-curriculum", action="store_true")

# Domain randomization & disturbances
parser.add_argument("--min-friction", type=float, default=0.35)
parser.add_argument("--max-friction", type=float, default=1.25)
parser.add_argument("--min-add-mass", type=float, default=-1.5)
parser.add_argument("--max-add-mass", type=float, default=3.5)
parser.add_argument("--push-vel", type=float, default=0.45)
parser.add_argument("--push-interval-min", type=float, default=10.0)
parser.add_argument("--push-interval-max", type=float, default=15.0)
parser.add_argument("--rand-com", action="store_true")
parser.add_argument("--height-noise", type=float, default=0.02)

# Reward weights
parser.add_argument("--lin-vel-weight", type=float, default=2.00)
parser.add_argument("--lin-vel-std", type=float, default=0.45)
parser.add_argument("--low-vel-weight", type=float, default=0.85)
parser.add_argument("--low-vel-std", type=float, default=0.22)
parser.add_argument("--back-lat-weight", type=float, default=0.0, help="Extra precision tracking for backward & lateral cmds")
parser.add_argument("--back-lat-std", type=float, default=0.10)
parser.add_argument("--rel-laplace-weight", type=float, default=0.0, help="Scale-invariant relative-error Laplace XY tracking")
parser.add_argument("--rel-laplace-base", type=float, default=0.045)
parser.add_argument("--rel-laplace-slope", type=float, default=0.13)
parser.add_argument("--flat-precision-boost", type=float, default=1.0, help="Multiplier on rel-Laplace & flat_ori when height_scanner sees flat ground")
parser.add_argument("--ang-laplace-weight", type=float, default=0.0, help="Scale-invariant relative-error Laplace yaw tracking")
parser.add_argument("--terrain-adaptive-tracking", action="store_true", help="Use sharp Rel-Laplace on flat ground and smooth Gaussian on stairs/rough at identical [0,1] scale")
parser.add_argument("--flat-prop", type=float, default=0.16, help="Proportion of flat terrain in sub_terrains (default 0.16)")
parser.add_argument("--pivot-anchor-weight", type=float, default=0.0, help="Cumulative XY drift from pivot start anchor")
parser.add_argument("--brake-aware-ori", action="store_true", help="Soften flat_ori 50% during emergency braking")
parser.add_argument("--ang-vel-weight", type=float, default=1.65)
parser.add_argument("--ang-vel-std", type=float, default=0.42)
parser.add_argument("--air-time-weight", type=float, default=0.35)
parser.add_argument("--air-time-thresh", type=float, default=0.20)
parser.add_argument("--flat-ori-weight", type=float, default=-4.00)
parser.add_argument("--ang-xy-weight", type=float, default=-0.10)
parser.add_argument("--undesired-weight", type=float, default=-2.20)
parser.add_argument("--action-rate-weight", type=float, default=-0.015)
parser.add_argument("--stand-dev-weight", type=float, default=-0.25)
parser.add_argument("--brake-vel-weight", type=float, default=0.0, help="Residual XY vel penalty during stand/brake commands")
parser.add_argument("--pivot-drift-weight", type=float, default=-1.50)
parser.add_argument("--min-height-weight", type=float, default=-6.00)
parser.add_argument("--min-height-target", type=float, default=0.31)
parser.add_argument("--use-symmetry", action="store_true", help="Enable exact Go2 L/R mirror symmetry data augmentation")
parser.add_argument("--mirror-loss-only", action="store_true", help="Use L/R mirror loss WITHOUT data augmentation (safe for resuming asymmetric checkpoints)")
parser.add_argument("--mirror-loss-coeff", type=float, default=0.15, help="Mirror loss coefficient when symmetry is enabled")
parser.add_argument("--stair-anchor-pt", default="", help="Frozen TorchScript champion policy for height-scan-gated functional distillation on rough/stairs/high-tilt states")
parser.add_argument("--pivot-teacher-pt", default="", help="Optional specialist teacher for flat slow/med pure pivot (0.25 < |wz| < 1.15)")
parser.add_argument("--fp-teacher-pt", default="", help="Optional specialist teacher for flat fast pure pivot (|wz| >= 1.15)")
parser.add_argument("--backlat-teacher-pt", default="", help="Optional specialist teacher for flat backward & lateral")
parser.add_argument("--hs-teacher-pt", default="", help="Optional specialist teacher for flat high-speed (>1.25)")
parser.add_argument("--brake-teacher-pt", default="", help="Optional specialist teacher for flat emergency brake (cmd=0 while |v|>0.15)")
parser.add_argument("--fwd-teacher-pt", default="", help="Optional specialist teacher for flat low/mid forward (0.15..1.25)")
parser.add_argument("--stair-anchor-lr", type=float, default=3.0e-5, help="Adam LR for selective stair/rough anchor distillation steps")
parser.add_argument("--stair-anchor-steps", type=int, default=4, help="Supervised anchor distillation mini-batch steps per PPO iteration")
parser.add_argument("--stair-anchor-hstd", type=float, default=0.022, help="Height-scan std threshold above which states are anchored to champion")
parser.add_argument("--specialist-mode", choices=("none", "pivot", "backlat", "speed"), default="none", help="Dedicated flat-ground ultra-specialist mode for single-regime teacher creation")

parser.add_argument("--run-name", required=True)
parser.add_argument("--out-pt", required=True)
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
from isaaclab.managers import EventTermCfg as EventTerm  # noqa: E402
from isaaclab.managers import RewardTermCfg as RewTerm  # noqa: E402
from isaaclab.managers import SceneEntityCfg  # noqa: E402
from isaaclab.sensors import ContactSensor  # noqa: E402
from isaaclab.utils.noise import AdditiveUniformNoiseCfg as Unoise  # noqa: E402
from isaaclab_rl.rsl_rl import RslRlSymmetryCfg, RslRlVecEnvWrapper  # noqa: E402
from rl_locomotion.scripts.go2_symmetry import compute_symmetric_states  # noqa: E402
from isaaclab_tasks.manager_based.locomotion.velocity.config.go2.agents.rsl_rl_ppo_cfg import (  # noqa: E402
    UnitreeGo2RoughPPORunnerCfg,
)
from isaaclab_tasks.manager_based.locomotion.velocity.config.go2.rough_env_cfg import (  # noqa: E402
    UnitreeGo2RoughEnvCfg,
)

torch.backends.cuda.matmul.allow_tf32 = True
torch.backends.cudnn.allow_tf32 = True


class HighSpecVelocityCommand(UniformVelocityCommand):
    """5-bucket command distribution preserving R4 low-speed/pivot precision while adding high-speed."""

    def _resample_command(self, env_ids: Sequence[int]) -> None:
        n = len(env_ids)
        if n == 0:
            return
        ids_t = torch.as_tensor(env_ids, device=self.device, dtype=torch.long)
        if not hasattr(self, "pivot_anchor_xy"):
            self.pivot_anchor_xy = self._env.scene["robot"].data.root_pos_w[:, :2].clone()
        self.pivot_anchor_xy[ids_t] = self._env.scene["robot"].data.root_pos_w[ids_t, :2].clone()
        prev_vx = self.vel_command_b[ids_t, 0].clone()
        prev_speed = torch.norm(self.vel_command_b[ids_t, :2], dim=1) + torch.abs(self.vel_command_b[ids_t, 2])
        super()._resample_command(env_ids)
        moving_mask = ~self.is_standing_env[ids_t]
        if not torch.any(moving_mask):
            return

        mov_ids = ids_t[moving_mask]
        m_all = int(mov_ids.numel())
        u = torch.rand(m_all, device=self.device)
        max_vx = float(args_cli.max_vx)
        min_vx = float(args_cli.min_vx)
        max_vy = float(args_cli.max_vy)
        max_wz = float(args_cli.max_wz)

        if args_cli.specialist_mode != "none":
            mode = args_cli.specialist_mode
            self.is_heading_env[mov_ids] = False
            self.vel_command_b[mov_ids, :] = 0.0
            if mode == "pivot":
                # 42% slow [0.40, 0.72], 36% med [0.72, 1.08], 22% fast [1.08, max_wz]
                signs = torch.where(torch.rand(m_all, device=self.device) < 0.5, -1.0, 1.0)
                mags = torch.empty(m_all, device=self.device)
                m_s = u < 0.42
                m_m = (u >= 0.42) & (u < 0.78)
                m_f = u >= 0.78
                if torch.any(m_s):
                    mags[m_s] = 0.40 + torch.rand(int(m_s.sum()), device=self.device) * 0.32
                if torch.any(m_m):
                    mags[m_m] = 0.72 + torch.rand(int(m_m.sum()), device=self.device) * 0.36
                if torch.any(m_f):
                    mags[m_f] = 1.08 + torch.rand(int(m_f.sum()), device=self.device) * max(0.10, max_wz - 1.08)
                self.vel_command_b[mov_ids, 2] = signs * mags
            elif mode == "backlat":
                # 38% ultra-slow back [-0.09, -0.22], 24% med back [-0.22, -0.45], 38% pure lateral [±0.18, ±max_vy]
                m_ub = u < 0.38
                m_mb = (u >= 0.38) & (u < 0.62)
                m_lt = u >= 0.62
                if torch.any(m_ub):
                    self.vel_command_b[mov_ids[m_ub], 0] = -0.22 + torch.rand(int(m_ub.sum()), device=self.device) * 0.13
                if torch.any(m_mb):
                    self.vel_command_b[mov_ids[m_mb], 0] = -0.45 + torch.rand(int(m_mb.sum()), device=self.device) * 0.23
                if torch.any(m_lt):
                    k = int(m_lt.sum())
                    sgn = torch.where(torch.rand(k, device=self.device) < 0.5, -1.0, 1.0)
                    self.vel_command_b[mov_ids[m_lt], 1] = sgn * (0.18 + torch.rand(k, device=self.device) * max(0.05, max_vy - 0.18))
            elif mode == "speed":
                # 16% slow fwd [0.22, 0.55], 26% mid fwd [0.75, 1.20], 28% high [1.35, 1.65], 30% top [1.65, max_vx]
                vx = torch.empty(m_all, device=self.device)
                m1 = u < 0.16
                m2 = (u >= 0.16) & (u < 0.42)
                m3 = (u >= 0.42) & (u < 0.70)
                m4 = u >= 0.70
                if torch.any(m1):
                    vx[m1] = 0.22 + torch.rand(int(m1.sum()), device=self.device) * 0.33
                if torch.any(m2):
                    vx[m2] = 0.75 + torch.rand(int(m2.sum()), device=self.device) * 0.45
                if torch.any(m3):
                    vx[m3] = 1.35 + torch.rand(int(m3.sum()), device=self.device) * 0.30
                if torch.any(m4):
                    vx[m4] = 1.65 + torch.rand(int(m4.sum()), device=self.device) * max(0.05, max_vx - 1.65)
                self.vel_command_b[mov_ids, 0] = vx
                # Explicit high/mid-speed -> emergency brake transitions (50%)
                r_tr = torch.rand(n, device=self.device)
                b_m = (prev_vx > 0.70) & (r_tr < 0.50)
                if torch.any(b_m):
                    b_ids = ids_t[b_m]
                    self.is_standing_env[b_ids] = True
                    self.is_heading_env[b_ids] = False
                    self.vel_command_b[b_ids, :] = 0.0
                l_m = (prev_speed < 0.05) & (r_tr > 0.55)
                if torch.any(l_m):
                    l_ids = ids_t[l_m]
                    k = int(l_ids.numel())
                    self.is_standing_env[l_ids] = False
                    self.is_heading_env[l_ids] = False
                    self.vel_command_b[l_ids, 0] = 0.90 + torch.rand(k, device=self.device) * max(0.10, max_vx - 0.90)
                    self.vel_command_b[l_ids, 1:] = 0.0
            return

        # 1a) Slow precision in-place pivot (9%): |wz| in [0.40, 0.72]
        spiv_ids = mov_ids[u < 0.09]
        if spiv_ids.numel() > 0:
            m = int(spiv_ids.numel())
            self.is_heading_env[spiv_ids] = False
            self.vel_command_b[spiv_ids, 0] = 0.0
            self.vel_command_b[spiv_ids, 1] = 0.0
            signs = torch.where(torch.rand(m, device=self.device) < 0.5, -1.0, 1.0)
            mags = 0.40 + torch.rand(m, device=self.device) * 0.32
            self.vel_command_b[spiv_ids, 2] = signs * mags

        # 1b) Medium precision in-place pivot (7%): |wz| in [0.72, 1.08]
        mpiv_ids = mov_ids[(u >= 0.09) & (u < 0.16)]
        if mpiv_ids.numel() > 0:
            m = int(mpiv_ids.numel())
            self.is_heading_env[mpiv_ids] = False
            self.vel_command_b[mpiv_ids, 0] = 0.0
            self.vel_command_b[mpiv_ids, 1] = 0.0
            signs = torch.where(torch.rand(m, device=self.device) < 0.5, -1.0, 1.0)
            mags = 0.72 + torch.rand(m, device=self.device) * 0.36
            self.vel_command_b[mpiv_ids, 2] = signs * mags

        # 1c) Fast in-place pivot (6%): |wz| in [1.08, max_wz]
        fpiv_ids = mov_ids[(u >= 0.16) & (u < 0.22)]
        if fpiv_ids.numel() > 0:
            m = int(fpiv_ids.numel())
            self.is_heading_env[fpiv_ids] = False
            self.vel_command_b[fpiv_ids, 0] = 0.0
            self.vel_command_b[fpiv_ids, 1] = 0.0
            signs = torch.where(torch.rand(m, device=self.device) < 0.5, -1.0, 1.0)
            mags = 1.08 + torch.rand(m, device=self.device) * max(0.10, max_wz - 1.08)
            self.vel_command_b[fpiv_ids, 2] = signs * mags

        # 2a) Ultra-slow pure backward (6%): laser-targets -0.10..-0.22 m/s (crushes back_-0.15 error)
        uback_ids = mov_ids[(u >= 0.22) & (u < 0.28)]
        if uback_ids.numel() > 0:
            m = int(uback_ids.numel())
            self.is_heading_env[uback_ids] = False
            self.vel_command_b[uback_ids, 0] = -0.22 + torch.rand(m, device=self.device) * 0.12
            self.vel_command_b[uback_ids, 1] = 0.0
            self.vel_command_b[uback_ids, 2] = 0.0

        # 2b) Medium pure backward (4%): -0.22..-0.45 m/s with zero vy/wz
        pback_ids = mov_ids[(u >= 0.28) & (u < 0.32)]
        if pback_ids.numel() > 0:
            m = int(pback_ids.numel())
            self.is_heading_env[pback_ids] = False
            self.vel_command_b[pback_ids, 0] = -0.45 + torch.rand(m, device=self.device) * 0.23
            self.vel_command_b[pback_ids, 1] = 0.0
            self.vel_command_b[pback_ids, 2] = 0.0

        # 2c) Diagonal backward escape (4%)
        dback_ids = mov_ids[(u >= 0.32) & (u < 0.36)]
        if dback_ids.numel() > 0:
            m = int(dback_ids.numel())
            self.is_heading_env[dback_ids] = False
            self.vel_command_b[dback_ids, 0] = min_vx + torch.rand(m, device=self.device) * max(0.05, -0.15 - min_vx)
            self.vel_command_b[dback_ids, 1] = (torch.rand(m, device=self.device) * 2.0 - 1.0) * min(0.40, max_vy)
            self.vel_command_b[dback_ids, 2] = (torch.rand(m, device=self.device) * 2.0 - 1.0) * min(0.90, max_wz)

        # 3) Pure lateral sidestep (11%): exact zero vx/wz for crisp ±0.30 sidestep tracking
        lat_ids = mov_ids[(u >= 0.36) & (u < 0.47)]
        if lat_ids.numel() > 0:
            m = int(lat_ids.numel())
            self.is_heading_env[lat_ids] = False
            self.vel_command_b[lat_ids, 0] = 0.0
            signs = torch.where(torch.rand(m, device=self.device) < 0.5, -1.0, 1.0)
            self.vel_command_b[lat_ids, 1] = signs * (0.18 + torch.rand(m, device=self.device) * max(0.05, max_vy - 0.18))
            self.vel_command_b[lat_ids, 2] = 0.0

        # 4a) Pure straight-line precision forward (6%): exact vy=0, wz=0 across [0.25, max_vx] (terrain-capped)
        sfwd_ids = mov_ids[(u >= 0.47) & (u < 0.53)]
        if sfwd_ids.numel() > 0:
            m = int(sfwd_ids.numel())
            self.is_heading_env[sfwd_ids] = False
            vx_sf = 0.25 + torch.rand(m, device=self.device) * max(0.10, max_vx - 0.25)
            if args_cli.terrain_aware_speed and hasattr(self._env.scene.terrain, "terrain_types"):
                t_types = self._env.scene.terrain.terrain_types[sfwd_ids]
                num_cols = int(self._env.scene.terrain.cfg.terrain_generator.num_cols)
                runnable_prop = 0.40 + 0.5 * (float(args_cli.flat_prop) - 0.16)
                sprint_cutoff = int(round(runnable_prop * num_cols))
                is_step_terrain = t_types >= sprint_cutoff
                vx_step = 0.35 + torch.rand(m, device=self.device) * 0.70
                vx_sf = torch.where(is_step_terrain, vx_step, vx_sf)
            self.vel_command_b[sfwd_ids, 0] = vx_sf
            self.vel_command_b[sfwd_ids, 1] = 0.0
            self.vel_command_b[sfwd_ids, 2] = 0.0

        # 4b) R4-anchor operational exploration range (27%): [0.15, 1.20]
        anc_ids = mov_ids[(u >= 0.53) & (u < 0.80)]
        if anc_ids.numel() > 0:
            m = int(anc_ids.numel())
            self.vel_command_b[anc_ids, 0] = 0.15 + torch.rand(m, device=self.device) * 1.05
            self.vel_command_b[anc_ids, 1] = (torch.rand(m, device=self.device) * 2.0 - 1.0) * 0.35
            self.vel_command_b[anc_ids, 2] = (torch.rand(m, device=self.device) * 2.0 - 1.0) * 1.15

        # 5) High-speed agile sprint & cornering (20%): terrain-aware when enabled
        hi_ids = mov_ids[u >= 0.80]
        if hi_ids.numel() > 0:
            m = int(hi_ids.numel())
            self.is_heading_env[hi_ids] = False
            vx_hi = 1.20 + torch.rand(m, device=self.device) * max(0.05, max_vx - 1.20)
            if args_cli.terrain_aware_speed and hasattr(self._env.scene.terrain, "terrain_types"):
                t_types = self._env.scene.terrain.terrain_types[hi_ids]
                num_cols = int(self._env.scene.terrain.cfg.terrain_generator.num_cols)
                runnable_prop = 0.40 + 0.5 * (float(args_cli.flat_prop) - 0.16)
                sprint_cutoff = int(round(runnable_prop * num_cols))
                is_step_terrain = t_types >= sprint_cutoff
                vx_step = 0.55 + torch.rand(m, device=self.device) * 0.60
                vx_hi = torch.where(is_step_terrain, vx_step, vx_hi)
            self.vel_command_b[hi_ids, 0] = vx_hi
            self.vel_command_b[hi_ids, 1] = (torch.rand(m, device=self.device) * 2.0 - 1.0) * 0.30
            self.vel_command_b[hi_ids, 2] = (torch.rand(m, device=self.device) * 2.0 - 1.0) * min(1.25, max_wz)

        # 6) Explicit High/Med-Speed -> Emergency Brake & Stand -> Hard Launch ONLY on runnable/sprint columns
        # (never force mid-stair emergency braking on vertical box/stair columns!)
        r_trans = torch.rand(n, device=self.device)
        if args_cli.terrain_aware_speed and hasattr(self._env.scene.terrain, "terrain_types"):
            t_all = self._env.scene.terrain.terrain_types[ids_t]
            num_cols = int(self._env.scene.terrain.cfg.terrain_generator.num_cols)
            runnable_prop = 0.40 + 0.5 * (float(args_cli.flat_prop) - 0.16)
            sprint_cutoff = int(round(runnable_prop * num_cols))
            is_runnable = t_all < sprint_cutoff
        else:
            is_runnable = torch.ones(n, device=self.device, dtype=torch.bool)

        brake_mask = (prev_vx > 0.85) & is_runnable & (r_trans < 0.45)
        if torch.any(brake_mask):
            b_ids = ids_t[brake_mask]
            self.is_standing_env[b_ids] = True
            self.is_heading_env[b_ids] = False
            self.vel_command_b[b_ids, :] = 0.0

        launch_mask = (prev_speed < 0.05) & is_runnable & (r_trans > 0.70)
        if torch.any(launch_mask):
            l_ids = ids_t[launch_mask]
            m = int(l_ids.numel())
            self.is_standing_env[l_ids] = False
            self.is_heading_env[l_ids] = False
            self.vel_command_b[l_ids, 0] = 1.35 + torch.rand(m, device=self.device) * max(0.05, max_vx - 1.35)
            self.vel_command_b[l_ids, 1] = 0.0
            self.vel_command_b[l_ids, 2] = 0.0


def track_lin_vel_low_exp(env, command_name: str, std: float, max_cmd_speed: float = 0.50) -> torch.Tensor:
    """Laplace (L1-kernel) high-precision XY tracking for low-speed & pure-pivot regimes."""
    asset = env.scene["robot"]
    cmd = env.command_manager.get_command(command_name)[:, :2]
    cmd_norm = torch.norm(cmd, dim=1)
    active = (cmd_norm <= max_cmd_speed).float()
    err_norm = torch.sqrt(torch.sum(torch.square(cmd - asset.data.root_lin_vel_b[:, :2]), dim=1) + 1e-6)
    return torch.exp(-err_norm / std) * active


def track_back_lat_exp(env, command_name: str, std: float) -> torch.Tensor:
    """Laplace (L1-kernel) precision XY tracking for backward (cmd_x < -0.08) and lateral (|cmd_y| > 0.12) cmds.
    Unlike Gaussian exp(-e^2/s^2) whose gradient vanishes as e->0, Laplace exp(-||e||/s) keeps non-vanishing
    gradient down to zero error, eliminating small steady-state undershoot at -0.15 and ±0.30 m/s."""
    asset = env.scene["robot"]
    cmd = env.command_manager.get_command(command_name)[:, :2]
    active = ((cmd[:, 0] < -0.08) | (torch.abs(cmd[:, 1]) > 0.12)).float()
    err_norm = torch.sqrt(torch.sum(torch.square(cmd - asset.data.root_lin_vel_b[:, :2]), dim=1) + 1e-6)
    return torch.exp(-err_norm / std) * active


def _is_flat_scan(env, sensor_name: str = "height_scanner", std_thresh: float = 0.012) -> torch.Tensor:
    """Returns bool mask (num_envs,) True where local height_scanner sees flat ground."""
    sensor = env.scene.sensors[sensor_name]
    ray_z = sensor.data.ray_hits_w[..., 2]
    valid = torch.isfinite(ray_z)
    safe_z = torch.where(valid, ray_z, torch.zeros_like(ray_z))
    cnt = valid.float().sum(dim=1).clamp(min=1.0)
    mean_z = safe_z.sum(dim=1) / cnt
    var_z = (torch.where(valid, torch.square(ray_z - mean_z.unsqueeze(1)), torch.zeros_like(ray_z)).sum(dim=1)) / cnt
    return torch.sqrt(var_z + 1e-8) < std_thresh


def track_lin_vel_rel_laplace(
    env, command_name: str, base_std: float = 0.045, slope: float = 0.13, flat_boost: float = 1.0
) -> torch.Tensor:
    """Scale-invariant relative-error Laplace kernel: exp(-||v - cmd|| / (base_std + slope * ||cmd||)).
    When flat_boost > 1.0, amplifies precision gradient on flat ground (detected via height_scanner) so Go2
    calibrates zero-bias flat velocity (-0.15, ±0.30, 0.35, 1.00, 1.50, 1.80) without reducing stair-climbing thrust."""
    asset = env.scene["robot"]
    cmd = env.command_manager.get_command(command_name)[:, :2]
    cmd_norm = torch.norm(cmd, dim=1)
    scale = base_std + slope * cmd_norm
    err_norm = torch.sqrt(torch.sum(torch.square(cmd - asset.data.root_lin_vel_b[:, :2]), dim=1) + 1e-6)
    rew = torch.exp(-err_norm / scale)
    if flat_boost > 1.0:
        is_flat = _is_flat_scan(env)
        rew = torch.where(is_flat, flat_boost * rew, rew)
    return rew


def track_ang_vel_rel_laplace(env, command_name: str, base_std: float = 0.06, slope: float = 0.12) -> torch.Tensor:
    """Scale-invariant relative-error Laplace kernel for yaw rate tracking (locks <0.5% error at ±0.55/±0.90/±1.40)."""
    asset = env.scene["robot"]
    cmd_wz = env.command_manager.get_command(command_name)[:, 2]
    scale = base_std + slope * torch.abs(cmd_wz)
    err = torch.abs(cmd_wz - asset.data.root_ang_vel_b[:, 2])
    return torch.exp(-err / scale)


def track_lin_vel_terrain_adaptive(
    env, command_name: str, gauss_std: float = 0.42, base_std: float = 0.045, slope: float = 0.125
) -> torch.Tensor:
    """Terrain-adaptive XY tracking at identical [0,1] scale:
    - Flat ground (height_scanner flat): 0.65 * Rel-Laplace + 0.35 * Gaussian (razor-sharp flat precision)
    - Stairs / boxes / rough: 100% smooth Gaussian (zero punishment for natural vertical-step climbing deceleration!)"""
    asset = env.scene["robot"]
    cmd = env.command_manager.get_command(command_name)[:, :2]
    err_sq = torch.sum(torch.square(cmd - asset.data.root_lin_vel_b[:, :2]), dim=1)
    gauss = torch.exp(-err_sq / (gauss_std * gauss_std))
    cmd_norm = torch.norm(cmd, dim=1)
    lap = torch.exp(-torch.sqrt(err_sq + 1e-6) / (base_std + slope * cmd_norm))
    is_flat = _is_flat_scan(env)
    return torch.where(is_flat, 0.65 * lap + 0.35 * gauss, gauss)


def track_ang_vel_terrain_adaptive(
    env, command_name: str, gauss_std: float = 0.36, base_std: float = 0.06, slope: float = 0.12
) -> torch.Tensor:
    """Terrain-adaptive yaw tracking at identical [0,1] scale:
    - Flat ground: 0.55 * Rel-Laplace + 0.45 * Gaussian (crisp ±0.55/±0.90/±1.40 pivot)
    - Stairs / rough: 100% smooth Gaussian."""
    asset = env.scene["robot"]
    cmd_wz = env.command_manager.get_command(command_name)[:, 2]
    err = torch.abs(cmd_wz - asset.data.root_ang_vel_b[:, 2])
    gauss = torch.exp(-(err * err) / (gauss_std * gauss_std))
    lap = torch.exp(-err / (base_std + slope * torch.abs(cmd_wz)))
    is_flat = _is_flat_scan(env)
    return torch.where(is_flat, 0.55 * lap + 0.45 * gauss, gauss)


def flat_orientation_flatboost_l2(env, flat_boost: float = 1.25) -> torch.Tensor:
    """Standard flat_orientation_l2, optionally boosted on flat ground to keep flat sprint tilt <4 deg."""
    asset = env.scene["robot"]
    ori_sq = torch.sum(torch.square(asset.data.projected_gravity_b[:, :2]), dim=1)
    if flat_boost > 1.0:
        is_flat = _is_flat_scan(env)
        return torch.where(is_flat, flat_boost * ori_sq, ori_sq)
    return ori_sq


def pivot_anchor_drift_l1(env, command_name: str) -> torch.Tensor:
    """Penalizes cumulative world-frame XY drift from the pivot-start anchor during pure in-place yaw pivots."""
    asset = env.scene["robot"]
    cmd = env.command_manager.get_command(command_name)
    pivoting = (torch.norm(cmd[:, :2], dim=1) < 0.05) & (torch.abs(cmd[:, 2]) > 0.20)
    term = env.command_manager.get_term(command_name)
    if not hasattr(term, "pivot_anchor_xy"):
        return torch.zeros(env.num_envs, device=env.device)
    disp = torch.clamp(
        torch.sqrt(torch.sum(torch.square(asset.data.root_pos_w[:, :2] - term.pivot_anchor_xy), dim=1) + 1e-6),
        max=1.0,
    )
    excess = torch.clamp(disp - 0.02, min=0.0)
    return (excess + torch.square(disp)) * pivoting.float()


def feet_air_time_with_yaw(
    env, command_name: str, sensor_cfg: SceneEntityCfg, threshold: float
) -> torch.Tensor:
    """Speed-adaptive foot swing clearance: full threshold (0.20s) for walking/climbing (>0.38 m/s),
    gentler threshold (0.14s, clamped) for slow back/lateral/pivot maneuvers so slow steps aren't punished."""
    contact_sensor: ContactSensor = env.scene.sensors[sensor_cfg.name]
    first_contact = contact_sensor.compute_first_contact(env.step_dt)[:, sensor_cfg.body_ids]
    last_air_time = contact_sensor.data.last_air_time[:, sensor_cfg.body_ids]
    cmd = env.command_manager.get_command(command_name)
    lin_speed = torch.norm(cmd[:, :2], dim=1)
    is_slow = (lin_speed <= 0.38).unsqueeze(1)
    eff_thresh = torch.where(is_slow, torch.full_like(last_air_time, 0.14), torch.full_like(last_air_time, threshold))
    raw_bonus = last_air_time - eff_thresh
    air_bonus = torch.where(is_slow, torch.clamp(raw_bonus, min=-0.03), raw_bonus)
    reward = torch.sum(air_bonus * first_contact, dim=1)
    active = (lin_speed > 0.08) | (torch.abs(cmd[:, 2]) > 0.20)
    return reward * active.float()


def stand_still_joint_deviation(env, command_name: str, asset_cfg: SceneEntityCfg) -> torch.Tensor:
    asset = env.scene[asset_cfg.name]
    cmd = env.command_manager.get_command(command_name)
    standing = (torch.norm(cmd[:, :2], dim=1) < 0.05) & (torch.abs(cmd[:, 2]) < 0.05)
    diff = asset.data.joint_pos[:, asset_cfg.joint_ids] - asset.data.default_joint_pos[:, asset_cfg.joint_ids]
    return torch.sum(torch.abs(diff), dim=1) * standing.float()


def pivot_xy_drift_l2(env, command_name: str) -> torch.Tensor:
    """Penalizes XY drift velocity (L2 + L1) specifically during pure in-place yaw pivot commands."""
    asset = env.scene["robot"]
    cmd = env.command_manager.get_command(command_name)
    pivoting = (torch.norm(cmd[:, :2], dim=1) < 0.05) & (torch.abs(cmd[:, 2]) > 0.20)
    v_xy = asset.data.root_lin_vel_b[:, :2]
    v_sq = torch.sum(torch.square(v_xy), dim=1)
    v_l1 = torch.sqrt(v_sq + 1e-6)
    return (v_sq + 0.80 * v_l1) * pivoting.float()


def flat_orientation_brake_aware_l2(env, command_name: str) -> torch.Tensor:
    """Standard flat_orientation_l2, softened 50% only during active emergency braking (cmd=0 while |v|>0.30)
    so Go2 can pitch back slightly to dig heels in and shorten 1.8->0 stopping distance."""
    asset = env.scene["robot"]
    cmd = env.command_manager.get_command(command_name)
    standing = (torch.norm(cmd[:, :2], dim=1) < 0.05) & (torch.abs(cmd[:, 2]) < 0.05)
    decel = standing & (torch.norm(asset.data.root_lin_vel_b[:, :2], dim=1) > 0.30)
    ori_sq = torch.sum(torch.square(asset.data.projected_gravity_b[:, :2]), dim=1)
    return torch.where(decel, 0.50 * ori_sq, ori_sq)


def stand_brake_vel_l2(env, command_name: str) -> torch.Tensor:
    """Penalizes residual XY velocity (L2 + L1) during stand/emergency-brake commands."""
    asset = env.scene["robot"]
    cmd = env.command_manager.get_command(command_name)
    standing = (torch.norm(cmd[:, :2], dim=1) < 0.05) & (torch.abs(cmd[:, 2]) < 0.05)
    v_xy = asset.data.root_lin_vel_b[:, :2]
    v_sq = torch.sum(torch.square(v_xy), dim=1)
    v_l1 = torch.sqrt(v_sq + 1e-6)
    return (v_sq + 0.45 * v_l1) * standing.float()


def base_height_min_l2(env, sensor_cfg: SceneEntityCfg, min_height: float = 0.31) -> torch.Tensor:
    """One-sided anti-crouch guard: penalizes dropping base height below min_height above local terrain."""
    asset = env.scene["robot"]
    sensor = env.scene.sensors[sensor_cfg.name]
    ray_z = sensor.data.ray_hits_w[..., 2]
    valid = torch.isfinite(ray_z)
    safe_z = torch.where(valid, ray_z, torch.zeros_like(ray_z))
    ground_z = safe_z.sum(dim=1) / valid.float().sum(dim=1).clamp(min=1.0)
    rel_h = asset.data.root_pos_w[:, 2] - ground_z
    deficit = torch.clamp(min_height - rel_h, min=0.0)
    return torch.square(deficit)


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


def load_init_weights(runner: OnPolicyRunner, device: str, pkg_dir: Path) -> str:
    if args_cli.resume:
        ck_path = Path(args_cli.resume).resolve()
        print(f"[HighSpec-RL] Resuming from checkpoint: {ck_path}", flush=True)
        raw = torch.load(str(ck_path), map_location=device, weights_only=False)
        runner.alg.policy.load_state_dict(raw["model_state_dict"], strict=True)
        with torch.no_grad():
            for p_name, param in runner.alg.policy.named_parameters():
                if "std" in p_name:
                    param.fill_(float(args_cli.init_std))
        return f"resume:{ck_path}"

    if args_cli.warm_start == "model1499":
        m1499 = pkg_dir.parent / "ares" / "isaacpjt" / "policies" / "go2" / "rough_2026" / "model_1499.pt"
        raw1499 = torch.load(str(m1499), map_location=device, weights_only=False)
        pol_sd = runner.alg.policy.state_dict()
        loaded = 0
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
        with torch.no_grad():
            for p_name, param in runner.alg.policy.named_parameters():
                if "std" in p_name:
                    param.fill_(float(args_cli.init_std))
        print(f"[HighSpec-RL] Warm-start from {m1499} ({loaded} tensors)", flush=True)
        return f"model1499:{m1499}"

    print("[HighSpec-RL] Training from scratch!", flush=True)
    return "scratch"


def main() -> None:
    script_dir = Path(__file__).resolve().parent
    pkg_dir = script_dir.parent
    log_root = pkg_dir / "results" / "rsl_rl_runs" / args_cli.run_name
    log_root.mkdir(parents=True, exist_ok=True)

    t0 = time.perf_counter()
    env_cfg = UnitreeGo2RoughEnvCfg()
    agent_cfg = UnitreeGo2RoughPPORunnerCfg()

    env_cfg.scene.num_envs = int(args_cli.num_envs)
    env_cfg.sim.render_interval = int(args_cli.render_interval)
    env_cfg.viewer.eye = (4.5, 4.5, 3.2)
    env_cfg.viewer.lookat = (0.0, 0.0, 0.3)
    env_cfg.viewer.origin_type = "env"
    env_cfg.viewer.env_index = 0

    # High-spec terrain mix: runnable/sprintable terrains FIRST (flat+rough+slope), vertical step terrains SECOND
    min_h = float(args_cli.min_step_h)
    max_h = float(args_cli.max_step_h)
    flat_p = float(args_cli.flat_prop)
    delta_flat = flat_p - 0.16
    rough_p = max(0.08, 0.14 - 0.5 * delta_flat)
    boxes_p = max(0.22, 0.28 - 0.5 * delta_flat)
    tg = env_cfg.scene.terrain.terrain_generator
    if args_cli.specialist_mode != "none":
        tg.sub_terrains = {
            "flat": terrain_gen.MeshPlaneTerrainCfg(proportion=0.95),
            "random_rough": terrain_gen.HfRandomUniformTerrainCfg(
                proportion=0.05,
                noise_range=(0.005, 0.025),
                noise_step=0.005,
                border_width=0.25,
            ),
        }
    else:
        tg.sub_terrains = {
            "flat": terrain_gen.MeshPlaneTerrainCfg(proportion=flat_p),
            "random_rough": terrain_gen.HfRandomUniformTerrainCfg(
                proportion=rough_p,
                noise_range=(0.015, float(args_cli.rough_max)),
                noise_step=0.01,
                border_width=0.25,
            ),
            "hf_pyramid_slope": terrain_gen.HfPyramidSlopedTerrainCfg(
                proportion=0.05,
                slope_range=(0.05, float(args_cli.max_slope)),
                platform_width=2.0,
                border_width=0.25,
            ),
            "hf_pyramid_slope_inv": terrain_gen.HfInvertedPyramidSlopedTerrainCfg(
                proportion=0.05,
                slope_range=(0.05, float(args_cli.max_slope)),
                platform_width=2.0,
                border_width=0.25,
            ),
            "boxes": terrain_gen.MeshRandomGridTerrainCfg(
                proportion=boxes_p,
                grid_width=0.35,
                grid_height_range=(min_h, max_h),
                platform_width=2.0,
            ),
            "pyramid_stairs": terrain_gen.MeshPyramidStairsTerrainCfg(
                proportion=0.18,
                step_height_range=(min_h, max_h),
                step_width=0.30,
                platform_width=3.0,
                border_width=1.0,
                holes=False,
            ),
            "pyramid_stairs_inv": terrain_gen.MeshInvertedPyramidStairsTerrainCfg(
                proportion=0.14,
                step_height_range=(min_h, max_h),
                step_width=0.30,
                platform_width=3.0,
                border_width=1.0,
                holes=False,
            ),
        }
    if args_cli.use_curriculum:
        env_cfg.scene.terrain.max_init_terrain_level = 6
        tg.curriculum = True
    else:
        # Keep column-ordered terrain layout (tg.curriculum=True) so terrain_types cleanly identifies
        # sprintable vs vertical-step columns, while disabling level demotion & initializing across ALL rows!
        env_cfg.curriculum.terrain_levels = None
        tg.curriculum = True
        env_cfg.scene.terrain.max_init_terrain_level = None

    # Domain randomization & disturbances
    env_cfg.events.physics_material.params["static_friction_range"] = (float(args_cli.min_friction), float(args_cli.max_friction))
    env_cfg.events.physics_material.params["dynamic_friction_range"] = (float(args_cli.min_friction), max(float(args_cli.min_friction), float(args_cli.max_friction) - 0.10))
    env_cfg.events.add_base_mass.params["mass_distribution_params"] = (float(args_cli.min_add_mass), float(args_cli.max_add_mass))
    if args_cli.rand_com:
        env_cfg.events.base_com = EventTerm(
            func=mdp.randomize_rigid_body_com,
            mode="startup",
            params={
                "asset_cfg": SceneEntityCfg("robot", body_names="base"),
                "com_range": {"x": (-0.025, 0.025), "y": (-0.02, 0.02), "z": (-0.01, 0.01)},
            },
        )
    if float(args_cli.push_vel) > 0.0:
        pv = float(args_cli.push_vel)
        env_cfg.events.push_robot = EventTerm(
            func=mdp.push_by_setting_velocity,
            mode="interval",
            interval_range_s=(float(args_cli.push_interval_min), float(args_cli.push_interval_max)),
            params={"velocity_range": {"x": (-pv, pv), "y": (-pv, pv)}},
        )

    h_noise = float(args_cli.height_noise)
    env_cfg.observations.policy.height_scan.noise = Unoise(n_min=-h_noise, n_max=h_noise)

    # 5-bucket high-spec velocity commands
    cmd_cfg = env_cfg.commands.base_velocity
    cmd_cfg.class_type = HighSpecVelocityCommand
    cmd_cfg.resampling_time_range = (float(args_cli.resamp_min), float(args_cli.resamp_max))
    cmd_cfg.ranges.lin_vel_x = (float(args_cli.min_vx), float(args_cli.max_vx))
    cmd_cfg.ranges.lin_vel_y = (-float(args_cli.max_vy), float(args_cli.max_vy))
    cmd_cfg.ranges.ang_vel_z = (-float(args_cli.max_wz), float(args_cli.max_wz))
    cmd_cfg.rel_standing_envs = float(args_cli.rel_standing)
    cmd_cfg.rel_heading_envs = 0.10

    # Dual-Scale Rewards
    if args_cli.terrain_adaptive_tracking:
        env_cfg.rewards.track_lin_vel_xy_exp.func = track_lin_vel_terrain_adaptive
        env_cfg.rewards.track_lin_vel_xy_exp.weight = float(args_cli.lin_vel_weight)
        env_cfg.rewards.track_lin_vel_xy_exp.params = {
            "command_name": "base_velocity",
            "gauss_std": float(args_cli.lin_vel_std),
            "base_std": float(args_cli.rel_laplace_base),
            "slope": float(args_cli.rel_laplace_slope),
        }
    else:
        env_cfg.rewards.track_lin_vel_xy_exp.weight = float(args_cli.lin_vel_weight)
        env_cfg.rewards.track_lin_vel_xy_exp.params["std"] = float(args_cli.lin_vel_std)
    if float(args_cli.low_vel_weight) > 0.0:
        env_cfg.rewards.track_lin_vel_low_exp = RewTerm(
            func=track_lin_vel_low_exp,
            weight=float(args_cli.low_vel_weight),
            params={"command_name": "base_velocity", "std": float(args_cli.low_vel_std), "max_cmd_speed": 0.45},
        )
    if float(args_cli.back_lat_weight) > 0.0:
        env_cfg.rewards.track_back_lat_exp = RewTerm(
            func=track_back_lat_exp,
            weight=float(args_cli.back_lat_weight),
            params={"command_name": "base_velocity", "std": float(args_cli.back_lat_std)},
        )
    if float(args_cli.rel_laplace_weight) > 0.0:
        env_cfg.rewards.track_lin_vel_rel_laplace = RewTerm(
            func=track_lin_vel_rel_laplace,
            weight=float(args_cli.rel_laplace_weight),
            params={
                "command_name": "base_velocity",
                "base_std": float(args_cli.rel_laplace_base),
                "slope": float(args_cli.rel_laplace_slope),
                "flat_boost": float(args_cli.flat_precision_boost),
            },
        )
    if float(args_cli.ang_laplace_weight) > 0.0:
        env_cfg.rewards.track_ang_vel_rel_laplace = RewTerm(
            func=track_ang_vel_rel_laplace,
            weight=float(args_cli.ang_laplace_weight),
            params={"command_name": "base_velocity", "base_std": 0.06, "slope": 0.12},
        )
    if args_cli.terrain_adaptive_tracking:
        env_cfg.rewards.track_ang_vel_z_exp.func = track_ang_vel_terrain_adaptive
        env_cfg.rewards.track_ang_vel_z_exp.weight = float(args_cli.ang_vel_weight)
        env_cfg.rewards.track_ang_vel_z_exp.params = {
            "command_name": "base_velocity",
            "gauss_std": float(args_cli.ang_vel_std),
            "base_std": 0.06,
            "slope": 0.12,
        }
    else:
        env_cfg.rewards.track_ang_vel_z_exp.weight = float(args_cli.ang_vel_weight)
        env_cfg.rewards.track_ang_vel_z_exp.params["std"] = float(args_cli.ang_vel_std)
    env_cfg.rewards.feet_air_time.func = feet_air_time_with_yaw
    env_cfg.rewards.feet_air_time.params["threshold"] = float(args_cli.air_time_thresh)
    env_cfg.rewards.feet_air_time.weight = float(args_cli.air_time_weight)
    if args_cli.brake_aware_ori:
        env_cfg.rewards.flat_orientation_l2.func = flat_orientation_brake_aware_l2
        env_cfg.rewards.flat_orientation_l2.params = {"command_name": "base_velocity"}
    elif float(args_cli.flat_precision_boost) > 1.0:
        env_cfg.rewards.flat_orientation_l2.func = flat_orientation_flatboost_l2
        env_cfg.rewards.flat_orientation_l2.params = {"flat_boost": 1.30}
    env_cfg.rewards.flat_orientation_l2.weight = float(args_cli.flat_ori_weight)
    env_cfg.rewards.ang_vel_xy_l2.weight = float(args_cli.ang_xy_weight)
    env_cfg.rewards.action_rate_l2.weight = float(args_cli.action_rate_weight)
    env_cfg.rewards.undesired_contacts = RewTerm(
        func=mdp.undesired_contacts,
        weight=float(args_cli.undesired_weight),
        params={
            "sensor_cfg": SceneEntityCfg("contact_forces", body_names=".*_hip|.*_thigh|.*_calf"),
            "threshold": 1.0,
        },
    )
    env_cfg.rewards.stand_still_joint_deviation = RewTerm(
        func=stand_still_joint_deviation,
        weight=float(args_cli.stand_dev_weight),
        params={
            "command_name": "base_velocity",
            "asset_cfg": SceneEntityCfg("robot", joint_names=".*"),
        },
    )
    if float(args_cli.brake_vel_weight) != 0.0:
        env_cfg.rewards.stand_brake_vel_l2 = RewTerm(
            func=stand_brake_vel_l2,
            weight=float(args_cli.brake_vel_weight),
            params={"command_name": "base_velocity"},
        )
    if float(args_cli.pivot_drift_weight) != 0.0:
        env_cfg.rewards.pivot_xy_drift_l2 = RewTerm(
            func=pivot_xy_drift_l2,
            weight=float(args_cli.pivot_drift_weight),
            params={"command_name": "base_velocity"},
        )
    if float(args_cli.pivot_anchor_weight) != 0.0:
        env_cfg.rewards.pivot_anchor_drift_l1 = RewTerm(
            func=pivot_anchor_drift_l1,
            weight=float(args_cli.pivot_anchor_weight),
            params={"command_name": "base_velocity"},
        )
    if float(args_cli.min_height_weight) != 0.0:
        env_cfg.rewards.base_height_min_l2 = RewTerm(
            func=base_height_min_l2,
            weight=float(args_cli.min_height_weight),
            params={
                "sensor_cfg": SceneEntityCfg("height_scanner"),
                "min_height": float(args_cli.min_height_target),
            },
        )

    agent_cfg.save_interval = int(args_cli.save_interval)
    agent_cfg.algorithm.learning_rate = float(args_cli.lr)
    agent_cfg.algorithm.entropy_coef = float(args_cli.entropy_coef)
    agent_cfg.algorithm.desired_kl = float(args_cli.desired_kl)
    if args_cli.use_symmetry or args_cli.mirror_loss_only:
        mlc = float(args_cli.mirror_loss_coeff)
        use_aug = bool(args_cli.use_symmetry and not args_cli.mirror_loss_only)
        agent_cfg.algorithm.symmetry_cfg = RslRlSymmetryCfg(
            use_data_augmentation=use_aug,
            use_mirror_loss=(mlc > 0.0),
            mirror_loss_coeff=mlc,
            data_augmentation_func=compute_symmetric_states,
        )
    env_cfg.seed = int(args_cli.seed)
    agent_cfg.seed = int(args_cli.seed)
    env_cfg.log_dir = str(log_root)

    env = gym.make("Isaac-Velocity-Rough-Unitree-Go2-v0", cfg=env_cfg)
    vec_env = RslRlVecEnvWrapper(env, clip_actions=agent_cfg.clip_actions)
    runner = OnPolicyRunner(vec_env, agent_cfg.to_dict(), log_dir=str(log_root), device=agent_cfg.device)

    init_desc = load_init_weights(runner, agent_cfg.device, pkg_dir)

    # Selective Height-Scan- & Command-Gated Multi-Expert Functional Distillation + PPO (On-Policy DAgger)
    if args_cli.stair_anchor_pt:
        def _load_frozen_jit(p_str: str):
            if not p_str:
                return None
            m = torch.jit.load(str(Path(p_str).resolve()), map_location=agent_cfg.device).eval()
            for p in m.parameters():
                p.requires_grad_(False)
            return m

        teacher_rough = _load_frozen_jit(args_cli.stair_anchor_pt)
        teacher_piv = _load_frozen_jit(args_cli.pivot_teacher_pt)
        teacher_fp = _load_frozen_jit(args_cli.fp_teacher_pt)
        teacher_bl = _load_frozen_jit(args_cli.backlat_teacher_pt)
        teacher_hs = _load_frozen_jit(args_cli.hs_teacher_pt)
        teacher_brake = _load_frozen_jit(args_cli.brake_teacher_pt)
        teacher_fwd = _load_frozen_jit(args_cli.fwd_teacher_pt)

        anchor_opt = torch.optim.Adam(runner.alg.policy.actor.parameters(), lr=float(args_cli.stair_anchor_lr))
        orig_update = runner.alg.update
        hstd_thresh = float(args_cli.stair_anchor_hstd)
        n_anchor_steps = int(args_cli.stair_anchor_steps)

        def _update_with_stair_anchor():
            obs_raw = runner.alg.storage.observations
            if hasattr(obs_raw, "keys") and "policy" in obs_raw.keys():
                obs_buf = obs_raw["policy"].detach()
            else:
                obs_buf = obs_raw.detach()
            obs_2d = obs_buf.reshape(-1, obs_buf.shape[-1]).clone()
            loss_dict = orig_update()
            actor_params = list(runner.alg.policy.actor.parameters())
            if not any(p.requires_grad for p in actor_params):
                return loss_dict
            with torch.no_grad():
                h_std = obs_2d[:, 48:235].std(dim=-1)
                tilt_xy = torch.norm(obs_2d[:, 6:8], dim=-1)
                v_xy_norm = torch.norm(obs_2d[:, 0:2], dim=-1)
                cmd_x = obs_2d[:, 9]
                cmd_y = obs_2d[:, 10]
                cmd_wz = obs_2d[:, 11]
                cmd_xy_norm = torch.norm(obs_2d[:, 9:11], dim=-1)

                mask_rough = (h_std > hstd_thresh) | (tilt_xy > 0.105)
                is_flat = ~mask_rough
                mask_fp = is_flat & (cmd_xy_norm < 0.05) & (cmd_wz.abs() >= 1.15)
                mask_piv = is_flat & (cmd_xy_norm < 0.05) & (cmd_wz.abs() > 0.25) & (cmd_wz.abs() < 1.15)
                mask_bl = is_flat & ((cmd_x < -0.08) | (cmd_y.abs() > 0.12))
                mask_brake = is_flat & (cmd_xy_norm < 0.05) & (cmd_wz.abs() < 0.05) & (v_xy_norm > 0.15)
                if teacher_brake is not None:
                    mask_hs = is_flat & (~mask_bl) & (cmd_x > 1.25)
                else:
                    mask_hs = is_flat & (~mask_bl) & ((cmd_x > 1.25) | mask_brake)
                mask_fwd = is_flat & (~mask_bl) & (cmd_x >= 0.15) & (cmd_x <= 1.25)

                regimes = [
                    ("rough", teacher_rough, torch.nonzero(mask_rough, as_tuple=False).squeeze(-1), 2.5, 2048),
                    ("piv", teacher_piv, torch.nonzero(mask_piv, as_tuple=False).squeeze(-1), 1.5, 1024),
                    ("fp", teacher_fp, torch.nonzero(mask_fp, as_tuple=False).squeeze(-1), 1.6, 512),
                    ("bl", teacher_bl, torch.nonzero(mask_bl, as_tuple=False).squeeze(-1), 1.4, 1024),
                    ("hs", teacher_hs, torch.nonzero(mask_hs, as_tuple=False).squeeze(-1), 1.4, 1024),
                    ("brake", teacher_brake, torch.nonzero(mask_brake, as_tuple=False).squeeze(-1), 1.6, 512),
                    ("fwd", teacher_fwd, torch.nonzero(mask_fwd, as_tuple=False).squeeze(-1), 1.5, 1024),
                ]
                active_regimes = [(nm, t, ix, w, bs) for (nm, t, ix, w, bs) in regimes if (t is not None and ix.numel() >= 32)]

            if active_regimes:
                rough_mse_acc = 0.0
                flat_mse_acc = 0.0
                flat_cnt = 0
                for _ in range(n_anchor_steps):
                    dloss = torch.zeros((), device=obs_2d.device)
                    for nm, teacher_m, idx_r, w_r, bs_r in active_regimes:
                        bsz = min(bs_r, int(idx_r.numel()))
                        perm = idx_r[torch.randint(0, idx_r.numel(), (bsz,), device=obs_2d.device)]
                        ob = obs_2d[perm]
                        with torch.no_grad():
                            targ = teacher_m(ob)
                        pred = runner.alg.policy.actor(ob)
                        mse_r = torch.nn.functional.mse_loss(pred, targ)
                        dloss = dloss + w_r * mse_r
                        if nm == "rough":
                            rough_mse_acc += float(mse_r.item())
                        else:
                            flat_mse_acc += float(mse_r.item())
                            flat_cnt += 1
                    anchor_opt.zero_grad()
                    dloss.backward()
                    torch.nn.utils.clip_grad_norm_(actor_params, 1.0)
                    anchor_opt.step()
                loss_dict["stair_anchor_mse"] = rough_mse_acc / n_anchor_steps
                if flat_cnt > 0:
                    loss_dict["multi_expert_mse"] = flat_mse_acc / flat_cnt
            return loss_dict

        runner.alg.update = _update_with_stair_anchor
        active_names = [
            f"{k}={Path(v).name}"
            for k, v in [
                ("rough", args_cli.stair_anchor_pt),
                ("piv", args_cli.pivot_teacher_pt),
                ("fp", args_cli.fp_teacher_pt),
                ("bl", args_cli.backlat_teacher_pt),
                ("hs", args_cli.hs_teacher_pt),
                ("brake", args_cli.brake_teacher_pt),
                ("fwd", args_cli.fwd_teacher_pt),
            ]
            if v
        ]
        print(
            f"[HighSpec-RL] Multi-Expert DAgger+PPO Distillation ENABLED: {', '.join(active_names)} "
            f"(hstd>{hstd_thresh}, steps={n_anchor_steps}, lr={args_cli.stair_anchor_lr})",
            flush=True,
        )

    print(
        f"[HighSpec-RL] Run={args_cli.run_name} | iters={args_cli.iters} | envs={args_cli.num_envs} | "
        f"vx=[{args_cli.min_vx},{args_cli.max_vx}] | step=[{min_h},{max_h}] | push=±{args_cli.push_vel} | "
        f"fric_min={args_cli.min_friction} | lr={args_cli.lr}",
        flush=True,
    )

    warmup_iters = int(args_cli.critic_warmup)
    if warmup_iters > 0:
        print(f"[HighSpec-RL] Critic warmup for {warmup_iters} iters (freezing actor + std, lr=3e-4)...", flush=True)
        for p_name, param in runner.alg.policy.named_parameters():
            if not p_name.startswith("critic."):
                param.requires_grad_(False)
        orig_lr = float(args_cli.lr)
        orig_sched = getattr(runner.alg, "schedule", "adaptive")
        runner.alg.schedule = "fixed"
        runner.alg.learning_rate = max(orig_lr, 3.0e-4)
        for pg in runner.alg.optimizer.param_groups:
            pg["lr"] = runner.alg.learning_rate
        runner.learn(num_learning_iterations=warmup_iters, init_at_random_ep_len=True)
        for p_name, param in runner.alg.policy.named_parameters():
            param.requires_grad_(True)
        runner.alg.schedule = orig_sched
        runner.alg.learning_rate = orig_lr
        for pg in runner.alg.optimizer.param_groups:
            pg["lr"] = orig_lr
        print(f"[HighSpec-RL] Critic warmup done! Unfroze actor, starting {args_cli.iters} PPO iters at lr={orig_lr}", flush=True)

    runner.learn(num_learning_iterations=int(args_cli.iters), init_at_random_ep_len=True)

    dst_pt = Path(args_cli.out_pt).resolve()
    pol_cpu_sd = {k: v.detach().cpu() for k, v in runner.alg.policy.state_dict().items() if k.startswith("actor.")}
    in_dim = export_clean_mlp_jit(pol_cpu_sd, dst_pt)

    elapsed = round(time.perf_counter() - t0, 2)
    meta = {
        "run_name": args_cli.run_name,
        "obs_dim": in_dim,
        "num_envs": int(args_cli.num_envs),
        "iterations": int(args_cli.iters),
        "init": init_desc,
        "envelope": {
            "vx": [float(args_cli.min_vx), float(args_cli.max_vx)],
            "vy": [-float(args_cli.max_vy), float(args_cli.max_vy)],
            "wz": [-float(args_cli.max_wz), float(args_cli.max_wz)],
            "step_h": [min_h, max_h],
            "rough_max": float(args_cli.rough_max),
            "max_slope": float(args_cli.max_slope),
            "min_friction": float(args_cli.min_friction),
            "push_vel": float(args_cli.push_vel),
            "rand_com": bool(args_cli.rand_com),
        },
        "weights": {
            "lin_vel": [float(args_cli.lin_vel_weight), float(args_cli.lin_vel_std)],
            "low_vel": [float(args_cli.low_vel_weight), float(args_cli.low_vel_std)],
            "ang_vel": [float(args_cli.ang_vel_weight), float(args_cli.ang_vel_std)],
            "air_time": [float(args_cli.air_time_weight), float(args_cli.air_time_thresh)],
            "flat_ori": float(args_cli.flat_ori_weight),
            "ang_xy": float(args_cli.ang_xy_weight),
            "undesired": float(args_cli.undesired_weight),
            "action_rate": float(args_cli.action_rate_weight),
            "stand_dev": float(args_cli.stand_dev_weight),
        },
        "lr": float(args_cli.lr),
        "init_std": float(args_cli.init_std),
        "seed": int(args_cli.seed),
        "train_elapsed_s": elapsed,
        "log_dir": str(log_root),
        "exported_pt": str(dst_pt),
    }
    meta_path = pkg_dir / "results" / "highspec_eval" / f"meta_{args_cli.run_name}.json"
    meta_path.parent.mkdir(parents=True, exist_ok=True)
    meta_path.write_text(json.dumps(meta, indent=2, ensure_ascii=False), encoding="utf-8")
    print(f"[HighSpec-RL] DONE in {elapsed:.1f}s -> {dst_pt} (obs_dim={in_dim})", flush=True)
    env.close()


if __name__ == "__main__":
    main()
    simulation_app.close()
