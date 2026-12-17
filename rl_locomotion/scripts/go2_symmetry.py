"""Exact Left-Right Mirror Symmetry for Unitree Go2 (235-D obs, 12-D action).

Go2 Isaac Lab joint ordering (type-grouped):
  0: FL_hip,   1: FR_hip,   2: RL_hip,   3: RR_hip
  4: FL_thigh, 5: FR_thigh, 6: RL_thigh, 7: RR_thigh
  8: FL_calf,  9: FR_calf, 10: RL_calf, 11: RR_calf

Under Left-Right reflection across the XZ plane (y -> -y):
  - FL (0,4,8) <-> FR (1,5,9), RL (2,6,10) <-> RR (3,7,11)
  - Hip abduction joints [0,1,2,3] negate sign; thigh/calf pitch joints keep sign.
  - height_scan (187 = 11 Y x 17 X, GridPatternCfg ordering='xy') flips along Y (dim=1).
"""

from __future__ import annotations

import torch

_GO2_LR_PERM = [1, 0, 3, 2, 5, 4, 7, 6, 9, 8, 11, 10]


def _mirror_go2_joints_lr(j: torch.Tensor) -> torch.Tensor:
    out = j[..., _GO2_LR_PERM].clone()
    out[..., :4] *= -1.0
    return out


def _mirror_go2_obs_lr(obs: torch.Tensor) -> torch.Tensor:
    out = obs.clone()
    dev = out.device
    # lin_vel_b (vx, -vy, vz)
    out[:, 0:3] *= torch.tensor([1.0, -1.0, 1.0], device=dev, dtype=out.dtype)
    # ang_vel_b (-wx, wy, -wz)
    out[:, 3:6] *= torch.tensor([-1.0, 1.0, -1.0], device=dev, dtype=out.dtype)
    # proj_gravity (gx, -gy, gz)
    out[:, 6:9] *= torch.tensor([1.0, -1.0, 1.0], device=dev, dtype=out.dtype)
    # vel_command (cmd_vx, -cmd_vy, -cmd_wz)
    out[:, 9:12] *= torch.tensor([1.0, -1.0, -1.0], device=dev, dtype=out.dtype)
    # joint pos_rel, vel, last_action
    out[:, 12:24] = _mirror_go2_joints_lr(out[:, 12:24])
    out[:, 24:36] = _mirror_go2_joints_lr(out[:, 24:36])
    out[:, 36:48] = _mirror_go2_joints_lr(out[:, 36:48])
    # height_scan (187 = 11x17, ordering='xy' -> flip Y axis dim=1)
    if out.shape[1] >= 235:
        out[:, 48:235] = out[:, 48:235].view(-1, 11, 17).flip(dims=[1]).reshape(-1, 187)
    return out


def _mirror_go2_actions_lr(actions: torch.Tensor) -> torch.Tensor:
    return _mirror_go2_joints_lr(actions)


@torch.no_grad()
def compute_symmetric_states(env=None, obs=None, actions: torch.Tensor | None = None):
    """2x Left-Right symmetry augmentation compatible with rsl_rl TensorDict or Tensor obs."""
    if obs is not None:
        if isinstance(obs, torch.Tensor):
            obs_aug = torch.cat([obs, _mirror_go2_obs_lr(obs)], dim=0)
        else:
            # TensorDict (rsl_rl 3.x)
            batch_size = obs.batch_size[0]
            obs_aug = obs.repeat(2)
            for key in obs.keys():
                val = obs[key]
                obs_aug[key][:batch_size] = val
                obs_aug[key][batch_size:] = _mirror_go2_obs_lr(val)
    else:
        obs_aug = None

    if actions is not None:
        actions_aug = torch.cat([actions, _mirror_go2_actions_lr(actions)], dim=0)
    else:
        actions_aug = None

    return obs_aug, actions_aug
