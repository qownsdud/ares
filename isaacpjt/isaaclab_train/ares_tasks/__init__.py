"""ARES Go2 보행 과제 등록 (Isaac Lab 3.0 의 Isaac-Velocity-Rough-UnitreeGo2 를 상속, 원본 소스는 수정하지 않음).

  ARES-Velocity-Rough-Go2-v1       학습 (ares_v1: 기본값에서 5 개만 바꿈, ares_v1_env_cfg.py)
  ARES-Velocity-Rough-Go2-Play-v1  재생 · 평가 (play_mode: 관측 잡음 · 밀기 끔, 지형 5x5)
"""

import gymnasium as gym

gym.register(
    id="ARES-Velocity-Rough-Go2-v1",
    entry_point="isaaclab.envs:ManagerBasedRLEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.ares_v1_env_cfg:AresGo2RoughEnvCfg_V1",
        "rsl_rl_cfg_entry_point": f"{__name__}.agents:AresGo2RoughPPORunnerCfg_V1",
        "default_agent": "rsl_rl",
    },
)

gym.register(
    id="ARES-Velocity-Rough-Go2-Play-v1",
    entry_point="isaaclab.envs:ManagerBasedRLEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.ares_v1_env_cfg:AresGo2RoughEnvCfg_V1_PLAY",
        "rsl_rl_cfg_entry_point": f"{__name__}.agents:AresGo2RoughPPORunnerCfg_V1",
        "default_agent": "rsl_rl",
    },
)
