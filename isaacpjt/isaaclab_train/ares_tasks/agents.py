"""ares_v1 PPO 설정: Isaac Lab 기본 (UnitreeGo2RoughPPORunnerCfg) 그대로. 학습 기록용 값만 바꾼다."""

from isaaclab.utils import configclass

from isaaclab_tasks.core.velocity.config.go2.agents.rsl_rl_ppo_cfg import UnitreeGo2RoughPPORunnerCfg


@configclass
class AresGo2RoughPPORunnerCfg_V1(UnitreeGo2RoughPPORunnerCfg):
    def __post_init__(self):
        super().__post_init__()
        self.experiment_name = "ares_v1"
        self.seed = 42
        self.max_iterations = 1500
        self.save_interval = 100        # 체크포인트 100 iteration 마다 (기본 50, 학습에는 영향 없음)
