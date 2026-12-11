"""ares_v1: Isaac-Velocity-Rough-UnitreeGo2 (Isaac Lab 3.0) 에서 딱 5 개만 바꾼다.

  1 commands.base_velocity.rel_standing_envs 0.02 → 0.15   (명령 0 에서 60 s 에 0.46 m 밀림)
  2 commands.base_velocity.rel_heading_envs  1.0  → 0.5    (회전 속도 명령을 직접 받는 env 를 늘림)
  3 rewards.track_ang_vel_z_exp.weight       0.75 → 1.0    (회전 추종 강화)
  4 events.physics_material: 로봇 0.8/0.6 고정 → 로봇마다 정지 U(0.4, 1.2), 운동 ≤ 정지 (make_consistent)
      지형 재질은 기본 그대로 정지 · 운동 1.0, combine multiply → 실제 발-바닥 마찰 = 로봇 값
  5 events.add_base_mass: base 질량 × U_log(0.8, 1.25) → base 질량 + U(0, 2) kg (센서 탑재)

관측 235 (순서 포함) · 행동 12 · action scale 0.25 · 기본자세 · DCMotor · 200 Hz / decimation 4 ·
명령 범위 ±1.0 · 지형 · 커리큘럼 · 밀기 · 종료 · 나머지 보상은 기본값 그대로 (부모 클래스).
"""

from isaaclab.managers import EventTermCfg as EventTerm
from isaaclab.utils import configclass

from isaaclab_tasks.core.velocity.config.go2.rough_env_cfg import UnitreeGo2RoughEnvCfg

from .events import randomize_material_per_robot

FRICTION_RANGE = (0.4, 1.2)
ADDED_MASS_KG = (0.0, 2.0)

# run_info.json · README 에 그대로 적는 바꾼 설정 5 개 (기본값 → ares_v1)
CHANGES = [
    {"key": "commands.base_velocity.rel_standing_envs", "default": 0.02, "ares_v1": 0.15,
     "reason": "명령 0 에서 60 s 에 0.46 m 밀림"},
    {"key": "commands.base_velocity.rel_heading_envs", "default": 1.0, "ares_v1": 0.5,
     "reason": "회전 속도를 직접 받는 학습. 회전 추종 60~76 %"},
    {"key": "rewards.track_ang_vel_z_exp.weight", "default": 0.75, "ares_v1": 1.0, "reason": "회전 추종 강화"},
    {"key": "events.physics_material", "default": "robot static 0.8 / dynamic 0.6 (fixed, per shape)",
     "ares_v1": "per robot static U(0.4,1.2), dynamic U(0.4,1.2) then min(static, dynamic); terrain 1.0 multiply",
     "reason": "병원 바닥 마찰을 모름, 미끄러짐"},
    {"key": "events.add_base_mass", "default": "base mass x log-uniform(0.8, 1.25)",
     "ares_v1": "base mass + uniform(0, 2) kg", "reason": "센서 탑재 (팀 설계 문서)"},
]


@configclass
class AresGo2RoughEnvCfg_V1(UnitreeGo2RoughEnvCfg):
    def __post_init__(self):
        super().__post_init__()
        cmd = self.commands.base_velocity
        cmd.rel_standing_envs = 0.15                                    # 1
        cmd.rel_heading_envs = 0.5                                      # 2
        self.rewards.track_ang_vel_z_exp.weight = 1.0                   # 3
        old = self.events.physics_material                              # 4
        self.events.physics_material = EventTerm(
            func=randomize_material_per_robot,
            mode="startup",
            params={
                "asset_cfg": old.params["asset_cfg"],
                "static_friction_range": FRICTION_RANGE,
                "dynamic_friction_range": FRICTION_RANGE,
                "restitution_range": (0.0, 0.0),
                "num_buckets": old.params["num_buckets"],
                "make_consistent": True,
            },
        )
        terrain_mat = self.scene.terrain.physics_material               # 기본 그대로인지 확인만
        assert (terrain_mat.static_friction, terrain_mat.dynamic_friction, terrain_mat.friction_combine_mode) == (
            1.0, 1.0, "multiply"), terrain_mat
        mass = self.events.add_base_mass.params                         # 5
        mass["mass_distribution_params"] = ADDED_MASS_KG
        mass["operation"] = "add"
        mass["distribution"] = "uniform"


@configclass
class AresGo2RoughEnvCfg_V1_PLAY(AresGo2RoughEnvCfg_V1):
    """재생 · 평가용: Isaac Lab play_mode (env ≤ 50, 관측 잡음 끔, 밀기 · 외력 끔, 지형 5x5 커리큘럼 없음).
    eval_policy.py 는 여기서 마찰 · 질량 랜덤화도 끈다."""

    def __post_init__(self):
        super().__post_init__()
        self.play_mode()
