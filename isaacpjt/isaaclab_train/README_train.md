# ares_v1: Go2 보행 정책 직접 학습

Isaac Lab 3.0.0rc1 + Isaac Sim 6.1 (venv `~/il`, Python 3.12), rsl_rl PPO, PhysX (`physics=isaacsim_physx`).
기반 과제 `Isaac-Velocity-Rough-UnitreeGo2` (이 Isaac Lab 버전의 이름. 예전 이름 `Isaac-Velocity-Rough-Unitree-Go2-v0`).
Isaac Lab 원본 소스는 고치지 않고 상속해서 새 과제로 등록한다 (`ares_tasks/`).

| 과제 | 용도 |
|---|---|
| `ARES-Velocity-Rough-Go2-v1` | 학습 |
| `ARES-Velocity-Rough-Go2-Play-v1` | 재생 · 평가 (play_mode: 관측 잡음 · 밀기 끔, 지형 5x5) |

처음부터 학습 (Hugging Face 정책으로 초기화하지 않음). seed 42, num_envs 4096 (메모리 부족 시 2048), max_iterations 1500.

## 기본값에서 바꾼 것 (딱 5 개, `ares_tasks/ares_v1_env_cfg.py`)

| # | 항목 | 기본 | ares_v1 | 이유 |
|---|---|---|---|---|
| 1 | `commands.base_velocity.rel_standing_envs` | 0.02 | 0.15 | 명령 0 에서 60 s 에 0.46 m 밀림 |
| 2 | `commands.base_velocity.rel_heading_envs` | 1.0 | 0.5 | 회전 속도를 직접 받는 학습. 회전 추종 60~76 % |
| 3 | `rewards.track_ang_vel_z_exp.weight` | 0.75 | 1.0 | 회전 추종 강화 |
| 4 | 마찰 (`events.physics_material`) | 로봇 0.8/0.6 고정 (충돌체마다) | 로봇마다 정지 U(0.4, 1.2), 운동 U(0.4, 1.2) 후 min(정지, 운동) | 병원 바닥 마찰을 모름, 미끄러짐 |
| 5 | 몸체 질량 (`events.add_base_mass`) | base × log-U(0.8, 1.25) | base + U(0, 2) kg (add) | 센서 탑재 (팀 설계 문서) |

- 마찰: 지형 재질은 기본 그대로 정지 · 운동 1.0, combine multiply → 실제 발-바닥 마찰 = 로봇 값.
  Isaac Lab 기본 함수는 충돌체 (shape) 마다 버킷을 따로 뽑아서, 로봇 하나의 모든 충돌체에 같은 버킷을 주는
  `ares_tasks/events.py: randomize_material_per_robot` 로 바꿨다 (버킷 64 개, startup 에 한 번, `make_consistent=True`).
- 질량: base 기본 6.921 kg (공식 go2.usd) + 0~2 kg.
- 그대로 둔 것: 관측 235 (순서 포함), 행동 12, action scale 0.25, 기본자세, DCMotor (kp 25, kd 0.5,
  hip · thigh 23.7 N·m, calf 45.43 N·m), 200 Hz / decimation 4 (정책 50 Hz), 명령 범위 ±1.0, 지형 비율, 커리큘럼,
  밀기, 종료 조건, 나머지 보상. 체크포인트 간격만 100 (기본 50, 학습에는 영향 없음).

### 관측 (학습 전 확인, `setup_report.json`)

| 순서 | 항목 | 개수 | rough_2026/env.yaml |
|---|---|---|---|
| 1 | base_lin_vel | 3 | 같음 |
| 2 | base_ang_vel | 3 | 같음 |
| 3 | projected_gravity | 3 | 같음 |
| 4 | velocity_commands | 3 | 같음 |
| 5 | joint_pos (기본자세 기준) | 12 | 같음 |
| 6 | joint_vel | 12 | 같음 |
| 7 | actions (직전) | 12 | 같음 |
| 8 | height_scan (17 × 11, clip ±1) | 187 | 같음 |
| | 합 | 235 | 235 |

### 보상 (학습 전 실제 값, `setup_report.json`)

| 항목 | rough_2026 (HF) | ares_v1 |
|---|---|---|
| track_lin_vel_xy_exp | 1.5 | 1.5 |
| track_ang_vel_z_exp | 0.75 | **1.0** |
| lin_vel_z_l2 | -2.0 | -2.0 |
| ang_vel_xy_l2 | -0.05 | -0.05 |
| dof_torques_l2 | -0.0002 | -0.0002 |
| dof_acc_l2 | -2.5e-7 | -2.5e-7 |
| action_rate_l2 | -0.01 | -0.01 |
| feet_air_time | 0.01 | 0.01 |
| flat_orientation_l2 | 0.0 | 0.0 |
| dof_pos_limits | 0.0 | 0.0 |

v2 후보 (지금은 넣지 않음): 걸려 넘어짐 (stumbling) 페널티, 정지 중 자세 유지 페널티, flat_orientation_l2 켜기.

## PPO 설정 (Isaac Lab 기본 `UnitreeGo2RoughPPORunnerCfg` 그대로)

| 항목 | 값 |
|---|---|
| actor / critic | MLP [512, 256, 128], ELU, 관측 정규화 없음, init_std 1.0 |
| num_steps_per_env | 24 (iteration 당 4096 × 24 = 98,304 스텝) |
| learning_rate | 1.0e-3, schedule adaptive (desired_kl 0.01) |
| num_learning_epochs / num_mini_batches | 5 / 4 |
| clip_param / entropy_coef / value_loss_coef | 0.2 / 0.01 / 1.0 (clipped value loss) |
| gamma / lam / max_grad_norm | 0.99 / 0.95 / 1.0 |
| init_at_random_ep_len | True |
| rsl-rl-lib | 5.4.1 |

## 실행

```bash
cd ~/ares-multi
isaacpjt/isaaclab_train/run_train.sh                  # tmux 세션 ares_train 에서 학습 → 끝나면 평가 자동
tmux attach -t ares_train                              # 보기 (나오기: Ctrl-b d)
tmux send-keys -t ares_train C-c                       # 멈추기 (마지막 체크포인트 저장)
isaacpjt/isaaclab_train/run_train.sh --resume ~/ares_train/ares_v1_<시각>/model_400.pt   # 재개 (새 폴더)
isaacpjt/isaaclab_train/run_train.sh --max-it 1000 --num-envs 2048
isaacpjt/isaaclab_train/run_train.sh --eval-only ~/ares_train/ares_v1_<시각>             # 평가만
tensorboard --logdir ~/ares_train                      # 학습 곡선
```

- 다른 Isaac (Isaac Sim 5.1 브리지, Isaac Lab) 이 돌고 있으면 시작하지 않는다 (GPU 공유 금지).
- 메모리 부족 (CUDA OOM, 종료 코드 99) 이면 폴더 이름에 `_oom` 을 붙이고 num_envs 2048 로 한 번 다시 시작.
- 짧은 검증: `~/il/bin/python isaacpjt/isaaclab_train/train_ares.py --run-root ~/ares_train/smoke --task ARES-Velocity-Rough-Go2-v1 --num_envs 8 --max_iterations 3 --device cpu physics=isaacsim_physx`

## 결과 파일 (`~/ares_train/ares_v1_<날짜시각>/`)

| 파일 | 내용 |
|---|---|
| `train.log` | 콘솔 출력 전체 |
| `events.out.tfevents.*` | TensorBoard |
| `train_log.csv` | iteration 마다: 시각, 평균 보상, 에피소드 길이 (s), 성공률, 넘어짐률, 직선 · 회전 속도 오차, 지형 단계, 보상 항목별 평균, 행동 표준편차, iteration 시간, GPU 메모리 |
| `warnings.log` | WARN 줄 (보상 NaN, 에피소드 길이 200 iteration 그대로, 행동 표준편차 > 1.0 이고 계속 커짐, GPU 메모리 95 % 초과 / OOM) |
| `model_<it>.pt` | rsl_rl 체크포인트 (100 iteration 마다 + 마지막) |
| `exported/model_<it>/policy.pt`, `exported/policy.pt` | TorchScript (입력 235 → 출력 12), 마지막 것이 `exported/policy.pt` |
| `run_info.json` | 과제, seed, num_envs, 바꾼 설정 5 개, git 커밋, Isaac Sim · Isaac Lab · rsl_rl 버전, 시작 · 끝 시각 |
| `setup_report.json` | 관측 항목 · 순서, 보상 가중치, 명령 설정, 몇 env 의 실제 로봇 재질, base 질량 |
| `params/` | env · agent 설정 전체 (yaml) |
| `eval/` | `results.csv`, `summary.md`, `learning_curves.png`, `policy_compare.png` |

성공률 = 시간 종료 / (시간 종료 + 몸통 접촉). Isaac Lab 의 `Episode_Termination/*` 는 "마지막 에피소드가 그 이유로 끝난 env 비율" 이라
iteration 안의 값을 평균해서 쓴다.

## 평가 (`eval_policy.py`, 학습 뒤 자동)

Play 과제, 로봇 64 대, 랜덤화 · 관측 잡음 끔. 정책: ares_v1 마지막 + 중간 체크포인트 중 학습 보상이 가장 높은 것 + HF (`~/hf_policy/policy.pt`).

| 시나리오 | 명령 | 시간 |
|---|---|---|
| S1 | 정지 | 20 s |
| S2 | 직진 0.5 m/s | 20 s |
| S3 | 직진 1.0 m/s | 20 s |
| S4 | 회전 0.5 rad/s | 10 s |
| S5 | 직진 0.5 + 회전 0.3 | 20 s |

지형: flat (평지, 로봇 0.8/0.6), rough (학습 거친 지형, 난이도 0.4~0.6 = 커리큘럼 중간), lowfric (평지, 마찰 0.4).
지표: 성공률 (안 넘어짐 AND 직선 오차 < 0.25 m/s AND 회전 오차 < 0.3 rad/s, 처음 1 s 제외), 안 넘어진 비율, 직선 · 회전 오차,
실제/명령 비율, S1 정지 밀림, 디딤 중 발 미끄러짐 (접촉력 > 1 N), 몸 높이 (높이 스캔 바닥 기준), 무릎 (calf) 평균 각도.
