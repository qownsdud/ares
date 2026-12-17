# `rl_locomotion` — Unitree Go2 강화학습 보행 정책 및 `version3` 어댑터

Isaac Lab (v2.3.2 / `rsl_rl`)에서 직접 학습한 Unitree Go2 강화학습 보행 정책을 기존 `ares` (`version3`) 시스템에 최소 변경으로 통합하기 위한 **독립 패키지**입니다.
- `COLCON_IGNORE`를 포함해 ROS 2 `colcon build`에 영향을 주지 않으며, `int4/`·`isaacpjt/`·`src/`에 대한 코드 의존성이 0%입니다.
- 기존 파일 수정은 `int4/sim_2robots.py` 1개 파일(+24/-8줄, 기본값 `mixed_74k` 100% 유지)로 최소화했습니다.

---

## 1. 규약 비교 (`version3` `mixed_74k` vs Isaac Lab RL 정책)

| 항목 | `version3` 기본 (`mixed_74k`) | `rl_locomotion` (`v3_matched` / `rough_fast` / `flat_sprint`) |
|---|---|---|
| 관측 차원 | 45-D (선속도 없음, `ang*0.25`, `cmd*[0.5,1,1]`, `qd*0.05`) | 48-D (`flat_sprint`) / 235-D (`v3_matched`, `rough_fast` = 48-D + 187-ray `height_scan`), 스케일 1.0 |
| 관절 순서 | 다리별 (`FL(h,t,c), FR(...), RL(...), RR(...)`) | 관절종류별 (`FL/FR/RL/RR_hip`, `..._thigh`, `..._calf`) |
| 기본 자세 / 스케일 | `MOE_DEFAULT_POS` / `0.25` | hip `±0.1`, thigh `0.8(F)/1.0(R)`, calf `-1.5` / `0.25` |
| 액추에이터 | 단순 PD + 고정 토크 클립 | Isaac Lab `DCMotor` 속도-토크 포화 클립 (`KP=25.0, KD=0.5`, hip/thigh `23.7 Nm @ 30.1 rad/s`, calf `45.43 Nm @ 15.7 rad/s`) |
| 정지 안정화 | `calm >= 15` 고정 | `StandStillGate` (제동 감속 완료 후 기본 자세 고정) |

---

## 2. 디렉터리 구성

```text
rl_locomotion/
├── COLCON_IGNORE               # colcon build 제외
├── __init__.py
├── adapter.py                  # PolicyRunner (v3_matched / flat_sprint / rough_fast / dual), DCMotor, StandStillGate
├── test_adapter.py             # Isaac Sim 없이 실행하는 어댑터 단위 테스트
├── verify_step1.py             # step_test.py 동일 조건(마찰 0.5/0.5, 기본 go2.usd) 4종 단위 검증
├── compare_hospital_gui.py     # 실제 int4 병원 씬(C1~C3) mixed_74k vs v3_matched GUI 비교 벤치마크
├── scripts/
│   └── train_v3_matched.py     # Plan B: version3 맞춤형 235-D PPO Warm-Start/Resume 학습 스크립트
├── policies/                   # TorchScript 정책 (*.pt, .gitignore 대상)
│   ├── policy_v3_matched.pt    # 최종 채택 정책 (235-D -> 12-D)
│   ├── policy_flat_sprint.pt   # 1차 평지 고속 정책 (48-D -> 12-D)
│   └── policy_rough_fast.pt    # 1차 험지 고속 정책 (235-D -> 12-D)
└── results/                    # 단위 검증 · 학습 메타 · 병원 통합 비교 JSON
```

---

## 3. 강화학습 진행 과정 및 검증 결과

### 3.1 Step 1 사전 검증 (기존 1차 정책 진단)
`int4/tools/step_test.py`와 동일한 `version3` 물리 조건(바닥 마찰 `0.5/0.5`, 기본 `go2.usd`, 200 Hz 물리 / 50 Hz 정책, 지수필터 `0.65·old + 0.35·new`)에서 1차 Dual PPO 정책을 검증한 결과([results/step1_report.json](results/step1_report.json)):
- **`flat_sprint`**: 평지 직진·제동은 우수(기울기 5.98° 이하)하나, 순수 제자리 좌회전(`wz=+0.55, +0.90`)에서 발을 들지 못해 오차 95.9~99.9%로 회전 불능, 상자 `10/14 cm` 0/5.
- **`rough_fast`**: 평지 기울기 12.6~23.6°(Depth 폐기 임계 14° 초과), `wz=-0.90` 오차 29.8%, 저마찰 `10 cm` 2/5(전도 1회) / `14 cm` 1/5로 미달.
- **`dual`**: 험지 감지 및 5스텝 Cross-Fade 전환은 10/10회 정상 동작했으나, 전환 대상인 `rough_fast`의 턱/회전 한계로 미달.

### 3.2 Plan B 맞춤형 재학습 (`policy_v3_matched.pt`, 4라운드 누적)
`isaacpjt/policies/go2/rough_2026/model_1499.pt`(Actor+Critic 짝)에서 Warm-Start하여 `version3` 실운용 조건에 정합시킨 `train_v3_matched.py`로 학습(`RTX 5080 Laptop 16 GB`, `1536 envs`, GUI 표시):
- **물리/지형 정합**: 마찰 랜덤화 `(0.35, 1.20) / (0.35, 1.10)`, 평지 15% + 수직 상자(30%)·계단(35%)·잔해(15%)·경사(5%), `height_scan` 노이즈 `±0.02 m`
- **명령 분포 (`V3MatchedVelocityCommand`)**: 정지 10%, 순수 제자리 회전 25%, 저속 후진/대각 탈출 15%, 순수 옆걸음 10%, 일반 탐색 50%, 전환 주기 `(3.5, 6.0)s`
- **보상 보완**: `feet_air_time_with_yaw`(선속도·회전 모두 발 들기), `flat_orientation_l2`(수평 유지), `undesired_contacts`(허벅지·종아리 충돌 억제), `stand_still_joint_deviation`(정지 안정화)
- **라운드별 조정**:
  - **R1 (500 iter, 20.3분)**: `flat_ori=-1.2`, `undesired=-1.0`, `lin_vel_std=0.50` → 전도/끼임 0, 제자리 회전 오차 1.5~4.5%, 상자 `10 cm` 5/5 · `14 cm` 5/5 달성 (14 cm 기울기 27.2°)
  - **R2 (Resume 350 iter, 13.7분)**: 커리큘럼 고정(`6~15.5 cm`), `flat_ori=-2.2` → `10 cm` 기울기 13.7°로 대폭 감소
  - **R3 (Resume 350 iter, 14.0분)**: `8~18.5 cm` + `flat_ori=-4.5` + `undesired=-2.0` → 평지 4.88°, `10 cm` 11.84° 달성 (단 `lin_vel_std=0.45`로 저속 후진 `-0.15` 정지)
  - **R4 (Resume 250 iter, 9.7분, 최종 채택)**: `8~17 cm`, `flat_ori=-3.8`, `undesired=-1.8`, **`lin_vel_std=0.28`, `lin_vel_weight=2.40`** → 저속 후진·회전 표류·10/14 cm 기울기 전 항목 동시 합격

### 3.3 Step 1 최종 4종 단위 검증 비교 (`results/step1_v3_matched_r4.json`)

| 항목 | 합격 기준 | `rough_fast` (1차) | **`v3_matched` (최종 R4)** | 판정 |
|---|---|---:|---:|---|
| 평지 `0.35 / 1.00 m/s` 기울기 | ≤ 8°, 전도 0 | 12.62° / 9.58° | **4.42° / 5.68°** (`up_z<0.97` 0.0%) | PASS |
| 급정지 (`0.35 / 1.00 → 0`) | 전도 0 | 전도 0 (18.2° / 17.2°) | **전도 0** (제동거리 0.002 / 0.183 m) | PASS |
| 제자리 회전 `+0.55 / +0.90 / -0.90` 오차 | ≤ 20% | 8.9 / 7.4 / **29.8%** | **0.8 / 0.4 / 4.5%** | PASS |
| 제자리 회전 XY 표류 (5초) | ≤ 0.15 m | 0.116 / 0.102 / 0.134 m | **0.065 / 0.064 / 0.125 m** | PASS |
| 후진 `-0.35, -0.15` / 옆걸음 `±0.30` | 전도 0, 끼임 0 | 전도 0, 끼임 0 (기울기 23.6°) | **전도 0, 끼임 0** (기울기 ≤ 8.0°) | PASS |
| `10 cm` 상자 (`0.9 m/s`, 5회) | 5/5, ≤ 22° | 2/5 (전도 1, 77.6°) | **5/5, 평균 6.89° / 최악 7.05°** | PASS |
| `14 cm` 상자 (`0.9 m/s`, 5회) | ≥ 4/5, ≤ 22° | 1/5 (걸림 4, 33.8°) | **5/5, 평균 15.21° / 최악 21.49°** | PASS |
| 정책 1스텝 추론+187-ray 시간 | 50 Hz 여유 | 1.319 ms | **평균 1.349 ms / p95 1.897 ms** | PASS |

---

## 4. Step 3 실제 `int4` 병원 씬 통합 비교 (`mixed_74k` vs `v3_matched`)

전체 병원 씬(`--area full`, GUI 창 표시, DWA `half_width=0.25`, `depth_memory=8.0`, 로봇 2대, Level 3 화재 포함)에서 C1·C2·C3 코스를 동일 조건으로 주행한 결과([results/hospital_compare_report.json](results/hospital_compare_report.json)):

| 코스 | `mixed_74k` (도착 / 시간 / p95·최대 기울기 / 전도) | **`v3_matched`** (도착 / 시간 / p95·최대 기울기 / 전도) |
|---|---|---|
| **C1** (의자·잔해 많은 로비, 3지점) | 도착 / 26.8 s / 7.25° (최대 9.94°) / 0회 | **도착 / 26.0 s / 4.44° (최대 6.28°) / 0회** |
| **C2** (복도→좁은 문→90°+ 방→복귀, 2지점) | 도착 / 21.3 s / 5.13° (최대 8.51°) / 0회 | **도착 / 20.8 s / 4.44° (최대 5.13°) / 0회** |
| **C3** (긴 복도 직진+잔해·카트, 1지점) | 도착 / 27.3 s / 7.25° (최대 9.60°) / 0회 | **도착 / 26.0 s / 5.73° (최대 11.76°) / 0회** |
| **합산 시간 / `up_z<0.97` 비율** | 75.4 s / 0.0% | **72.8 s (-2.6 s) / 0.0%** |
| **평균 시뮬 RTF (GUI + 2대)** | 0.816 (최소 0.79) | **0.779** (최소 0.71, 235-D 2대 기준 -0.037) |

---

## 5. 실행 방법

### 전체 `int4` 통합 스택에서 새 정책 사용
```bash
# 권장: version3 맞춤형 단일 235-D 정책 (v3_matched)
python3 int4/run.py --sim "--policy v3_matched"

# 기존 기본값 (100% 기존 경로 유지)
python3 int4/run.py                      # 또는 --sim "--policy mixed_74k"

# 기타 어댑터 모드
python3 int4/run.py --sim "--policy dual"
python3 int4/run.py --sim "--policy flat_sprint"
python3 int4/run.py --sim "--policy rough_fast"
```

### 단위 테스트 · 검증 · 재학습
```bash
# 1) 어댑터 단위 테스트 (Isaac Sim 불필요)
PYTHONPATH=$PWD ~/isaacsim/python.sh rl_locomotion/test_adapter.py

# 2) 기존 저장소 회귀 테스트
python3 -m pytest -q tests

# 3) Step 1 4종 GUI 검증
DISPLAY=:1 PYTHONPATH=$PWD ~/isaacsim/python.sh rl_locomotion/verify_step1.py \
  --modes v3_matched --reps 5 --window --out rl_locomotion/results/step1_check.json

# 4) 실제 병원 씬 GUI 비교 (mixed_74k vs v3_matched)
source /opt/ros/jazzy/setup.bash
DISPLAY=:1 ROS_DOMAIN_ID=106 python3 rl_locomotion/compare_hospital_gui.py \
  --policies mixed_74k,v3_matched --courses C1,C2,C3

# 5) Plan B 강화학습 실행 (GUI 표시, Isaac Lab v2.3.2 필요)
DISPLAY=:1 PYTHONPATH=$PWD ~/isaacsim/python.sh rl_locomotion/scripts/train_v3_matched.py \
  --num-envs 1536 --iters 500 --warm-start model1499 --run-name custom_run
```
