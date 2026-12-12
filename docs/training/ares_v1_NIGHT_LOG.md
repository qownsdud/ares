# ares_v1 NIGHT_LOG (2026-12-11 밤 ~ 12-12 아침)

**현재 상태:** 1차 학습 완료 · 불합격 (갱신 12-12 11:36)  
**지금까지 가장 좋은 정책:** 1차 학습 `ares_v1_it1400` (평가 성공률 평균 0.79, HF 0.80)  
**브랜치:** https://github.com/qownsdud/ares/tree/feature/ares-v1-training

## 단계별 결과

| 단계 | 종료 시각 | iteration | 성공률 / 넘어짐 / terrain (마지막 100 평균) | 평가 성공률 ares vs HF | 합격 |
|---|---|---|---|---|---|
| 1차 학습 | 12-12 11:36 | 1499 | 0.92 / 0.08 / 5.37 | 0.77 vs 0.80 | 불합격 (eval>=HF 미달) |

## HF 정책 대비 평가 (1차 학습, `ares_v1_it1499` vs `hf_go2_rough`, 64 대)

지형: flat = 평지 마찰 0.8, rough = 거친 지형 중간 난이도 마찰 0.8, lowfric = 평지 마찰 0.4. 성공 = 안 넘어짐 AND 직선 오차 < 0.25 m/s AND 회전 오차 < 0.3 rad/s.

| 지형 (마찰) | 시나리오 | 성공률 ares / HF | 안 넘어짐 ares / HF | 직선 오차 ares / HF | 회전 오차 ares / HF | S1 밀림 m ares / HF | 몸 높이 ares / HF |
|---|---|---|---|---|---|---|---|
| flat | S1 정지 | 1.00 / 1.00 | 1.00 / 1.00 | 0.001 / 0.004 | 0.003 / 0.006 | 0.038 / 0.067 | 0.241 / 0.307 |
| flat | S2 직진 0.5 | 1.00 / 1.00 | 1.00 / 1.00 | 0.119 / 0.058 | 0.091 / 0.030 | - | 0.240 / 0.331 |
| flat | S3 직진 1.0 | 1.00 / 1.00 | 1.00 / 1.00 | 0.102 / 0.060 | 0.096 / 0.057 | - | 0.230 / 0.332 |
| flat | S4 회전 0.5 | 0.00 / 0.00 | 1.00 / 1.00 | 0.005 / 0.079 | 0.484 / 0.347 | - | 0.354 / 0.326 |
| flat | S5 직진 0.5 + 회전 0.3 | 1.00 / 1.00 | 1.00 / 1.00 | 0.097 / 0.060 | 0.072 / 0.041 | - | 0.237 / 0.329 |
| rough | S1 정지 | 1.00 / 1.00 | 1.00 / 1.00 | 0.002 / 0.004 | 0.004 / 0.009 | 0.042 / 0.067 | 0.243 / 0.305 |
| rough | S2 직진 0.5 | 0.56 / 1.00 | 1.00 / 1.00 | 0.263 / 0.074 | 0.070 / 0.052 | - | 0.229 / 0.324 |
| rough | S3 직진 1.0 | 0.95 / 1.00 | 0.95 / 1.00 | 0.119 / 0.070 | 0.107 / 0.068 | - | 0.232 / 0.329 |
| rough | S4 회전 0.5 | 0.00 / 0.00 | 1.00 / 1.00 | 0.008 / 0.038 | 0.479 / 0.432 | - | 0.342 / 0.330 |
| rough | S5 직진 0.5 + 회전 0.3 | 1.00 / 1.00 | 1.00 / 1.00 | 0.152 / 0.075 | 0.116 / 0.058 | - | 0.229 / 0.323 |
| lowfric | S1 정지 | 1.00 / 1.00 | 1.00 / 1.00 | 0.001 / 0.002 | 0.002 / 0.004 | 0.017 / 0.050 | 0.232 / 0.311 |
| lowfric | S2 직진 0.5 | 1.00 / 1.00 | 1.00 / 1.00 | 0.105 / 0.062 | 0.068 / 0.030 | - | 0.239 / 0.329 |
| lowfric | S3 직진 1.0 | 1.00 / 1.00 | 1.00 / 1.00 | 0.097 / 0.060 | 0.088 / 0.059 | - | 0.221 / 0.332 |
| lowfric | S4 회전 0.5 | 0.00 / 0.00 | 1.00 / 1.00 | 0.011 / 0.018 | 0.489 / 0.453 | - | 0.329 / 0.339 |
| lowfric | S5 직진 0.5 + 회전 0.3 | 1.00 / 1.00 | 1.00 / 1.00 | 0.081 / 0.060 | 0.075 / 0.035 | - | 0.235 / 0.327 |

## 가장 좋은 정책 파일

- 경로: `/home/rokey/ares_train/ares_v1_20261212_103055/exported/model_1400/policy.pt`
- sha256: `3dfac7ef80871000ecbad70460063751425d2a36e3d8802c73e884a774a1fa01`
- 단계 1차 학습, 평가 성공률 평균 0.79 (HF 0.80)
- 비교용 HF 정책: `/home/rokey/hf_policy/policy.pt` (sha256 3ddb62bd…)

## 재시도 내역

| 시각 | 이유 | 조치 | 결과 |
|---|---|---|---|
| 12-12 10:33 | 12-11 22:02 로그아웃으로 사용자 프로세스가 모두 종료 (linger 꺼짐), 마지막 iteration 386 | linger 켠 뒤 model_300.pt 에서 1200 iteration 재개 (사용자 지시) | 재시작 ares_v1_20261212_103055 |

## 학습 곡선

![ares_v1 학습 곡선](ares_v1_curves.png)

## 발생한 문제와 내일 확인할 것

- 12-11 22:02 로그아웃으로 학습 · 감독이 같이 꺼짐 → 12-12 10:30 model_300.pt 에서 재개. 재개하면 지형 단계가 처음처럼 무작위로 다시 배정되므로 (약 3.2 부터) terrain level 하락이 한 번 더 나타남
내일 할 일 (지금은 고치지 않음):
1. 정지 게이트 (StandStillGate) 제거 또는 대안 (명령 0 이면 정책 그대로 + 출력 저역통과 등). 게이트를 끄면 관절 되먹임
   흔들림이 생기므로 아래 2 와 같이 봐야 함
2. 브리지 물리 설정을 학습과 맞추는 실험 (control_loop_timing.md 표 3 의 2 → 3 → 4 순서, 하나씩, --obs-dump 정지 10 s)
3. 브리지 `--friction` 기본값 1.0 이 항상 발 마찰을 덮어쓰는 문제 + `elif` 때문에 `--match-train-friction` 이 무시되는 버그 수정
4. ares_v1 평가 결과 보고 v2 후보 검토 (stumbling 페널티, 정지 자세 페널티, flat_orientation 켜기)
5. 커밋 안 한 브리지 점검 옵션 (--obs-dump, --obs-override, --solver-iters) · isaaclab_check/obs_dump_isaaclab.py · compare_obs.py 정리 후 커밋 여부 결정
6. terrain level 이 3.5 → 0.4 로 떨어진 이유 (코드 · 로그만 읽고 분석, 12-11 22:10, 학습은 건드리지 않음)
   - 커리큘럼 규칙 (isaaclab_tasks/core/velocity/mdp/curriculums.py `terrain_levels_vel`, 리셋 때): 출발점에서 직선 거리
     > 4 m (지형 칸 8 m 의 절반) 이면 승급, < |리셋 순간 명령 xy| × 20 s × 0.5 이면 강등.
   - **원본에서도 같은 초반 하락이 정상**: HF 정책 (같은 Isaac Lab, 기본 설정) 학습표에서 terrain level 3.51 → 0.32 (it 150)
     → 1.41 (it 375) → 5.74 (it 750) → 5.80 (it 1499). 처음엔 잘 못 걸어서 거의 다 강등되고, 걷기를 배운 뒤 it 400~750 에 다시 올라감.
     ares_v1 은 it 150 에 0.63, it 331 에 0.46 (HF 보다 오히려 조금 높음). 지금까지는 원본과 같은 모양.
   - **ares_v1 에서 회복을 늦출 수 있는 것 = rel_heading_envs 0.5 (바꾼 설정 2 번)**: heading 이 아닌 env (절반) 는 회전 속도 ω 를
     10 s 동안 고정으로 받으므로, 몸 기준 직진 명령 + 고정 ω = 원을 돎 (반지름 v/|ω|). 출발점에서 멀어질 수 있는 거리는 최대 2v/|ω|.
     강등 기준 v × 10 s 보다 작아지는 조건이 |ω| > 0.2 → 명령을 완벽히 따라도 강등되는 env 가 이 절반 중 대략 80 % (두 구간 합쳐도 |ω| > 0.4 면 거의 확실),
     승급 (4 m) 은 v/|ω| > 1 이어야 해서 드묾. 원본 (heading 100 %) 은 목표 방향으로 돈 뒤 ω → 0 이라 거의 직선.
     → 걷기 실력과 상관없이 terrain level 평균이 원본보다 낮은 값에서 멈출 수 있음. 합격 기준 terrain ≥ 2.5 가 ares_v1 에는 불리할 수 있음.
   - rel_standing_envs 0.15: 명령 0 이면 강등 기준 0 → 강등 안 됨, 승급도 안 됨 (영향 작음, 중립).
   - track_ang_vel 1.0 · 마찰 · 질량: 강등 규칙과 직접 관계 없음. 낮은 마찰 env 는 속도 추종이 떨어져 강등이 조금 늘 수 있음.
   - 속도 추적 추이 (train_log.csv): 직선 오차 0.75 → 0.61 (it 50) → 0.56 (it 200) → 0.54 (it 324), 회전 오차 0.71 → 0.30,
     track_lin_vel 보상 0.00 → 0.66, 성공률 (시간 종료) 0.93, 에피소드 19.6 s. 걷기는 좋아지는 중, 넘어짐은 적음.
   - 확인할 것: (a) it 750 쯤 terrain level 이 HF 처럼 다시 오르는지 (train_log.csv), (b) heading / 비 heading env 를 나눠 terrain level 을 기록하면
     원인 확정 가능 (지금 로그엔 없음), (c) 바꾸려면 v2 후보: 비 heading env 의 강등 기준을 실제 명령 경로 길이 기준으로 하거나 heading 비율 복귀 —
     커리큘럼 변경이라 확인 후에만.
7. e273209 의 이름 기본값을 robot1/robot2 로 되돌린 뒤 feature/multi-robot push
   (세웅님 feat/C 와 이름 통일, /clock 추가로 use_sim_time 이 가능해졌다고 공유)
8. e1520d8: 두 대 브리지 actuator 를 PD 로 되돌린 상태 → 브리지 제어 루프 수정 때 재검토

## 시간순 기록

- 12-11 21:12 관측값 맞대기 (A Isaac Lab vs B/C 브리지) 끝 → ~/ares_logs/obs_check/REPORT.md
- 12-11 21:36 ares_v1 설정 (isaacpjt/isaaclab_train/) 작성, CPU 짧은 검증 (8 envs, 3 iteration) 통과:
  관측 235 (순서 기대와 같음), 행동 12, 바뀐 설정 5 개 확인, 로봇 재질 env 마다 하나 (정지 0.51~1.16, 운동 ≤ 정지),
  지형 1.0/1.0 multiply, base 질량 6.921 + 0.35~1.73 kg, train_log.csv · TensorBoard · run_info.json 생성,
  policy.pt (TorchScript) 내보내기 입력 235 → 출력 12 확인
- 12-11 21:45 평가 스크립트 (eval_policy.py) 시험: 지형 3 개 모두 동작. 문제 1 건 고침 — Kit 종료가 프로세스를 끝내서
  결과 CSV 가 안 남던 것 → 줄마다 저장으로 바꿈
- 노트북 절전: AC 전원일 때 sleep-inactive-ac-type = 'nothing' (절전 안 함), 바꾼 것 없음
- 12-11 21:40 [run_train] 학습 시작 num_envs=4096 max_iterations=1500  → /home/rokey/ares_train/ares_v1_20261211_214030
- 12-11 21:44 본 학습 확인 (iteration 59): 보상 -0.76 → 3.98 (처음 떨어지는 건 에피소드가 길어져 페널티가 쌓이는 정상 패턴), 에피소드 0.3 → 14.1 s, 지형 단계 1.78, 행동 std 0.63, GPU 5.6/15.5 GB, iteration 당 3.16 s → 예상 끝 23:00 (오전 8 시 전이라 1500 그대로). WARN 없음
- 12-11 21:41 덮개 (lid) 닫기 동작은 기본 suspend 라서, 학습 세션이 살아 있는 동안만 `systemd-inhibit --what=sleep:handle-lid-switch`
  로 막아 둠 (sudo 없이, 세션 끝나면 자동 해제). 영구로 바꾸려면 /etc/systemd/logind.conf 의 HandleLidSwitchExternalPower=ignore (sudo)
- 12-11 22:00 제어 루프 타이밍 비교 (코드만 읽음, 수정 없음) → ~/ares_logs/obs_check/control_loop_timing.md
  결론: 한 스텝 지연 없음, DCMotor 는 양쪽 200 Hz. 다른 점: 몸체 감쇠 · 최대 침투 해소 속도, CCD (브리지 켬), TGS 외력 반복 설정
- 12-11 21:44 학습 설정 코드 커밋 2f8b95b (feature/rl-train, push 안 함). 지금 도는 학습은 커밋 직전 같은 내용으로 시작 (run_info git = e1520d8 dirty)
- 12-11 21:55 [감독] 감독 시작: 1차 학습 /home/rokey/ares_train/ares_v1_20261211_214030 감시 (run_train.sh 가 학습 · 평가)
- 12-11 21:55 [감독] 밤샘 자동 진행 시작 (isaacpjt/isaaclab_train/night_supervisor.py, 60 s 마다 확인 · 5 분마다 NIGHT_LOG 갱신).
  규칙: 비정상 종료 → 마지막 체크포인트 재개 / OOM → 2048 로 재개 / NaN → 직전 체크포인트 + 학습률 × 0.5 / 10 분 정체 → 그 PID 만 종료 후 재개
  (종류별 2 회). 단계 끝마다 평가 → 판정 → 기록 → push. 불합격 + 06:30 전이면 1000 iteration 추가 (최대 2 회). 07:30 에 학습 중이면 멈추고 평가.
- 12-11 21:55 [감독] push 준비: 워크트리 ~/ares-v1-push, 브랜치 feature/ares-v1-training = feature/multi-robot (e1520d8) + 학습 코드 커밋.
  계정 YunYeong89 (gh 로그인 계정, 본인), 원격 qownsdud/ares. 참고: 이 브랜치에는 아직 push 안 했던 feature/multi-robot 커밋 e273209 · e1520d8 이 함께 올라감.
  push 흐름은 로컬 bare 저장소로 미리 시험 (.pt · 1 MB 넘는 파일 자동 제외 확인). force push 안 함, 다른 브랜치 push 안 함.
- 12-11 21:55 [감독] 참고: 1차 학습 iteration 260 에서 성공률 0.92 · 넘어짐 0.08 이지만 terrain level 0.4 (커리큘럼이 초반에 쉬운 지형으로 내림). 합격 기준 2.5 는 앞으로 올라가야 함
- 12-11 22:00 [수동] push 브랜치 다시 만듦 (첫 push 전): feature/ares-v1-training = 6fcfb3d (원격에 이미 있는 커밋) + 학습 코드 커밋 49077a0 만. e273209 · e1520d8 은 넣지 않음 (위 '함께 올라감' 기록은 취소). 학습 코드는 브리지 · launch · ui_web 에 의존하지 않음 (Isaac Lab 만 사용). 로컬 bare 저장소로 다시 dry run → 원격에 6fcfb3d → 49077a0 → 결과 커밋만 올라가는 것 확인. feature/multi-robot 와 두 커밋은 그대로
- 12-12 10:30 [run_train] 학습 시작 num_envs=4096 max_iterations=1200 resume=/home/rokey/ares_train/ares_v1_20261211_214030/model_300.pt → /home/rokey/ares_train/ares_v1_20261212_103055
- 12-12 10:33 [감독] 낮 마무리 스크립트 시작: /home/rokey/ares_train/ares_v1_20261212_103055 감시, 12:30 에 멈춤
- 12-12 11:29 [run_train] 학습 종료 코드 0 (/home/rokey/ares_train/ares_v1_20261212_103055)
- 12-12 11:29 [run_train] 평가 시작 /home/rokey/ares_train/ares_v1_20261212_103055
- 12-12 11:30 [감독] 학습 프로세스 끝: ok, 마지막 iteration 1499
- 12-12 11:31 [run_train] 평가 flat 종료 코드 0 (15 줄)
- 12-12 11:34 [run_train] 평가 rough 종료 코드 0 (15 줄)
- 12-12 11:36 [run_train] 평가 lowfric 종료 코드 0 (15 줄)
- 12-12 11:36 [run_train] 평가 끝: /home/rokey/ares_train/ares_v1_20261212_103055/eval/summary.md
- 12-12 11:36 [감독] 판정 불합격 {'success>=0.85': True, 'fall<=0.15': True, 'terrain>=2.5': True, 'eval>=HF': False} 학습 {'last_it': 1499, 'success': 0.91879862, 'fall': 0.081201363, 'terrain': 5.3689559, 'reward': 27.965374, 'ep_len': 19.07096, 'n': 100} 평가 {'policies': ['ares_v1_it1499', 'ares_v1_it1400', 'hf_go2_rough'], 'ares_v1_it1499': 0.7677083333333333, 'ares_v1_it1400': 0.7927083333333333, 'hf_go2_rough': 0.8, 'final': 'ares_v1_it1499', 'hf': 0.8, 'ares': 0.7677083333333333}
- 12-12 11:36 [감독] 마지막 정책 /home/rokey/ares_train/ares_v1_20261212_103055/exported/model_1499/policy.pt sha256 ab5fd2fc1d7a0536adc54402c4260e74c3d2e8bbeb9b6d64bc3ded080d0f97dc
- 12-12 11:36 [감독] 평가가 가장 좋은 정책 /home/rokey/ares_train/ares_v1_20261212_103055/exported/model_1400/policy.pt sha256 3dfac7ef80871000ecbad70460063751425d2a36e3d8802c73e884a774a1fa01
