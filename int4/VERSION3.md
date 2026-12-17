# ARES version3

`origin/version2` (4dfd885) 에 이 PC 의 `feature/dwa-tune` (multi-pc 포함) 과 `feature/yolo-conf` 를 합친 브랜치입니다.
옵션 없이 `python3 int4/run.py` 만 실행하면 아래 기본값으로 돕니다.

## 1. version2 대비 바뀐 점
| 바뀐 것 | 내용 | 실험 |
|---|---|---|
| **DWA 몸 폭 띠 반폭 0.25 m (기본)** | A* 막힘 부풀리기 (0.28 m 설정, 버림이라 실제 0.25 m) 와 맞춰, 같은 틈을 A* 는 된다 · DWA 는 안 된다로 다르게 봐서 오락가락하던 것을 줄임. C4 의자 코스: 반폭 0.33 은 90 s · 되돌기 7번 · 문틀 접촉, 0.25 는 18~31 s · 문틀 0.11 m 이상 | E40 |
| **딛을 수 있는 칸 판단 + DWA 연결 (기본, --step-layer --step-dwa)** | 매퍼가 자기 칸이 0.15 m 안 낮은 곳보다 0.12 m 넘게 높은 칸을 막힘 (100) 으로 보고, 로봇 둘레 3 m 의 그 칸을 DWA 장애물 점으로 넘김 (의자 받침 · 낮은 막대). 오늘 C4 · C2 확인 주행은 모두 켜고 돎 | E39, E40, E41, E44 |
| **DWA 큰 회전 멈춤 (기본, --dwa-turn-stop)** | 고른 방향이 60° 넘게 틀어지고 몸 앞 0.45 m 안에 장애물 점 (깊이 기억 · step_cells 포함) 이 있으면 전진 0, 회전만. 큰 회전 중 앞으로 걸어 머리 (0.34 m 앞) 가 선반에 쓸려 들어가던 것을 막음. C4 3번 선반 · 받침 · 문틀 접촉 0, C2 멈춤 늘지 않음 | E43, E44 |
| **DWA 깊이 기억 8 s (기본)** | 8 초 안에 본 깊이 장애물 칸도 채점 (카메라 시야에서 벗어난 낮은 장애물에 다시 붙지 않게) | E36 |
| 두 PC 실행 | `ares_bringup` launch (`pc_a` / `pc_b`), `run.py --pc/--only`, heartbeat (feature/multi-pc) | — |
| `--people` 음수 | 사람 자리 첫 숫자가 음수여도 실행이 꺼지지 않음 | — |
| 컨트롤러 버그 | 안 B 칸 목록을 두 번 읽다 다른 스레드가 바꾸면 컨트롤러가 죽던 것 (안 B · DWA 연결을 켰을 때만) | E40 |
| YOLO conf 옵션 | `--yolo-conf` (기본 0.35 그대로), launch `yolo_conf` | E37 |
| 실험 옵션 (기본 꺼짐) | 아래 3장 | E38~E40 |

## 2. 기본값
| 항목 | 기본값 | 바꾸는 옵션 |
|---|---|---|
| 정찰로봇 탐색 이동 | 우리 경량 DWA (`--drive dwa`) | `--drive nav2` |
| 그 밖의 이동 | Nav2: 기지 복귀 · 비켜서기 (DWB), robot2 보급 (RPP) | — |
| DWA 반폭 | 0.25 m | `--dwa-half-width 0.33` (version2 값) |
| DWA 깊이 기억 | 8 s | **끄기: `--dwa-depth-memory 0`** (launch: `dwa_depth_memory:=0`) |
| DWA 큰 회전 멈춤 | 켬 | **끄기: `--no-dwa-turn-stop`** |
| YOLO + 열화상 사람 거르기 (`--thermal-gate`) | 켬 (팀 열화상 `go2_thermal_ros.py` · 화재 장면 · 카메라 6° · rqt 비교 창이 함께 뜬다. 열화상 자세 가중치 `isaacpjt/runs/person_thermal/yolo11n-pose.pt` 가 없으면 저절로 끔) | **끄기: `--no-thermal-gate`** |
| 딛을 수 있는 칸 판단 (안 B) | 켬, 입력 깊이 | **끄기: `--no-step-layer`**, 입력 `--step-src ray\|both` |
| 안 B 칸을 DWA 장애물로 | 켬 | **끄기: `--no-step-dwa`** |
| 낮은 장애물 비용 | 끔 | `--dwa-low-cost <무게>` |
| 멈춰 있을 때 자세 (시뮬) | policy | `--sim "--stand-mode freeze"` |
| 탐색 목표 | SCOPE | `--explorer legacy` |
| 위치 추정 | SLAM on | `--slam off` / `shadow` |
| 구역 | 병원 전체 | `--area part` |
| 시간 제한 | 없음 | `--time-limit 3600` |
| 맵 | 불 맵 | — |
| 사람 찾기 | YOLO recall, imgsz 640, conf 0.35, 사람 위 조명 켬 | `--yolo-conf 0.5` 등 |
| ROS_DOMAIN_ID | 102 | 환경변수 |
| 기록 폴더 | `~/ares_logs/version2_<날짜_시각>` (이름은 version2 그대로) | `--log` |

version2 와 똑같이 돌리려면: `python3 int4/run.py --dwa-half-width 0.33 --dwa-depth-memory 0 --no-dwa-turn-stop --no-step-layer --no-step-dwa --no-thermal-gate` (테스트 `test_run_commands_unchanged_since_4dfd885` 가 이 명령이 version2 와 글자까지 같은지 본다).
`--dwa-config <JSON>` 을 주면 그 파일 값이 위 두 기본보다 앞선다.

## 3. 옵션 (기본 꺼짐)
| 옵션 | 하는 일 | 실험 |
|---|---|---|
| `--step-src depth\|ray\|both` (안 B 는 기본 켬) | 안 B 입력. ray/both 면 시뮬에 아래로 기울인 광선 라이다 (18줄 × 360, 0.3~2.5 m) 를 켬. 광선만은 가짜 막힘이 없지만 의자 받침을 절반만 잡고 RTF −0.1 | E39 |
| `--astar-lethal <m>`, `--astar-ceil` | A* 막힘 부풀리기 / 칸 수 올림. 0.30 이상은 실제 지도에서 사람 있는 구역 (71~86 m²) 입구를 막음 → 쓰지 않음 | E40 |
| `--dwa-config <JSON>` | DWA 값 바꾸기 | E36 |
| `--dwa-low-cost <무게>` | (`--step-layer --step-dwa` 와 함께) 낮은 칸 (주변보다 0.05~0.12 m 높음) 위를 지나는 궤적 점수를 깎음. 1번씩 비교로는 효과 없음, 무게 6 은 문틀 접촉 → 쓰지 않음 | E41 |
| `--yolo-conf` | YOLO 기준 | E37 |
시뮬 `--sim "--step-rays"` 는 `--step-src ray` 가 알아서 붙임. 시험 도구: `int4/tools/dwa_course.py` (코스 C1~C4, 예전 비교와 같게 반폭 0.33 · 기억 0 · 큰 회전 멈춤 끔으로 돔. 계획 `"defaults": true` 면 run.py 기본값).

## 4. 두 PC 실행
```bash
# PC B (터미널 1) → PC A (터미널 2), 같은 ROS_DOMAIN_ID
ros2 launch ares_bringup pc_b.launch.py
ros2 launch ares_bringup pc_a.launch.py            # 옵션: dwa_half_width:=0.33 dwa_depth_memory:=0 yolo_conf:=0.35 people:="..."
# launch 없이
python3 int4/run.py --pc pc_b
python3 int4/run.py --pc pc_a
```
자세한 것은 `int4/MULTI_PC.md`. 처음 받으면 `colcon build --symlink-install` 과 `frontend` 빌드 (dist 는 저장소에 없음).

## 5. 관련 실험 기록 (`int4/slam_records/`)
E36 DWA 조정 · 깊이 기억, E37 YOLO conf, E38 걷기 시험 (떠 있는 막대 높이), E39 딛을 수 있는 칸 판단 · 광선 라이다, E40 A* 부풀리기 · DWA 띠 폭, E41 낮은 장애물 비용, E43 선반 머리 접촉 원인, E44 큰 회전 멈춤.

## 6. 다음에 할 일
- 탐지 기록 옵션 (YOLO 후보 · 판정 기록), 전등 (헤드램프) 시험 옵션: 아직 없음.
- E37 의 '14/15' 결론 고치기 (누운 사람은 발 기준이라, 몸 가운데 기준이면 15/15).
- 광선 라이다를 GPU 한 번에 쏘기 (Warp) 로 RTF 회복, 의자 앉는 판 아래 받침을 보는 방법.
- A* · DWA 여백을 더 맞추는 방법 후보 (E39 README).
