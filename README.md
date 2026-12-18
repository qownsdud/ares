# ARES

<div>

**ARES(Autonomous Reconnaissance & Emergency Supply)** — 재난 현장 자율 정찰 및 다중 로봇 협업 구조 시스템 (ROKEY 협동3 A1 팀)<br/>
4족 보행 로봇 Go2 두 대가 화재·붕괴 병원을 나눠 맡습니다. **1호기(정찰)** 가 스스로 탐색하며 요구조자를 찾고, 관제가 판단하면 **2호기(보급)** 가 구조물품을 전달한 뒤 둘 다 기지로 복귀합니다.

</div>

<br/>

## SKILLS

![Ubuntu_24.04](https://img.shields.io/badge/Ubuntu_24.04-E95420?style=flat-square&logo=ubuntu&logoColor=white)
![ROS2_Jazzy](https://img.shields.io/badge/ROS2_Jazzy-22314E?style=flat-square&logo=ros&logoColor=white)
![Nav2](https://img.shields.io/badge/Nav2-22314E?style=flat-square&logo=ros&logoColor=white)
![Isaac_Sim_5.1](https://img.shields.io/badge/Isaac_Sim_5.1-76B900?style=flat-square&logo=nvidia&logoColor=white)
![Python_3.12](https://img.shields.io/badge/Python_3.12-3776AB?style=flat-square&logo=python&logoColor=white)
![NumPy](https://img.shields.io/badge/NumPy-013243?style=flat-square&logo=numpy&logoColor=white)
![PyTorch](https://img.shields.io/badge/PyTorch-EE4C2C?style=flat-square&logo=pytorch&logoColor=white)
![YOLO11](https://img.shields.io/badge/YOLO11-111F68?style=flat-square)
![React_19](https://img.shields.io/badge/React_19-20232A?style=flat-square&logo=react&logoColor=61DAFB)
![TypeScript](https://img.shields.io/badge/TypeScript-3178C6?style=flat-square&logo=typescript&logoColor=white)
![Vite](https://img.shields.io/badge/Vite-646CFF?style=flat-square&logo=vite&logoColor=white)
![rosbridge](https://img.shields.io/badge/rosbridge-22314E?style=flat-square)
![SQLite](https://img.shields.io/badge/SQLite-003B57?style=flat-square&logo=sqlite&logoColor=white)
![pytest](https://img.shields.io/badge/pytest-0A9EDC?style=flat-square&logo=pytest&logoColor=white)
![Vitest](https://img.shields.io/badge/Vitest-6E9F18?style=flat-square&logo=vitest&logoColor=white)

<br/>

## 🚒 프로젝트 소개

- 화재·연기·붕괴 잔해가 있는 병원에서 사람이 먼저 들어가기 어려운 **초기 수색**을 로봇 두 대가 나눠 맡습니다.
- 정찰로봇은 탐색과 탐지만, 보급로봇은 물자 전달만 맡습니다. 두 로봇을 묶는 것은 **임무 상태 머신(`mission_fsm`)** 입니다.
- 구조물품을 보낼지는 로봇이 아니라 **관제가 판단**합니다. 판단이 없으면 15초 뒤 자동으로 지원합니다.
- Isaac Sim 디지털 트윈에서 검증합니다. GPU가 없는 PC에서는 같은 임무 노드를 **가짜 로봇·가짜 센서**로 돌려 볼 수 있습니다.

### ✨ 핵심 기술 포인트

| 포인트 | 내용 |
|---|---|
| 🛰 두 가지 실행 | **통합 실행** (`integration/run_ares.sh`, Isaac Sim): 정찰 탐색은 SCOPE 가 목표를 고르고 DWA 로 걷습니다 (slam_toolbox 지도·위치). 기지 복귀·비켜서기·보급로봇은 Nav2. **GPU 없는 데모** (`ares_mission` · `ares_planning` launch): A\* 경로 + Pure Pursuit, 가짜 Go2 |
| 🧭 임무 상태 머신 | ROS 없이 테스트하는 순수 로직(`mission_logic`)과 ROS 노드(`mission_fsm`)를 나눴습니다. 대기 → 출동 준비 → 탐색 → 요구조자 발견 → 물자 전달 → 복귀 → 완료 |
| 🗺 최단 탐색 동선 | (GPU 없는 데모의 방 목록 탐색) 첫 방은 임무마다 랜덤, 나머지는 지도 위 **A\* 경로 거리**로 기지 복귀까지 가장 짧은 순서 (방 12곳까지 정확한 최적, Held-Karp) |
| 🚦 두 로봇 교통 규칙 | 4 m 안에서 마주 오면 정찰로봇이 길 옆으로 비켜서고, 멈춘 로봇에 1.6 m 까지 다가가면 멈춰 기다립니다. 멀어지면 다시 갑니다 |
| 🙋 관제 판단 | 후보마다 **지원 / 취소**. 2호기가 바쁘면 대기열에 넣고, 15초 동안 판단이 없으면 자동 지원 |
| ⏱ 시간 제한·기록 | 제한 시간이 지나면 새 일은 받지 않고 두 로봇 모두 복귀 → 도착하면 종료하고 결과를 JSON으로 저장. 통합 실행은 **기본 제한 없음**: 탐색이 끝나면 복귀 → 종료·저장 (`--time-limit 초` 로 켬) |
| 🖥 관제 웹 | rosbridge로 지도·로봇·경로·후보·로그를 실시간으로 보고, 출동·정지·초기화·목표 지정을 보냅니다 |

<br/>

## 🧊 주요 기능

| 번호 | 기능 | 설명 |
|---|---|---|
| 1 | 임무 시작·초기화 | `/start_mission` → 로봇·매퍼 초기화 서비스 → 출동 조건(지도·odom·서버) 확인 → 탐색 시작 |
| 2 | 자율 탐색·주행 이력 | 통합 실행: SCOPE 탐색 + DWA 걷기 + SLAM, 복귀·보급로봇은 Nav2. GPU 없는 데모: 탐색 지점을 A\* 로 계획하고 Pure Pursuit 로 따라갑니다. 지나온 길을 기록합니다 |
| 3 | 조난자 후보 탐지 | 열화상·RGB(YOLO)로 사람 후보를 찾아 `/victim/candidate` 로 보냅니다 |
| 4 | 신규 조난자 판별 | 같은 사람이 여러 번 잡히면 하나로 묶습니다 (`victim_merge_radius`) |
| 5 | 접근·정지 | 후보 0.8 m 앞까지 다가가 멈춥니다 |
| 6 | 출발 지점 기준 이동 거리 | 기지에서 요구조자까지 거리 (지금은 직선 거리로 대신) |
| 7 | 구조물품 지원 판단 | 관제 **지원 / 취소** (`/confirm_victim`), 15초 뒤 자동 처리 |
| 8 | 지원 로봇 출동·대기 | 2호기 출동, 바쁘면 대기열, 전달 후 다음 후보 또는 복귀 |
| 9 | 발견·지원 결과 보고 | 후보별 판단·지원 결과를 `/report_victim` 으로 보고 |
| 10 | 탐색 재개·중복 목록 갱신 | 후보 확인이 끝나면 멈췄던 탐색을 이어 갑니다 |
| 11 | 시간 제한 종료·결과 저장 | 제한 시간 → 복귀 → `~/ares_logs/mission_<id>.json` 저장 (통합 실행은 기본 제한 없음: 탐색 끝 → 복귀 → 저장) |

<br/>

## 🚨 예외 처리

문제가 생겨도 **임무가 멈춰 버리지 않고 다음 단계로 넘어가게** 만들었습니다. 상황별로 로봇이 어떻게 움직이는지 정리했습니다.
<sub>표시: 🟢 두 실행 공통 · 🔵 통합 실행 (`integration/run_ares.sh`) · ⚪ GPU 없는 데모</sub>

**👤 관제 판단**

| 이런 일이 생기면 | 이렇게 처리합니다 |
|---|---|
| 관제가 후보를 15초 동안 판단하지 않음 🟢 | 자동으로 **지원** 처리 (`confirm_timeout_action` 으로 취소로도 바꿀 수 있음) |
| 2호기가 이미 다른 요구조자에게 가는 중 🟢 | 새 후보는 **대기열**에 넣고, 전달이 끝나면 차례로 출동 |

**🧭 이동 · 길 찾기**

| 이런 일이 생기면 | 이렇게 처리합니다 |
|---|---|
| 정찰로봇이 탐색 중 10초 동안 못 움직임 (가구에 낌 등) 🔵 | 2.5초씩 뒤 · 왼뒤 · 오른뒤 · 앞으로 번갈아 **몸을 빼고** 탐색을 이어 감 |
| 기지로 돌아오는 길이 막힘 🔵 | 복귀를 포기하지 않음. 뒤로 물러나기 · 제자리 회전 · 잠시 대기 후 **다시 복귀 시도** |
| 목표까지 길이 없음 (벽 · 모르는 곳 · 지도 밖) ⚪ | 플래너가 `NO_PATH` 를 알리고 로봇은 멈춤 |
| 10초 동안 목표에 가까워지지 않음 ⚪ | 추종 노드가 `FAILED` 를 알림 |
| 탐색 지점에 못 감 (위 두 경우) ⚪ | 같은 지점을 **한 번 더** 시도하고, 또 실패하면 그 지점은 건너뜀 |

**🤝 두 로봇이 만날 때**

| 이런 일이 생기면 | 이렇게 처리합니다 |
|---|---|
| 좁은 길에서 마주 옴 🟢 | 정찰로봇이 **길 옆으로 비켜서서** 기다림 (자리가 없으면 제자리 정지) → 멀어지면 다시 출발 |
| 멈춰 있는 로봇 쪽으로 다가감 🟢 | 1.6 m 앞에서 멈춰 기다림 |

**⏱ 시작 · 종료**

| 이런 일이 생기면 | 이렇게 처리합니다 |
|---|---|
| 지도나 로봇 위치가 아직 안 들어옴 🟢 | **출동 버튼이 눌리지 않음**. 웹에 빠진 조건을 보여 줌 |
| 출동 준비 중 초기화 실패 🟢 | `출동 준비 실패` 로그를 남기고 대기 상태로 돌아감 |
| 제한 시간이 지남 (제한 시간을 켰을 때) 🟢 | 새 일은 받지 않고 둘 다 복귀. 정해진 시간(`return_timeout_s`) 안에 못 오면 그 자리에서 종료하고 결과 저장 |

**🔌 연결 끊김**

| 이런 일이 생기면 | 이렇게 처리합니다 |
|---|---|
| 로봇에 속도 명령이 0.5초 동안 안 옴 🔵 | 시뮬레이터가 그 로봇을 **바로 세움** |
| 2-PC 실행에서 관제 PC 신호가 1.5초 동안 끊김 🔵 | 정찰로봇 속도를 0 으로 막음 → 신호가 다시 오면 이어서 움직임 |

### 🔀 플로우차트

![플로우차트: 관제 웹 · mission_fsm · 정찰로봇 · 보급로봇 임무 흐름](docs/images/diagrams/flowchart.png)

<br/>

## 🧩 시스템 구조

![시스템 아키텍처](docs/images/diagrams/system_architecture.png)

| 폴더 | 내용 | 실행 |
|---|---|---|
| `src/ares_bringup` | 단일 PC (`full_mission`) 및 2-PC 분리 (`pc_a` GPU 시뮬 / `pc_b` 관제) 통합 launch | `ros2 launch ares_bringup pc_a.launch.py` / `pc_b.launch.py` |
| `src/ares_mission` | 임무 상태 머신(승인 요구조자 1~5 순번), 로봇 작업 서버, 단독 관제 launch (`control_station`) | `ros2 launch ares_mission control_station.launch.py` |
| `src/ares_planning` | A\* 경로 계획 (`path_planner`), 지도 읽기·부풀리기 | `ros2 launch ares_planning web_nav_demo.launch.py` |
| `src/ares_control` | Pure Pursuit 경로 추종 (`path_follower`), 가짜 Go2 (`fake_go2`) | 위 launch 가 함께 띄움 |
| `src/ares_interfaces` | 메시지·서비스·액션 정의 | `colcon build` |
| `frontend` | 관제 웹 (Vite + React + TS) — [frontend/README.md](frontend/README.md) | `npm run build` / `npm run dev` |
| `integration` | 멀티로봇 통합 시뮬레이션 · 탐색 · 브리지 (`sim_2robots.py` · `run.py` · `stack_cmds.py` · `mission_bridge.py` · SCOPE + DWA + SLAM) | `integration/run_ares.sh` 또는 `python3 integration/run.py` |
| `rl_locomotion` | 최종 RL 보행 정책(`policy_v3_highspec.pt`, 96.02/100) · 어댑터(회전 안정화/계단 회전 방지) · 요구조자 5종 포즈 · 3카메라 통합 뷰어 · 무깜빡임 열화상 브리지 *(상세 학습 기록은 `rl` 브랜치)* | `integration/run_ares.sh` 자동 연동 |
| `isaac_sim` | Isaac Sim 병원 씬·화재·열화상 핵심 에셋/스크립트 (`COLCON_IGNORE`) | `sim_2robots.py` 내부 호출 |

### 🚀 최종 원클릭 실행 (단일 PC & 시뮬레이션/관제 PC 분리)

```bash
# 1) 단일 PC 전체 실행 (기본)
integration/run_ares.sh

# 2) 2-PC 분리 실행 (상세: docs/MULTI_PC.md)
#    관제 PC (CPU 전용, GPU/YOLO 불필요): SLAM + Nav2 + mission_fsm + rosbridge + 관제 웹 + heartbeat
integration/run_ares.sh --pc pc_b
#    시뮬레이션 PC (GPU): Isaac Sim(v3_highspec) + 열화상 + 3카메라 창(GO2 Tri-View) + heartbeat
integration/run_ares.sh --pc pc_a
```
- **ROS 2 Launch 방식 2-PC 분리**: `ros2 launch ares_bringup pc_b.launch.py` (관제 PC) / `ros2 launch ares_bringup pc_a.launch.py` (시뮬레이션 PC), 또는 단독 관제 `ros2 launch ares_mission control_station.launch.py`.
- **자동 기동 구성**: Headless Isaac Sim(`policy_v3_highspec.pt`, 화염 회피 콜라이더 7곳, 계단 벽체 밀봉 2곳, 현실 포즈 요구조자 5명) + 무깜빡임 열화상 + 3카메라 통합 창(`GO2 Tri-View`) + 관제 웹(`http://localhost:5175/`).
- **관제 요구조자 번호**: 사람이 승인(지원)한 첫 요구조자부터 `1 ~ 5`번 순차 부여(대기 `?`, 취소 `×`).
- **브랜치 안내**: `main`(최종 정리본), `rl`(RL 학습 스크립트 · `EXPERIMENTS.md` · 벤치마크 JSON · 체크포인트), `version4`/`version5`(이전 마일스톤 스냅샷).

<details>
<summary>📦 디렉터리 구성 펼쳐보기</summary>

```text
ares/
├── README.md                         # 최종 시스템 아키텍처 · 설치 · 원클릭 실행법
├── .gitignore                        # 로그/캐시/임시파일 차단
│
├── rl_locomotion/                    # [강화학습 보행 · 포즈 · 3카메라 확장 모듈] (COLCON_IGNORE)
│   ├── adapter.py                    #   v3_highspec 어댑터 + 회전 안정화 + 계단 회전 방지
│   ├── person_poses.py               #   요구조자 5종 포즈 (stand/stand_wave/sit/sit_wall/crouch)
│   ├── dwa_highspec.json             #   고속 정책용 DWA 설정
│   ├── view_3cams.py                 #   3카메라 통합 뷰어 (1인칭 RGB + 열화상 + 3인칭)
│   ├── thermal_bridge/               #   무깜빡임 열화상 브리지 (상대경로)
│   └── policies/
│       └── policy_v3_highspec.pt     #   최종 RL 보행 정책 (1.2 MB)
│
├── integration/                      # [멀티로봇 통합 시뮬레이션 · 탐색 · 브리지]
│   ├── run_ares.sh                   #   최종 원클릭 실행 스크립트 (단일 PC & --pc pc_a|pc_b)
│   ├── run.py, stack_cmds.py         #   스택 통합 런처 (단일 PC & pc_a/pc_b 분리)
│   ├── sim_2robots.py                #   Go2 2대 시뮬 + 화염 회피 + 계단 벽체 밀봉 + 요구조자 5명
│   ├── mission_bridge.py             #   탐색 ↔ 관제 FSM 브리지 + multi-PC heartbeat 연동
│   ├── heartbeat.py, stack_proc.py   #   2-PC 연결 감시 · 프로세스 그룹 관리
│   ├── scope_explorer_dwa.py ...     #   SCOPE 탐색 · DWA · SLAM 필터/매퍼 · Nav2
│   └── config/                       #   Nav2 / SLAM / SCOPE / RViz 설정
│
├── src/                              # [ROS 2 패키지 (colcon build)]
│   ├── ares_bringup/                 #   pc_a / pc_b / full_mission launch 및 노드 진입점
│   ├── ares_control/                 #   Pure Pursuit 경로 추종 · fake_go2
│   ├── ares_interfaces/              #   VictimCandidate · ConfirmVictim · ReportVictim · RobotTask
│   ├── ares_mission/                 #   임무 FSM (승인 요구조자 1~5 순번) · control_station launch
│   └── ares_planning/                #   A* 경로 계획 · grid_map
│
├── frontend/                         # [관제 웹 대시보드 (React/Vite, COLCON_IGNORE)]
│
├── isaac_sim/                        # [Isaac Sim 씬 · 화재 · 열화상 핵심 자산] (COLCON_IGNORE)
│   ├── assets/                       #   필수 Go2 3D 에셋 (68 MB)
│   ├── config/                       #   화재 설정 JSON (hospital_fire_config.json)
│   ├── models/yolo11n.pt             #   기본 YOLO11n 가중치 (--yolo base 예비용, 기본은 recall)
│   ├── scenes/                       #   hospital_fire_disaster.usd + 텍스처
│   ├── scripts/                      #   런타임 의존 스크립트 14개
│   ├── policies/mixed_moe_cts_74k/   #   비교용 기본 보행 정책 1개
│   └── runs/person_thermal/
│       └── yolo11n-pose.pt           #   열화상 런타임 필수 가중치 (*.pt 는 커밋되지 않음: 따로 받아 둘 것)
│
├── docs/                             # [문서 및 아카이브] (MULTI_PC.md, VERSION1~3.md, images/)
└── tests/                            # [단위 · 통합 테스트]
```

</details>

<br/>

## 📡 모듈 간 통신

<details>
<summary>ROS2 인터페이스 (ares_interfaces, 4개) 펼쳐보기</summary>

| 인터페이스 | 이름 | 용도 |
|---|---|---|
| msg | `VictimCandidate` | 후보 번호 · 위치(map) · 신뢰도 · 출처(thermal/rgb/fake) · 영상 한 장 |
| srv | `ConfirmVictim` | 관제 판단: `SUPPORT=0` 지원 / `CANCEL=1` 취소 |
| srv | `ReportVictim` | 후보별 최종 보고: 판단 · 지원 여부 · 탐지·판단 시각 · 기지 기준 거리 |
| action | `RobotTask` | 로봇 한 대에 일 주기: `EXPLORE` · `APPROACH` · `SUPPORT` · `RETURN` · `STOP` (피드백: 남은 거리) |

</details>

<details>
<summary>토픽 · 서비스 펼쳐보기</summary>

| 이름 | 타입 | 방향 |
|---|---|---|
| `/start_mission` · `/mission/stop` · `/mission/reset` | std_srvs/Trigger | 웹 → mission_fsm |
| `/mission/robotN/start` · `/mission/robotN/stop` | std_srvs/Trigger | 웹 → mission_fsm (로봇 한 대만) |
| `/confirm_victim` | ConfirmVictim | 웹 → mission_fsm |
| `/report_victim` | ReportVictim | mission_fsm → 보고 수신 쪽 |
| `/victim/candidate` | VictimCandidate | 탐지 → mission_fsm |
| `/robotN/navigate` | NavigateToPose (action) | robot_task_server → path_planner |
| `/robotN/plan` · `/robotN/plan_status` | nav_msgs/Path · String | path_planner → follower · 웹 |
| `/robotN/cmd_vel` · `/robotN/odom` · `/robotN/scan` | Twist · Odometry · LaserScan | follower ↔ Go2 |
| `/map` | OccupancyGrid (TRANSIENT_LOCAL) | 매퍼 → costmap · 웹 |
| `/hospital/map` | OccupancyGrid (TRANSIENT_LOCAL) | map_server(공식 병원) → fake_mapper · 웹 |
| `/robotN/reset` · `/mapper/reset` | std_srvs/Trigger | mission_fsm → 가짜 Go2 · 매퍼 (출동 · 초기화 때) |

</details>

<details>
<summary>네트워크 펼쳐보기</summary>

| 주소 | 용도 |
|---|---|
| `ws://localhost:9090` | rosbridge (launch 인자 `port:=` 로 변경) |
| `http://localhost:5173` | 관제 웹 개발 서버 (`?ws=ws://IP:9090` 으로 다른 PC 의 rosbridge 연결) |
| `http://localhost:5175` | 통합 실행(`integration/run_ares.sh`) 때 관제 웹 (`WEB_PORT` 로 변경) |
| `ROS_DOMAIN_ID` | 팀원끼리 겹치지 않게 각자 다른 값 사용 (우리 조는 101 ~ 107). 기본값: `integration/run_ares.sh` 101, `python3 integration/run.py` 직접 실행 102. 환경변수로 덮어씀 |

</details>

<br/>

## 🖥 화면

![병원 지도 관제 화면](docs/images/hospital_demo/hospital_map.png)

| 영역 | 내용 |
|---|---|
| 임무 제어 (왼쪽) | 출동 조건 확인, 임무 단계 (이동 → 탐지 → 보급로봇 지원 → 마무리), 출동 · 정지 · 초기화 |
| 지도 관제 (가운데) | **병원 지도** (공식 병원 지도 위 실시간 위치) · **매퍼 지도** (로봇이 본 곳만 드러남) · **SLAM 지도** 전환, 계획 경로 · 지나온 길 · 후보 표시, 목표 지정 |
| 로봇 상태 (오른쪽) | 두 로봇 위치 · 방향 · 속도 · 현재 일, 로봇별 출동 · 정지 |
| 구조 후보 | 후보 영상 · 신뢰도 · 위치, **지원 / 취소** 버튼, 자동 지원까지 남은 시간 |
| 이벤트 로그 | 시스템 · 정찰 · 보급 로그를 최신순으로, 유형 필터 · 페이지 |
| RGB / 합성 열화상 | 정찰로봇 전방 RGB 와 합성 열화상을 나란히 표시, 접기 · 크게 보기. 3.5초 넘게 영상이 안 오면 "영상 수신 대기 중" |

<br/>

## 🚀 시작하기

### 요구 사항

- Ubuntu 24.04 + ROS 2 Jazzy, Nav2 (`map_server`, `lifecycle_manager`, `costmap_2d`), `rosbridge_suite`
- Node.js 20 이상 (관제 웹)
- Isaac Sim 시험만: NVIDIA GPU + Isaac Sim 5.1. 최종 보행 정책 `rl_locomotion/policies/policy_v3_highspec.pt` 는 레포에 들어 있고, YOLO 가중치 일부는 따로 받아야 합니다 (아래 "Isaac 통합 실행 준비")

```bash
sudo apt install ros-jazzy-nav2-map-server ros-jazzy-nav2-lifecycle-manager \
                 ros-jazzy-nav2-costmap-2d ros-jazzy-rosbridge-suite
```

### 개발 환경 구축

```bash
git clone https://github.com/qownsdud/ares.git && cd ares
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install                 # build/ install/ log/ 는 커밋하지 않음
source install/setup.bash
cd frontend && npm install && cd ..              # 처음 한 번
```

| 다른 실행 | 명령 |
|---|---|
| 작은 테스트 지도로 임무 | `ros2 launch ares_mission mission_demo.launch.py rosbridge:=true` |
| 지도 클릭 → 경로 계획 → 이동만 | `ros2 launch ares_planning web_nav_demo.launch.py` (아래 "웹 데모 실행") |
| Isaac 실제 Go2 + 임무 | `ros2 launch ares_mission mission_real.launch.py map:=<지도.yaml>` |
| Isaac 로봇 2대 통합 | `integration/run_ares.sh` (2-PC 분리: [docs/MULTI_PC.md](docs/MULTI_PC.md)) |

| 설정 | 통합 실행 (`integration/config/mission_integration.yaml`) | GPU 없는 데모 (`mission_carter_hospital.yaml`) | 설명 |
|---|---|---|---|
| `time_limit_s` | 제한 없음 (`--time-limit 초` 로 켬) | 600 | 임무 제한 시간 [s] (`mission.yaml` 은 팀 합의 180) |
| `explore_random` · `explore_optimize` | false · false (SCOPE 자율 탐색) | true · true | 첫 방 랜덤 + 나머지 최단 동선 |
| `confirm_timeout_s` · `confirm_timeout_action` | 15 · SUPPORT | 15 · SUPPORT | 관제 판단이 없을 때 자동 처리 |
| `yield_dist` · `resume_dist` | 2.5 · 3.0 m | 4.0 · 4.5 m | 마주 오면 비켜서는 거리 · 다시 가는 거리 |
| `random_victims` · `random_decoys` | — (Isaac 장면의 요구조자 5명) | 2 · 1 | 가짜 요구조자 · 오탐 수 |

터미널 로그 시각은 `[2026-12-14 17:09:11.615]` 처럼 나옵니다 (`RCUTILS_CONSOLE_OUTPUT_FORMAT` 으로 바꿀 수 있음).

### Isaac 통합 실행 준비 (GPU PC, 처음 한 번)

`integration/run_ares.sh` 는 사람 탐지(YOLO)용 Python 가상환경이 없으면 바로 멈춥니다. 관제 PC(`--pc pc_b`)는 필요 없습니다.

```bash
# 1) YOLO 가상환경 (run_ares.sh 가 ~/ares_yolo_venv → ~/yolo_venv 순서로 찾음, 또는 YOLO_PY=/경로/python)
python3 -m venv ~/yolo_venv && ~/yolo_venv/bin/pip install -r integration/requirements-yolo.txt

# 2) SCOPE 탐색기 라이브러리 (기본 ~/scope_pylibs, SCOPE_PYLIBS 로 변경)
sudo apt install python3-numpy python3-scipy
python3 -m pip install --target ~/scope_pylibs --no-deps -r integration/requirements-scope.txt

# 3) 띄울 명령만 확인 (아무것도 켜지 않음)
python3 integration/run.py --print-commands
```

새로 클론하면 없는 파일 (`*.pt` 는 `.gitignore` 로 커밋되지 않음):

| 파일 | 놓을 곳 | 없으면 |
|---|---|---|
| 열화상 사람 자세 가중치 `yolo11n-pose.pt` | `isaac_sim/runs/person_thermal/` | 열화상 거르기(`--thermal-gate`)가 꺼지고 YOLO 만으로 사람을 판정 (`[thermal-gate] 끔` 한 줄만 나옴) |
| 사람 탐지 가중치 `go2_person_yolo11n_recall.pt` | `~/ares_models/` | 처음 실행 때 `origin/test1` 브랜치에서 자동으로 꺼냄 (`git fetch origin` 필요). 안 되면 `--yolo base` |
| 병원 지도 `hospital_fire_disaster.yaml` + `.png` | `~/ares_maps/` | GPU 없는 웹 데모만 해당. 다른 곳이면 `map:=` 로 지정 |

### 테스트

```bash
source /opt/ros/jazzy/setup.bash && source install/setup.bash
python3 -m pytest -q src/ares_mission/test src/ares_planning/test src/ares_control/test tests
cd frontend && npm test && npx tsc -b            # 웹 로직 · 타입 검사
```

pytest **405개** (`src` 3개 패키지 181 + `tests/` 224), 웹 vitest **86개** (2026-12-18 확인).
모두 Isaac Sim · GPU 없이 돕니다. `tests/integration/golden_commands_4dfd885.json` 은 `integration/run.py` 가 만드는 실행 명령의 기준값입니다.

### 로그 · 결과

| 무엇 | 위치 |
|---|---|
| 통합 실행 로그 (노드별 `*.log`, `sim.log`) | `~/ares_logs/ares_<모드>_<날짜_시간>/` (`run.py` 직접 실행은 `~/ares_logs/version2_<날짜_시간>/`) |
| 탐색 · 주행 기록 (`scope_ticks.csv` · `scope_goals.csv` · `pose_est.csv` · `home_retry.csv` · `dwa_ticks.csv` 등) | 위 실행 로그와 같은 폴더 (`INTEGRATION_OUT`). 노드를 따로 띄우면 `~/ares_logs/integration/` |
| 임무 결과 | `~/ares_logs/mission_<id>.json` |
| 관제 · 임무 기록 (SQLite, `mission_recorder`) | `~/ares_logs/ares.db`. `control_station` · `mission_demo` · `mission_real` launch 에서만 기록 (`integration/run_ares.sh` 통합 실행은 띄우지 않음) |

시작하자마자 꺼지면 먼저 `sim.log` 끝부분을 봅니다: `tail -n 50 ~/ares_logs/<폴더>/sim.log`

### 자주 막히는 곳

| 증상 | 확인 · 해결 |
|---|---|
| `YOLO_PY 가상환경을 찾을 수 없습니다` | 위 "Isaac 통합 실행 준비" 1) 진행, 또는 `YOLO_PY=/경로/python integration/run_ares.sh` |
| 시작 때 `[thermal-gate] 끔: 열화상 사람 자세 가중치 없음` | 실행은 되지만 열화상 거르기가 꺼진 상태. `yolo11n-pose.pt` 를 `isaac_sim/runs/person_thermal/` 에 둠 |
| 다른 팀원 로봇·지도가 섞여 보임 | `ROS_DOMAIN_ID` 가 겹침. 각자 다른 값으로 (`ROS_DOMAIN_ID=103 integration/run_ares.sh`) |
| 웹이 안 뜨거나 rosbridge 연결 실패 | 5175 · 9090 포트를 이미 쓰는 중 (`ss -ltnp \| grep -E '5175\|9090'`). 이전 실행을 끄거나 `WEB_PORT` · `ROSBRIDGE_PORT` 변경 |
| 폴더 이름이 바뀐 뒤 빌드·실행 오류 | `rm -rf build install log && colcon build --symlink-install` 후 새 터미널에서 `source install/setup.bash` |

<br/>

## 📚 실험 기록

아래는 기능별로 따로 확인한 실행 방법과 결과입니다.

<details>
<summary>🗺 웹 데모 실행 (지도 클릭 → 경로 계획 → 가짜 로봇 이동) 펼쳐보기</summary>

Isaac 없이 관제 웹에서 병원 지도를 클릭하면 A\* 경로가 계획되고, 가짜 Go2(`fake_go2`)가 그 경로를 따라가는 모습을 실시간으로 봅니다.
토픽은 Nav2 규격에 맞췄으므로, 나중에 Nav2 또는 실제 Go2 브리지로 노드만 바꿔 끼우면 됩니다.

```
웹 UI ──/robot1/goal_pose──▶ path_planner ──/robot1/plan──▶ path_follower ──/robot1/cmd_vel (20 Hz)──▶ fake_go2
  ▲  ◀──/robot1/plan_status──┘      ▲   ▲                         │  follow_status                 │
  │                                 │   └─────────────────────────┘                                │
  │   /map (map_server, TRANSIENT_LOCAL)        /robot1/odom (50 Hz) ◀─────────────────────────────┘
  └── rosbridge (ws://localhost:9090) ── /map, /robot1/plan, /robot1/odom, /robot1/plan_status, /robot1/goal_pose
TF: map → odom (static, 항등) → base_link (fake_go2)
```

| 토픽 | 타입 | 방향 |
|---|---|---|
| `/map` | nav_msgs/OccupancyGrid (TRANSIENT_LOCAL) | map_server → planner, UI |
| `/robot1/goal_pose` | geometry_msgs/PoseStamped, `frame_id: map` | UI → planner |
| `/robot1/plan` | nav_msgs/Path, `frame_id: map` | planner → follower, UI |
| `/robot1/cmd_vel` | geometry_msgs/Twist, 20 Hz | follower → fake_go2 |
| `/robot1/odom` | nav_msgs/Odometry, 50 Hz | fake_go2 → planner, follower, UI |
| `/robot1/plan_status` | std_msgs/String (TRANSIENT_LOCAL): `PLANNING` · `NO_PATH` · `FOLLOWING` · `ARRIVED` · `FAILED` | planner → UI (follower 상태는 planner가 `follow_status`를 받아 중계) |

### 준비 (처음 한 번)

```bash
sudo apt install ros-jazzy-nav2-map-server ros-jazzy-nav2-lifecycle-manager ros-jazzy-rosbridge-suite
# Node.js 20 이상 (frontend/README.md 참고)
```

지도 파일(yaml + png)은 레포에 넣지 않습니다. 기본 경로는 `~/ares_maps/hospital_fire_disaster.yaml`이고, 다른 곳에 있으면 `map:=`으로 지정합니다.

### 실행

```bash
# 터미널 1 (레포 루트): 빌드 + 데모 실행
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch ares_planning web_nav_demo.launch.py
#   map:=/경로/지도.yaml   start_x:=-4.8 start_y:=4.0 start_yaw:=0.0   port:=9090

# 터미널 2: 웹 UI
cd frontend
npm install        # 처음 한 번
npm run dev        # http://localhost:5173  (다른 PC의 rosbridge: http://localhost:5173/?ws=ws://IP:9090)
```

웹에서는 지도 오른쪽 아래 **목표 지정**(또는 `G` 키)을 켜고 지도를 클릭합니다. 누른 채 끌면 목표 방향을 정합니다.
벽·미지 칸을 클릭하면 발행하지 않고 경고를 띄웁니다. 상태는 지도 오른쪽 위 배지에 표시되고, `NO_PATH`는 빨간색입니다.

### 웹 없이 확인 (터미널 3)

```bash
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 topic echo /robot1/plan_status                      # 상태 보기 (따로 띄워 두기)

# 목표 보내기 (--once 는 구독자 1개(planner)만 기다린다. 웹 화면의 목표 마커까지 바꾸려면 웹을 연 상태에서 -w 2)
ros2 topic pub --once /robot1/goal_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: map}, pose: {position: {x: -14.0, y: 4.0}, orientation: {w: 1.0}}}"

ros2 topic echo --once /robot1/odom --field pose.pose.position   # 도착 위치
ros2 topic hz /robot1/odom                                          # 50 Hz
ros2 run tf2_ros tf2_echo map base_link                            # TF 연결 확인
```

### 확인 결과 (2026-12-11, Ubuntu 24.04 / Jazzy, 지도 `hospital_fire_disaster.yaml` 1540×880칸, 0.05 m/칸)

시작 위치 (-4.8, 4.0)에서 위 `ros2 topic pub` 명령으로 목표를 차례로 보냈습니다.

| 목표 | plan_status | 경로 | 도착 odom | 목표까지 |
|---|---|---|---|---|
| (-14.0, 4.0) | PLANNING → FOLLOWING → ARRIVED (14.6 s) | 점 94개 | (-13.82, 3.93) | 0.197 m |
| (8.0, 3.0) | PLANNING → FOLLOWING → ARRIVED (~33 s) | 22.8 m, 점 230개, 계획 22 ms | (7.86, 2.87) | 0.195 m |
| (-14.0, 4.0) (8.0, 3.0에서 출발) | PLANNING → FOLLOWING → ARRIVED (~34 s) | 22.7 m, 점 229개 | (-13.82, 3.97) | 0.188 m |
| (-12.5, 12.4) 벽(미지 칸) | PLANNING → **NO_PATH** | 빈 경로 (추종 중지) | 제자리 | — |
| (100.0, 3.0) 지도 밖 | PLANNING → **NO_PATH** | 빈 경로 | 제자리 | — |

- planner 로그에 이유가 남습니다: `plan_status: NO_PATH (목표 (-12.50, 12.40) 가 미지 칸입니다)`
- 이동 중에 NO_PATH가 되면 로봇이 멈춥니다 (속도 0.27 → 0.0 m/s 확인).
- 주기: `/robot1/odom` 50.0 Hz, `/robot1/cmd_vel` 20.0 Hz. TF `map → base_link` 정상.
- 웹 UI(headless Chrome으로 확인): 지도 방향이 맞음(로봇이 planner와 같은 복도 위), 커서 좌표 표시, 미지 칸 클릭은 경고만 뜨고 발행 안 됨, (-14, 4) 클릭 → 이동 중 → 도착 배지, NO_PATH 빨간 배지.
- 테스트 (당시 기준, `ares_ui` 는 지금 `ares_mission` 에 합쳐졌고 `ui_web` 은 지금 `frontend`): `ares_planning` 43, `ares_control` 14, `ares_ui` 43 (pytest), `ui_web` 63 (vitest) 모두 통과.

</details>

<br/>

## 🤝 팀원 소개

<table>
  <tr><th>이름</th><th>주요 업무 · 기술 스택</th></tr>
  <tr>
    <td align="center" width="130"><b>배준영</b><br/>(팀장)</td>
    <td>
      <ul>
        <li>Isaac Sim 병원 재난 씬에서 Go2 두 대를 함께 돌리는 통합 실행 환경 구축 </li>
        <li>Nav2 · slam_toolbox 비교 실험과 통합 시험 기록</li>
        <li>강화학습 보행 정책 <code>policy_v3_highspec</code> (96.02/100) 과 어댑터: 회전 안정화 · 계단 회전 방지</li>
        <li>요구조자 5종 자세 (서 있음 · 손 흔듦 · 앉음 · 벽에 기대 앉음 · 웅크림)</li>
      </ul>
      <img src="https://img.shields.io/badge/Isaac_Sim-76B900?style=flat-square&logo=nvidia&logoColor=white"/> <img src="https://img.shields.io/badge/ROS2_Jazzy-22314E?style=flat-square&logo=ros&logoColor=white"/> <img src="https://img.shields.io/badge/Nav2-22314E?style=flat-square&logo=ros&logoColor=white"/> <img src="https://img.shields.io/badge/slam__toolbox-22314E?style=flat-square&logo=ros&logoColor=white"/> <img src="https://img.shields.io/badge/Python-3776AB?style=flat-square&logo=python&logoColor=white"/> <img src="https://img.shields.io/badge/Ubuntu_24.04-E95420?style=flat-square&logo=ubuntu&logoColor=white"/> <img src="https://img.shields.io/badge/Bash-4EAA25?style=flat-square&logo=gnubash&logoColor=white"/> <img src="https://img.shields.io/badge/tmux-1BB91F?style=flat-square&logo=tmux&logoColor=white"/> <img src="https://img.shields.io/badge/GitHub-181717?style=flat-square&logo=github&logoColor=white"/> <img src="https://img.shields.io/badge/PyTorch-EE4C2C?style=flat-square&logo=pytorch&logoColor=white"/> <img src="https://img.shields.io/badge/Isaac_Lab-76B900?style=flat-square&logo=nvidia&logoColor=white"/> <img src="https://img.shields.io/badge/OpenUSD-1F2937?style=flat-square"/>
    </td>
  </tr>
  <tr>
    <td align="center" width="130"><b>백세웅</b></td>
    <td>
      <ul>
        <li>임무 상태 머신 <code>mission_fsm</code>: 출동 준비 → 탐색 → 후보 확인 → 물자 전달 → 복귀 → 완료</li>
        <li>출동 전 로봇 · 매퍼 초기화와 출동 조건 확인 (지도 · odom · 서버)</li>
        <li>관제 <b>지원 / 취소</b> 판단, 15초 무응답 자동 지원, 보급로봇 출동 · 대기열 · 복귀</li>
        <li>시간 제한 종료와 임무 결과 JSON 저장, 두 로봇 교통 규칙 (양보 · 비켜서기)</li>
        <li>첫 방 랜덤 + 최단 탐색 동선, GPU 없이 도는 병원 지도 데모</li>
        <li>관제 웹 (React 대시보드, RGB / 열화상 패널)</li>
        <li>임무 기록 SQLite (<code>mission_recorder</code>, <code>ares.db</code>)</li>
        <li>레포 구조 · 빌드 · 개발 환경 정리</li>
      </ul>
      <img src="https://img.shields.io/badge/Python-3776AB?style=flat-square&logo=python&logoColor=white"/> <img src="https://img.shields.io/badge/ROS2_Jazzy-22314E?style=flat-square&logo=ros&logoColor=white"/> <img src="https://img.shields.io/badge/Nav2-22314E?style=flat-square&logo=ros&logoColor=white"/> <img src="https://img.shields.io/badge/NumPy-013243?style=flat-square&logo=numpy&logoColor=white"/> <img src="https://img.shields.io/badge/pytest-0A9EDC?style=flat-square&logo=pytest&logoColor=white"/> <img src="https://img.shields.io/badge/React-20232A?style=flat-square&logo=react&logoColor=61DAFB"/> <img src="https://img.shields.io/badge/TypeScript-3178C6?style=flat-square&logo=typescript&logoColor=white"/> <img src="https://img.shields.io/badge/Vite-646CFF?style=flat-square&logo=vite&logoColor=white"/> <img src="https://img.shields.io/badge/Vitest-6E9F18?style=flat-square&logo=vitest&logoColor=white"/> <img src="https://img.shields.io/badge/rosbridge-22314E?style=flat-square&logo=ros&logoColor=white"/> <img src="https://img.shields.io/badge/SQLite-003B57?style=flat-square&logo=sqlite&logoColor=white"/>
    </td>
  </tr>
  <tr>
    <td align="center" width="130"><b>장은상</b></td>
    <td>
      <ul>
        <li>Go2 전방 카메라 영상에서 YOLO11 로 사람 후보 탐지</li>
        <li>탐지 결과를 위치 · 신뢰도 · 영상과 함께 <code>/victim/candidate</code> 로 전달</li>
        <li>자율 탐색과 후보 앞 접근 · 정지</li>
        <li>3카메라 통합 창 (1인칭 RGB · 열화상 · 3인칭)</li>
        <li>합성 열화상과 무깜빡임 열화상 브리지</li>
        <li>열화상으로 YOLO 사람 후보 거르기 (<code>--thermal-gate</code>)</li>
        <li>화재 장면: 불 · 연기 배치, 화염 회피 콜라이더, 계단 벽 막기</li>
        <li>사람 확정 기준: 로봇과 떨어진 곳에서 3번 이상 · (4번 이상 또는 신뢰도 0.6 이상으로 2.5초) 잡혀야 후보로 보냄, 보급로봇을 사람으로 본 오탐 제외</li>
      </ul>
      <img src="https://img.shields.io/badge/Python-3776AB?style=flat-square&logo=python&logoColor=white"/> <img src="https://img.shields.io/badge/PyTorch-EE4C2C?style=flat-square&logo=pytorch&logoColor=white"/> <img src="https://img.shields.io/badge/YOLO11-111F68?style=flat-square"/> <img src="https://img.shields.io/badge/Ultralytics-111F68?style=flat-square"/> <img src="https://img.shields.io/badge/OpenCV-5C3EE8?style=flat-square&logo=opencv&logoColor=white"/> <img src="https://img.shields.io/badge/NumPy-013243?style=flat-square&logo=numpy&logoColor=white"/> <img src="https://img.shields.io/badge/ROS2_Jazzy-22314E?style=flat-square&logo=ros&logoColor=white"/> <img src="https://img.shields.io/badge/Isaac_Sim-76B900?style=flat-square&logo=nvidia&logoColor=white"/> <img src="https://img.shields.io/badge/RViz2-22314E?style=flat-square&logo=ros&logoColor=white"/> <img src="https://img.shields.io/badge/OpenUSD-1F2937?style=flat-square"/>
    </td>
  </tr>
  <tr>
    <td align="center" width="130"><b>이승훈</b></td>
    <td>
      <ul>
        <li>A* 경로 계획 <code>path_planner</code>: 벽 여유 부풀리기, 경로 없음 판정</li>
        <li>Pure Pursuit 경로 추종 <code>path_follower</code>: 속도 명령 · 도착 · 정체 판정</li>
        <li>Go2 보행 정책이 속도 명령을 받아 걷는 Isaac 브리지, 출발 지점 기준 이동 거리</li>
        <li>ROS · Isaac 없이 경로 계획과 추종을 한 번에 확인하는 시뮬레이터 (<code>sim_plan_follow</code>)</li>
        <li>Isaac Go2 가 실제로 지나간 길을 지도에 겹쳐 좌표 정렬 확인 (<code>plot_trace</code>)</li>
      </ul>
      <img src="https://img.shields.io/badge/Python-3776AB?style=flat-square&logo=python&logoColor=white"/> <img src="https://img.shields.io/badge/NumPy-013243?style=flat-square&logo=numpy&logoColor=white"/> <img src="https://img.shields.io/badge/ROS2_Jazzy-22314E?style=flat-square&logo=ros&logoColor=white"/> <img src="https://img.shields.io/badge/Nav2-22314E?style=flat-square&logo=ros&logoColor=white"/> <img src="https://img.shields.io/badge/Isaac_Sim-76B900?style=flat-square&logo=nvidia&logoColor=white"/> <img src="https://img.shields.io/badge/PyTorch-EE4C2C?style=flat-square&logo=pytorch&logoColor=white"/> <img src="https://img.shields.io/badge/Matplotlib-11557C?style=flat-square"/> <img src="https://img.shields.io/badge/pytest-0A9EDC?style=flat-square&logo=pytest&logoColor=white"/>
    </td>
  </tr>
  <tr>
    <td align="center" width="130"><b>조윤영</b></td>
    <td>
      <ul>
        <li>여러 번 잡힌 같은 사람을 한 명으로 묶는 신규 조난자 판별</li>
        <li>후보별 판단 · 지원 결과 보고 (<code>/report_victim</code>)</li>
        <li>후보 확인 뒤 탐색 재개와 중복 목록 갱신</li>
        <li>시뮬레이션 PC / 관제 PC 2-PC 분리 실행 (<code>ares_bringup</code> pc_a · pc_b launch, heartbeat 연결 감시)</li>
        <li>SCOPE 자율 탐색 + DWA 걷기 (통합 실행의 탐색 방식)</li>
        <li>YOLO 사람 탐지 recall 가중치 재학습</li>
        <li>지도에 상대 로봇이 벽으로 찍히지 않게 걸러 내기 (<code>robot_filter</code>)</li>
        <li>딛을 수 있는 칸 판단: 낮은 턱 · 계단 (<code>step_layer</code>)</li>
        <li>SCOPE 탐색이 끝난 이유 판단 (다 돌았음 · 갈 곳 없음 등)</li>
        <li>보급로봇 목표가 가구 틈이면 몸이 들어가는 가장 가까운 자리로 바꾸기</li>
      </ul>
      <img src="https://img.shields.io/badge/Python-3776AB?style=flat-square&logo=python&logoColor=white"/> <img src="https://img.shields.io/badge/ROS2_Jazzy-22314E?style=flat-square&logo=ros&logoColor=white"/> <img src="https://img.shields.io/badge/Nav2-22314E?style=flat-square&logo=ros&logoColor=white"/> <img src="https://img.shields.io/badge/NumPy-013243?style=flat-square&logo=numpy&logoColor=white"/> <img src="https://img.shields.io/badge/JSON-000000?style=flat-square&logo=json&logoColor=white"/> <img src="https://img.shields.io/badge/pytest-0A9EDC?style=flat-square&logo=pytest&logoColor=white"/> <img src="https://img.shields.io/badge/rosbridge-22314E?style=flat-square&logo=ros&logoColor=white"/> <img src="https://img.shields.io/badge/YOLO11-111F68?style=flat-square"/> <img src="https://img.shields.io/badge/Ultralytics-111F68?style=flat-square"/> <img src="https://img.shields.io/badge/PyTorch-EE4C2C?style=flat-square&logo=pytorch&logoColor=white"/> <img src="https://img.shields.io/badge/OpenCV-5C3EE8?style=flat-square&logo=opencv&logoColor=white"/> <img src="https://img.shields.io/badge/SciPy-8CAAE6?style=flat-square&logo=scipy&logoColor=white"/> <img src="https://img.shields.io/badge/scikit--image-F7931E?style=flat-square"/> <img src="https://img.shields.io/badge/Fast_DDS-22314E?style=flat-square"/>
    </td>
  </tr>
</table>

<br/>

<div align="center">

**⭐ 감사합니다!**

</div>
