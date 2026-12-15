# ARES

<div>

**ARES** — 재난 현장 자율 정찰 및 다중 로봇 협업 구조 시스템 (ROKEY 협동3 A1 팀)<br/>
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
| 🧭 임무 상태 머신 | ROS 없이 테스트하는 순수 로직(`mission_logic`)과 ROS 노드(`mission_fsm`)를 나눴습니다. 대기 → 출동 준비 → 탐색 → 요구조자 발견 → 물자 전달 → 복귀 → 완료 |
| 🗺 최단 탐색 동선 | 첫 방은 임무마다 랜덤, 나머지는 지도 위 **A\* 경로 거리**로 기지 복귀까지 가장 짧은 순서 (방 12곳까지 정확한 최적, Held-Karp) |
| 🚦 두 로봇 교통 규칙 | 4 m 안에서 마주 오면 정찰로봇이 길 옆으로 비켜서고, 멈춘 로봇에 1.6 m 까지 다가가면 멈춰 기다립니다. 멀어지면 다시 갑니다 |
| 🙋 관제 판단 | 후보마다 **지원 / 취소**. 2호기가 바쁘면 대기열에 넣고, 15초 동안 판단이 없으면 자동 지원 |
| ⏱ 시간 제한·기록 | 제한 시간이 지나면 새 일은 받지 않고 두 로봇 모두 복귀 → 도착하면 종료하고 결과를 JSON으로 저장 |
| 🖥 관제 웹 | rosbridge로 지도·로봇·경로·후보·로그를 실시간으로 보고, 출동·정지·초기화·목표 지정을 보냅니다 |

<br/>

## 🧊 주요 기능

| 번호 | 기능 | 설명 |
|---|---|---|
| 1 | 임무 시작·초기화 | `/start_mission` → 로봇·매퍼 초기화 서비스 → 출동 조건(지도·odom·서버) 확인 → 탐색 시작 |
| 2 | 자율 탐색·주행 이력 | 탐색 지점을 A\* 로 계획하고 Pure Pursuit 로 따라갑니다. 지나온 길을 기록합니다 |
| 3 | 조난자 후보 탐지 | 열화상·RGB(YOLO)로 사람 후보를 찾아 `/victim/candidate` 로 보냅니다 |
| 4 | 신규 조난자 판별 | 같은 사람이 여러 번 잡히면 하나로 묶습니다 (`victim_merge_radius`) |
| 5 | 접근·정지 | 후보 0.8 m 앞까지 다가가 멈춥니다 |
| 6 | 출발 지점 기준 이동 거리 | 기지에서 요구조자까지 거리 (지금은 직선 거리로 대신) |
| 7 | 구조물품 지원 판단 | 관제 **지원 / 취소** (`/confirm_victim`), 15초 뒤 자동 처리 |
| 8 | 지원 로봇 출동·대기 | 2호기 출동, 바쁘면 대기열, 전달 후 다음 후보 또는 복귀 |
| 9 | 발견·지원 결과 보고 | 후보별 판단·지원 결과를 `/report_victim` 으로 보고 |
| 10 | 탐색 재개·중복 목록 갱신 | 후보 확인이 끝나면 멈췄던 탐색을 이어 갑니다 |
| 11 | 시간 제한 종료·결과 저장 | 제한 시간 → 복귀 → `~/ares_logs/mission_<id>.json` 저장 |

<br/>

## 🚨 예외 처리

| 상황 | 처리 |
|---|---|
| 관제가 후보를 판단하지 않음 | **15초** 뒤 `confirm_timeout_action`(기본 SUPPORT) 으로 자동 처리 |
| 2호기가 이미 다른 후보로 가는 중 | 대기열에 넣고 전달이 끝나면 차례로 출동 |
| 경로가 없음 (벽·미지 칸·지도 밖) | 플래너가 `NO_PATH` 를 내고 로봇은 멈춥니다 |
| 10초 동안 목표에 가까워지지 않음 | follower 가 `FAILED` 를 냅니다 |
| 탐색 지점 이동 실패 (위 두 경우) | 같은 지점을 **1회** 다시 시도하고 (`max_retries`), 또 실패하면 그 지점은 건너뜁니다 |
| 두 로봇이 마주침 | 정찰로봇이 상대 경로 반대쪽 빈자리로 비켜서서 대기 (자리가 없으면 제자리 정지) → 거리가 벌어지면 재개 |
| 제한 시간 초과 | 새 일은 받지 않고 둘 다 복귀. `return_timeout_s` 안에 못 오면 그 상태로 종료·저장 |
| 출동 준비 중 초기화 실패 | `출동 준비 실패` 로그 → 대기 상태로 돌아갑니다 |
| 지도·odom 이 아직 안 옴 | 출동 조건이 안 맞아 **출동 버튼이 눌리지 않습니다** (웹에 빠진 조건 표시) |

### 임무 상태 흐름

![두 로봇의 임무 상태 흐름](docs/images/diagrams/mission_state_flow.png)

<br/>

## 🧩 시스템 구조

![시스템 아키텍처](docs/images/diagrams/system_architecture.png)

| 폴더 | 내용 | 실행 |
|---|---|---|
| `src/ares_mission` | 임무 상태 머신, 로봇 작업 서버, 가짜 탐지·라이다·매퍼, 병원 지도·설정 | `ros2 launch ares_mission hospital_demo.launch.py` |
| `src/ares_planning` | A\* 경로 계획 (`path_planner`), 지도 읽기·부풀리기 | `ros2 launch ares_planning web_nav_demo.launch.py` |
| `src/ares_control` | Pure Pursuit 경로 추종 (`path_follower`), 가짜 Go2 (`fake_go2`) | 위 launch 가 함께 띄움 |
| `src/ares_interfaces` | 메시지·서비스·액션 정의 | `colcon build` |
| `src/ares_ui` | 예전 UI 목업 노드 | `ros2 launch ares_ui ui_demo.launch.py` |
| `ui_web` | 관제 웹 (Vite + React + TS) — [ui_web/README.md](ui_web/README.md) | `npm run dev` |
| `int4` | Isaac 로봇 2대 통합 실행. 기본값: Nav2 이동 + SCOPE 탐색 + SLAM on + 병원 전체 + 시간 제한 없음 + 불 맵 + YOLO recall — [RUN_INT4.md](RUN_INT4.md), 설치 · 남은 문제는 [int4/VERSION2.md](int4/VERSION2.md) | `python3 int4/run.py` |
| `isaacpjt` | Isaac Sim 씬·정책·standalone 스크립트 (colcon 제외) | `isaacpjt/scripts/*.sh` |

<details>
<summary>📦 디렉터리 구성 펼쳐보기</summary>

```text
ares/
├── src/                      # ROS 2 패키지 (Ubuntu 24.04, 시스템 Python 3.12)
│   ├── ares_interfaces/      # VictimCandidate.msg · ConfirmVictim.srv · ReportVictim.srv · RobotTask.action
│   ├── ares_mission/         # mission_fsm · robot_task_server · fake_victim_detector · fake_lidar · fake_mapper
│   │   ├── config/           # mission.yaml (Isaac) · mission_demo.yaml · mission_carter_hospital.yaml (공식 병원)
│   │   ├── launch/           # mission_demo · hospital_demo · mission_real
│   │   └── maps/             # carter_hospital_navigation.{yaml,png} (NVIDIA 공식 병원 지도)
│   ├── ares_planning/        # path_planner (A*) · grid_map · path_utils
│   ├── ares_control/         # path_follower (Pure Pursuit) · fake_go2
│   └── ares_ui/              # ui_mock (예전 목업)
├── ui_web/                   # 관제 웹 (COLCON_IGNORE)
├── int4/                     # Isaac 2대 통합 실행 · SLAM 기록 · 도구
├── isaacpjt/                 # Isaac Sim 씬 · 정책 · 스크립트 (COLCON_IGNORE, Isaac 내장 Python 3.11)
├── docs/                     # 설계 문서 · 화면 캡처
├── build/ install/ log/      # colcon 산출물 (커밋하지 않음)
└── RUN_INT4.md               # int4 실행 안내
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
| `http://localhost:5175` | int4 통합 실행 때 웹 |
| `ROS_DOMAIN_ID` | 팀원끼리 겹치지 않게 각자 다른 값 사용 (우리 조는 101 ~ 107. Isaac 브리지 기본 101, int4 기본 102) |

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

<br/>

## 🚀 시작하기

### 요구 사항

- Ubuntu 24.04 + ROS 2 Jazzy, Nav2 (`map_server`, `lifecycle_manager`, `costmap_2d`), `rosbridge_suite`
- Node.js 20 이상 (관제 웹)
- Isaac Sim 시험만: NVIDIA GPU + Isaac Sim 5.1, Go2 정책 파일 (커밋하지 않음)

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
cd ui_web && npm install && cd ..              # 처음 한 번
```

### 실행 (GPU 없이 한 PC 에서 전체 임무 시험)

공식 병원 지도 위에서 가짜 Go2 두 대 · 가짜 라이다 · 가짜 탐지로 임무 전체를 돌립니다. 요구조자 2명과 오탐 1개는 임무마다 다른 방에 숨겨집니다.

```bash
# 터미널 1: 임무 노드 + 지도 + 경로 계획·추종 + 가짜 로봇 + rosbridge
export ROS_DOMAIN_ID=102                       # 팀원과 겹치지 않는 값 (우리 조 101 ~ 107)
ros2 launch ares_mission hospital_demo.launch.py          # port:=9090  speed:=2.0  fake_victims:=true

# 터미널 2: 관제 웹 → http://localhost:5173 → [출동]
cd ui_web && npm run dev
```

| 다른 실행 | 명령 |
|---|---|
| 작은 테스트 지도로 임무 | `ros2 launch ares_mission mission_demo.launch.py rosbridge:=true` |
| 지도 클릭 → 경로 계획 → 이동만 | `ros2 launch ares_planning web_nav_demo.launch.py` (아래 "웹 데모 실행") |
| Isaac 실제 Go2 + 임무 | `ros2 launch ares_mission mission_real.launch.py map:=<지도.yaml>` |
| Isaac 로봇 2대 통합 (int4) | [RUN_INT4.md](RUN_INT4.md) |

| 설정 (`mission_carter_hospital.yaml`) | 기본값 | 설명 |
|---|---|---|
| `time_limit_s` | 600 | 임무 제한 시간 [s] (Isaac 설정 `mission.yaml` 은 팀 합의 180) |
| `explore_random` · `explore_optimize` | true · true | 첫 방 랜덤 + 나머지 최단 동선 |
| `confirm_timeout_s` · `confirm_timeout_action` | 15 · SUPPORT | 관제 판단이 없을 때 자동 처리 |
| `random_victims` · `random_decoys` | 2 · 1 | 가짜 요구조자 · 오탐 수 |

터미널 로그 시각은 `[2026-12-14 17:09:11.615]` 처럼 나옵니다 (`RCUTILS_CONSOLE_OUTPUT_FORMAT` 으로 바꿀 수 있음).

### 테스트

```bash
source install/setup.bash
python3 -m pytest -q src/ares_mission/test     # 임무 상태 머신 · 탐색 동선 · 매퍼 · 교통 규칙
python3 -m pytest -q src/ares_planning/test    # A* · 지도
python3 -m pytest -q src/ares_control/test     # Pure Pursuit
cd ui_web && npm test && npx tsc -b            # 웹 로직 · 타입 검사
```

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
# Node.js 20 이상 (ui_web/README.md 참고)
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
cd ui_web
npm install        # 처음 한 번
npm run dev        # http://localhost:5173  (다른 PC의 rosbridge: http://localhost:5173/?ws=ws://IP:9090)
```

웹에서는 지도 오른쪽 아래 **목표 지정**(또는 `G` 키)을 켜고 지도를 클릭합니다. 누른 채 끌면 목표 방향을 정합니다.
벽·미지 칸을 클릭하면 발행하지 않고 경고를 띄웁니다. 상태는 지도 오른쪽 위 배지에 표시되고, `NO_PATH`는 빨간색입니다.
이 데모에서는 `ui_mock`을 실행하지 않습니다 (`ui_demo.launch.py`는 예전처럼 따로 쓸 수 있고, `mock_follow_goal:=false`로 직선 이동을 끌 수 있습니다).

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
- 테스트: `ares_planning` 43, `ares_control` 14, `ares_ui` 43 (pytest), `ui_web` 63 (vitest) 모두 통과.

### 화면 (headless Chrome 캡처, 1600×900)

| | |
|---|---|
| ![대기](docs/images/web_nav_demo/01_idle.png) | ![미지 칸 클릭 거부](docs/images/web_nav_demo/02_reject_unknown.png) |
| **1. 접속 직후**: 지도 수신, 로봇 (-4.8, 4.0), 배지 "목표 대기". 커서 좌표는 왼쪽 아래 (미지 영역 위) | **2. 미지 칸 클릭**: 발행하지 않고 빨간 경고, 목표 지정 모드 유지 |
| ![이동 중](docs/images/web_nav_demo/03_following.png) | ![도착](docs/images/web_nav_demo/04_arrived.png) |
| **3. (-14, 4) 클릭 후 아래로 끌기 (yaw -90°)**: 계획 경로(점선), 배지 "이동 중" | **4. 도착** (13.2 s): 배지 "도착", 지나온 길(옅은 선) |
| ![경로 없음](docs/images/web_nav_demo/05_no_path.png) | |
| **5. CLI 로 (-12.5, 12.4) 전송**: 배지 "경로 없음" 빨간색, 그 목표 마커도 빨간색, 경로 지움 | |

</details>

<details>
<summary>🐕 Isaac Go2 브리지 (fake_go2 대신 Isaac Sim 의 Go2 가 걷는다) 펼쳐보기</summary>

웹 데모의 가짜 로봇 (`fake_go2`) 자리에 Isaac Sim 병원 재난 씬의 Go2 를 넣는다.
웹에서 지도를 클릭하면 A* 경로가 나오고, `path_follower` 의 `cmd_vel` 을 Go2 RL 보행 정책 (rough_2026) 이 받아 실제 다리로 걷는다.

```text
웹 (ui_web) ──goal_pose──▶ path_planner ──plan──▶ path_follower ──cmd_vel──▶ Isaac Go2 브리지
     ▲                                                                       │
     └───────────── rosbridge 9090 ◀── /robot1/odom · TF odom→base_link ◀────┘
```

### 파일

| 파일 | 역할 |
|---|---|
| `isaacpjt/scripts/run_go2_ros_bridge.py` | `run_go2_hospital_disaster.py` (원본, 수정하지 않음) 를 복사해 ROS 2 입출력을 붙인 스크립트 |
| `isaacpjt/scripts/run_bridge.sh` | `/opt/ros` 없이 Isaac 내장 ROS 2 Jazzy (Python 3.11) 로 위 스크립트를 실행 |
| `isaacpjt/scripts/go2_bridge_core.py` | Isaac 없이 테스트하는 부분 (명령 자르기 · 시간 초과 · trace 기록) |
| `src/ares_planning/tools/plot_trace.py` | 지도 위에 Go2 가 지나간 길을 그려 지도와 Isaac 좌표가 맞는지 확인 |
| `web_nav_demo.launch.py` 의 `use_fake_go2` | `false` 면 fake_go2 를 띄우지 않는다 (기본 `true`) |

### 브리지가 하는 일

| 방향 | 토픽 | 내용 |
|---|---|---|
| 입력 | `/robot1/cmd_vel` | vx, vy, wz 를 ±1.0 (정책 학습 범위) 으로 자르고 정책 명령으로 넣는다. 0.5 s 동안 새 명령이 없으면 0 |
| 출력 | `/robot1/odom` (시뮬레이션 50 Hz) | frame `odom`, child `base_link`. 위치 = Isaac world (= map = odom), 속도 = 몸체 기준 |
| 출력 | TF `odom → base_link` | `map → odom` 은 launch 의 static TF (항등) 가 낸다 |

- 넘어지면 로그를 남기고 시작 위치로 되돌린 뒤 1 s 동안 명령을 0 으로 둔다.
- 지나간 길 (t, x, y, yaw, vx_cmd, wz_cmd) 을 `~/ares_logs/bridge_trace_<시각>.csv` 에 매 줄 기록한다. Ctrl-C 로 끄면 파일을 닫고 끝난다.

| 옵션 | 기본값 | 뜻 |
|---|---|---|
| `--mode ros\|patrol` | `ros` | `ros`: cmd_vel 만 따른다. `patrol`: 원본처럼 웨이포인트 순찰 |
| `--spawn x,y,yaw` | `-4.8,4.0,0.0` | 시작 위치 (yaw 는 rad). 주변 잔해는 원본처럼 치운다 |
| `--no-fire` | 꺼짐 | NVIDIA Flow (불 · 연기) 를 끈다. 가벼워진다 |
| `--headless` | 꺼짐 | 창 없이 실행 |
| `--trace 경로` | `~/ares_logs/bridge_trace_<시각>.csv` | trace 파일 위치 |

### 준비 (처음 한 번)

1. Isaac Sim 5.1 을 `~/isaacsim` 에 설치한다 (다른 곳이면 `export ISAACSIM_DIR=...`).
2. Go2 정책 `isaacpjt/policies/go2/rough_2026/policy.pt` 를 둔다. 이 파일은 커밋하지 않는다 (`.gitignore` 의 `*.pt`).
   팀 정책 파일을 받기 전 테스트용으로는 Hugging Face `cagataydev/strands-isaaclab-go2-rough-policy` 의 `exported/policy.pt` 를 쓸 수 있다.
   그 저장소의 `params/env.yaml` 은 레포의 `rough_2026/env.yaml` 과 같다 (관측 235, 명령 ±1.0, decimation 4 @ 0.005 s, action scale 0.25).
3. 지도 `~/ares_maps/hospital_fire_disaster.yaml` 과 ROS 빌드는 앞의 "웹 데모 실행" 과 같다.

`run_bridge.sh` 는 ROS 변수를 지우고 Isaac 공식 문서대로 아래만 설정한다. ROS 를 source 한 터미널에서 실행해도 된다.
`ROS_DISTRO=jazzy`, `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`, `LD_LIBRARY_PATH += ~/isaacsim/exts/isaacsim.ros2.bridge/jazzy/lib`, `ROS_DOMAIN_ID=101` (`ARES_ROS_DOMAIN_ID` 로 바꿀 수 있음).

### 실행

```bash
# 터미널 1: 지도 + 경로 계획 + 추종 + rosbridge (fake_go2 없이)
cd ~/ares-nav
source /opt/ros/jazzy/setup.bash && source install/setup.bash && export ROS_DOMAIN_ID=101
ros2 launch ares_planning web_nav_demo.launch.py use_fake_go2:=false

# 터미널 2: Isaac Go2 (창이 뜬다, 처음 로드는 2~3 분)
cd ~/ares-nav
isaacpjt/scripts/run_bridge.sh                 # 예: --no-fire  --spawn -4.8,4.0,0.0

# 터미널 3: 웹 → http://localhost:5173 에서 지도 클릭
cd ~/ares-nav/ui_web && npm run dev
```

### 확인 (터미널 4: `source /opt/ros/jazzy/setup.bash && export ROS_DOMAIN_ID=101`)

```bash
ros2 node list                    # /robot1/go2_ros_bridge 가 있고 /robot1/fake_go2 는 없어야 한다
ros2 topic hz /robot1/odom        # 40~50 Hz
ros2 topic echo --once /robot1/odom

# 2 s 동안 앞으로 0.3 m/s → Isaac 창에서 Go2 가 앞으로 걷는다
timeout 2 ros2 topic pub -r 20 /robot1/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.3}}"

# 끝난 뒤 (브리지를 Ctrl-C): 지도 위에 지나간 길 그리기. 벽 위 점이 많으면 지도와 Isaac 좌표가 어긋난 것
python3 src/ares_planning/tools/plot_trace.py ~/ares_maps/hospital_fire_disaster.yaml ~/ares_logs/bridge_trace_<시각>.csv
```

계획 경로도 겹쳐 그리려면 목표를 보내기 **전에** `ros2 topic echo --once /robot1/plan > plan.yaml` 을 띄워 두고 `--plan plan.yaml` 을 붙인다.

테스트 (Isaac 없이): `cd isaacpjt/scripts/tests && python3 -m pytest -q`, `cd src/ares_planning && python3 -m pytest -q`

### 확인 결과 (2026-12-11, RTX 5080 Laptop)

headless, `--no-fire`, ROS_DOMAIN_ID 77:

- 내장 rclpy (py3.11) 로드, `/robot1/odom` 평균 43 Hz (실시간 비율 0.83~0.88 이라 50 Hz 보다 조금 낮다).
- `cmd_vel` vx 0.3 을 2 s 보내면 앞으로 걷고, 끊기면 0.5 s 뒤 멈춘다.
- 목표 (-14, 4): 10.5 m 경로를 따라 약 15 s 만에 목표 0.37 m 앞 (-13.65, 4.12) 까지 갔다.
  거기서 vx 0.3 명령에도 더 나아가지 못했고, 28 s 에 follower 가 FAILED 를 냈다. 넘어짐은 0회.
- `plot_trace.py`: 12,000 점 중 벽 / 미지 / 지도 밖 위의 점 0개. 지도와 Isaac 좌표가 맞는다.

GUI (불 켬), ROS_DOMAIN_ID 101: Go2 가 (-15.69, 3.85) 에서 끼어 약 3 분 동안 움직이지 못했다.

### 알려진 문제

- **(-14, 4) 근처에서 막히거나 낀다.** x -16~-12.5, y 3.6~6.4 에 무너진 슬래브 (바닥 위 0.5~1.6 m) 와 I빔 (0.67~0.98 m) 이 있는데 지도에는 장애물로 나오지 않는다.
  그래서 계획 경로가 그 밑 (y ≈ 4) 으로 지나간다. 원인 확인과 지도 반영은 아직 하지 않았다. 당분간 이 구간 밖 목표 (예: (8, 3)) 로 시험한다.
- Go2 외형 메시를 찾지 못한다는 `Unresolved reference prim path ... go2_from_urdf_physics.usd@</visuals/...>` 경고 25개가 나온다.
  원본 스크립트도 같은 씬 USD 를 쓴다. Go2 에셋 쪽 문제로 보고 손대지 않았다.
- 정책 학습 설정의 모터 토크 상한은 23.7 / 23.7 / 45.43 인데 원본 스크립트는 35 를 쓴다 (원본 그대로 둠).

</details>

<details>
<summary>👤 Go2 사람 감지 테스트 펼쳐보기</summary>

Isaac Sim 5.1과 ROS 2 Jazzy에서 실행합니다. 기존 Go2 USD의 `front_camera` 링크에 RGB 센서를 달고, Go2와 NVIDIA 기본 캐릭터 `F_Business_02`를 3 m 간격으로 마주 보게 배치합니다. RViz의 3D 뷰에는 배치를 간략한 도형과 방향 화살표로 표시하고, 영상 패널에는 YOLO11n이 검출한 `person` 박스와 신뢰도를 표시합니다.

최초 1회 ROS 메시지 패키지와 CPU 추론 환경을 준비합니다.

```bash
sudo apt install ros-jazzy-rviz2 ros-jazzy-vision-msgs python3-venv
/usr/bin/python3 -m venv --system-site-packages ~/.venvs/go2-person
~/.venvs/go2-person/bin/python -m pip install torch torchvision --index-url https://download.pytorch.org/whl/cpu
~/.venvs/go2-person/bin/python -m pip install 'numpy<2' 'opencv-python>=4.6,<4.12' ultralytics
```

저장소 루트에서 아래 명령으로 Isaac Sim, 추론 노드, RViz를 함께 실행합니다.

```bash
bash isaacpjt/scripts/launch_go2_person_test.sh
```

첫 실행에는 NVIDIA 캐릭터와 YOLO 가중치 다운로드에 인터넷 연결이 필요합니다. 로컬 파일이 있으면 `--person-usd /path/to/F_Business_02.usd`와 환경 변수 `GO2_PERSON_WEIGHTS=/path/to/yolo11n.pt`를 사용할 수 있습니다. Isaac Sim 설치 경로는 `ISAAC_SIM_ROOT`로 변경할 수 있습니다.

같은 카메라에서 사람을 제거한 대조 조건은 실행 명령에 `--no-person`을 추가해 확인합니다. 이때 영상에는 `No person detected`가 표시되고 감지 배열은 비어 있어야 합니다. ROS에서 개별 감지를 확인하려면 아래 명령을 실행합니다.

```bash
source /opt/ros/jazzy/setup.bash
ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}" ros2 topic echo /go2/person_test/detections
```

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
        <li>레포 구조 · 빌드 · 개발 환경 정리</li>
      </ul>
      <img src="https://img.shields.io/badge/Isaac_Sim-76B900?style=flat-square&logo=nvidia&logoColor=white"/> <img src="https://img.shields.io/badge/ROS2_Jazzy-22314E?style=flat-square&logo=ros&logoColor=white"/> <img src="https://img.shields.io/badge/Nav2-22314E?style=flat-square&logo=ros&logoColor=white"/> <img src="https://img.shields.io/badge/slam__toolbox-22314E?style=flat-square&logo=ros&logoColor=white"/> <img src="https://img.shields.io/badge/Python-3776AB?style=flat-square&logo=python&logoColor=white"/> <img src="https://img.shields.io/badge/Ubuntu_24.04-E95420?style=flat-square&logo=ubuntu&logoColor=white"/> <img src="https://img.shields.io/badge/Bash-4EAA25?style=flat-square&logo=gnubash&logoColor=white"/> <img src="https://img.shields.io/badge/tmux-1BB91F?style=flat-square&logo=tmux&logoColor=white"/> <img src="https://img.shields.io/badge/GitHub-181717?style=flat-square&logo=github&logoColor=white"/>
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
      </ul>
      <img src="https://img.shields.io/badge/Python-3776AB?style=flat-square&logo=python&logoColor=white"/> <img src="https://img.shields.io/badge/ROS2_Jazzy-22314E?style=flat-square&logo=ros&logoColor=white"/> <img src="https://img.shields.io/badge/Nav2-22314E?style=flat-square&logo=ros&logoColor=white"/> <img src="https://img.shields.io/badge/NumPy-013243?style=flat-square&logo=numpy&logoColor=white"/> <img src="https://img.shields.io/badge/pytest-0A9EDC?style=flat-square&logo=pytest&logoColor=white"/> <img src="https://img.shields.io/badge/React-20232A?style=flat-square&logo=react&logoColor=61DAFB"/> <img src="https://img.shields.io/badge/TypeScript-3178C6?style=flat-square&logo=typescript&logoColor=white"/> <img src="https://img.shields.io/badge/Vite-646CFF?style=flat-square&logo=vite&logoColor=white"/> <img src="https://img.shields.io/badge/Vitest-6E9F18?style=flat-square&logo=vitest&logoColor=white"/> <img src="https://img.shields.io/badge/rosbridge-22314E?style=flat-square&logo=ros&logoColor=white"/>
    </td>
  </tr>
  <tr>
    <td align="center" width="130"><b>장은상</b></td>
    <td>
      <ul>
        <li>Go2 전방 카메라 영상에서 YOLO11 로 사람 후보 탐지</li>
        <li>탐지 결과를 위치 · 신뢰도 · 영상과 함께 <code>/victim/candidate</code> 로 전달</li>
        <li>자율 탐색과 후보 앞 접근 · 정지</li>
      </ul>
      <img src="https://img.shields.io/badge/Python-3776AB?style=flat-square&logo=python&logoColor=white"/> <img src="https://img.shields.io/badge/PyTorch-EE4C2C?style=flat-square&logo=pytorch&logoColor=white"/> <img src="https://img.shields.io/badge/YOLO11-111F68?style=flat-square"/> <img src="https://img.shields.io/badge/Ultralytics-111F68?style=flat-square"/> <img src="https://img.shields.io/badge/OpenCV-5C3EE8?style=flat-square&logo=opencv&logoColor=white"/> <img src="https://img.shields.io/badge/NumPy-013243?style=flat-square&logo=numpy&logoColor=white"/> <img src="https://img.shields.io/badge/ROS2_Jazzy-22314E?style=flat-square&logo=ros&logoColor=white"/> <img src="https://img.shields.io/badge/Isaac_Sim-76B900?style=flat-square&logo=nvidia&logoColor=white"/> <img src="https://img.shields.io/badge/RViz2-22314E?style=flat-square&logo=ros&logoColor=white"/>
    </td>
  </tr>
  <tr>
    <td align="center" width="130"><b>이승훈</b></td>
    <td>
      <ul>
        <li>A* 경로 계획 <code>path_planner</code>: 벽 여유 부풀리기, 경로 없음 판정</li>
        <li>Pure Pursuit 경로 추종 <code>path_follower</code>: 속도 명령 · 도착 · 정체 판정</li>
        <li>Go2 보행 정책이 속도 명령을 받아 걷는 Isaac 브리지, 출발 지점 기준 이동 거리</li>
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
      </ul>
      <img src="https://img.shields.io/badge/Python-3776AB?style=flat-square&logo=python&logoColor=white"/> <img src="https://img.shields.io/badge/ROS2_Jazzy-22314E?style=flat-square&logo=ros&logoColor=white"/> <img src="https://img.shields.io/badge/NumPy-013243?style=flat-square&logo=numpy&logoColor=white"/> <img src="https://img.shields.io/badge/JSON-000000?style=flat-square&logo=json&logoColor=white"/> <img src="https://img.shields.io/badge/pytest-0A9EDC?style=flat-square&logo=pytest&logoColor=white"/> <img src="https://img.shields.io/badge/rosbridge-22314E?style=flat-square&logo=ros&logoColor=white"/> <img src="https://img.shields.io/badge/React-20232A?style=flat-square&logo=react&logoColor=61DAFB"/>
    </td>
  </tr>
</table>

<br/>

<div align="center">

**⭐ 감사합니다!**

</div>
