# ARES — 재난 현장 자율 정찰 및 다중 로봇 협업 구조 시스템

ROKEY 협동3 A1 팀 프로젝트 워크스페이스입니다.  
화재·연기·붕괴 잔해가 존재하는 재난 현장에서 4족 보행 로봇(Go2 1호기 정찰 / 2호기 지원)의 자율 탐색, 조난자 탐지, 조건부 구조물품 전달 및 관제 보고 시나리오를 디지털 트윈 기반으로 구현·검증합니다.

## Workspace Structure

```text
ares/
├── build/              # colcon 빌드 중간 산출물 (gitignore)
├── install/            # colcon 빌드 실행 패키지 및 환경 설정 (gitignore)
├── log/                # colcon 빌드 및 실행 로그 (gitignore)
├── src/                # ROS 2 패키지 소스 코드 (Ubuntu 24.04, System Python 3.12)
├── isaacpjt/           # Isaac Sim 시뮬레이션 및 에셋 (Isaac Sim 내장 Python 3.11, ROS 2 Bridge 연동)
│   ├── COLCON_IGNORE   # colcon build 탐색 제외 마커
│   ├── scenes/         # 시뮬레이션 USD 씬 파일
│   └── scripts/        # Isaac Sim standalone 실행 스크립트
├── scripts/            # 공통 환경 설정 및 실행 스크립트
└── docs/               # 요구사항·설계·실험 문서
```

## Runtime Separation

* **`src/` (ROS 2 Jazzy / Python 3.12):** ROS 2 노드, 인터페이스, 네비게이션, 인식, 관제 UI 패키지를 관리합니다.
* **`isaacpjt/` (Isaac Sim / Python 3.11):** Isaac Sim 씬 및 standalone 스크립트를 관리합니다. `COLCON_IGNORE` 파일이 포함되어 있어 `colcon build` 시 자동으로 제외됩니다.

## Quick Start

```bash
# 1. 저장소 클론
git clone https://github.com/qownsdud/ares.git
cd ares

# 2. ROS 2 워크스페이스 빌드
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## 웹 데모 실행 (지도 클릭 → 경로 계획 → 가짜 로봇 이동)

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

## Isaac Go2 브리지 (fake_go2 대신 Isaac Sim 의 Go2 가 걷는다)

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

## 두 대 실행 (Isaac Go2 x 2, ROS_DOMAIN_ID 102)

Isaac 한 씬에 Go2 두 대 (`/World/Go2_1`, `/World/Go2_2`) 를 띄우고, 로봇마다 `/robotN/cmd_vel` → RL 정책 → `/robotN/odom` · TF 를 낸다.
한 대 브리지 (`run_go2_ros_bridge.py`) 는 그대로 두고 새 파일로 만들었다.
**ROS_DOMAIN_ID 는 102** 를 쓴다 (같은 네트워크의 다른 로봇 PC 가 101 에서 `/robot1` 을 쓴다). 모든 터미널에서 `export ROS_DOMAIN_ID=102`.

```text
                         ┌─ /robot1/path_planner ─plan─▶ /robot1/path_follower ─cmd_vel─┐
goal_pose (웹 / CLI) ────┤                                                              ├─▶ Isaac 두 대 브리지
                         └─ /robot2/path_planner ─plan─▶ /robot2/path_follower ─cmd_vel─┘   (정책 1 개, (2, 235) 묶음 추론)
/map (공용) ◀ map_server                                  /robotN/odom · TF robotN/odom → robotN/base_link ◀──┘
TF: map → robot1/odom, map → robot2/odom (static, 항등: Isaac world = map)
```

### 파일

| 파일 | 역할 |
|---|---|
| `isaacpjt/scripts/run_go2_multi_bridge.py` | N 대 브리지 (기본 2). 로봇별 높이 스캔 · 넘어짐 reset · 명령, 정책은 한 번 로드해 묶어서 추론, 성능 로그 |
| `isaacpjt/scripts/run_multi_bridge.sh` | 위 스크립트를 `run_bridge.sh` 환경으로 실행 (기본 `ROS_DOMAIN_ID=102`) |
| `isaacpjt/scripts/go2_multi_core.py` | Isaac 없이 테스트하는 부분 (spawn 파싱, 자기 몸 판정, frame 이름, 성능 로그) |
| `src/ares_planning/launch/multi_robot_demo.launch.py` | 공용 `/map`, `map → robotN/odom`, 로봇별 planner · follower (+ `use_fake_go2`), rosbridge 9090 |
| `src/ares_planning/tools/bench_cmd_vel.py` | 정한 로봇에만 cmd_vel 을 보내며 모든 로봇의 odom Hz · 이동 · GPU · CPU 를 잰다 |
| `src/ares_planning/tools/multi_goal_check.py` | 로봇마다 다른 goal_pose 를 보내고 ARRIVED 까지 지켜본다 |
| `src/ares_planning/tools/gait_check.py` | 직진 · 회전 명령을 보내고 속도 추종 오차 · 넘어짐 · 몸 높이를 잰다 (아래 걸음 품질 비교) |

브리지 옵션 (한 대 브리지와 같은 것은 생략: `--mode`, `--no-fire`, `--headless`, `--cmd-timeout`, `--reset-hold`, `--no-realtime`)

| 옵션 | 기본값 | 뜻 |
|---|---|---|
| `--robots N` | `2` | 로봇 대수 |
| `--spawns "x,y,yaw;x,y,yaw"` | `-4.8,4.0,0.0;-2.0,4.0,0.0` | 시작 위치 (spawn 주변 1.55 m 잔해는 모든 spawn 기준으로 치운다) |
| `--odom-frame` / `--base-frame` | `{ns}/odom` / `{ns}/base_link` | TF frame 템플릿. 접두사 없이: `--odom-frame odom --base-frame base_link` |
| `--trace 디렉터리` | `~/ares_logs/multi_trace_<시각>/` | 로봇별 `robotN.csv` |
| `--perf-period` / `--perf-csv` | `10` s / `~/ares_logs/multi_perf_<시각>.csv` | 성능 로그 (아래 표의 구간별 ms) |
| `--torch-threads` | `2` | 정책 추론 CPU 스레드. torch 기본값 (= 코어 수 24) 은 불 + 창에서 Kit 과 CPU 를 다퉈 크게 느려진다 |
| `--spin-per-frame` | `max(2, N)` | 프레임당 rclpy `spin_once` 횟수 (한 번 약 0.3 ms) |

- 높이 스캔 레이는 **자기 몸만** 뚫고 지나가고 다른 로봇은 장애물로 본다 (`/World/Go2_1` 자신과 그 아래만 비교. `"/World/Go2"` 접두사 비교는 두 로봇을 다 무시하므로 쓰지 않는다).
- 넘어짐은 로봇별로 감지해 **그 로봇만** 자기 spawn 으로 되돌린다.
- `--spawns` 값이 `-` 로 시작해도 된다 (`--spawns -3.0,10.0,0.0;...`).

### 실행

```bash
# 터미널 1: 지도 + 로봇별 경로 계획 · 추종 + rosbridge (fake_go2 없이)
cd ~/ares-multi && source /opt/ros/jazzy/setup.bash && source install/setup.bash && export ROS_DOMAIN_ID=102
ros2 launch ares_planning multi_robot_demo.launch.py use_fake_go2:=false stuck_timeout:=60
#   Isaac 없이 확인: use_fake_go2:=true (기본) 로 fake_go2 두 대

# 터미널 2: Isaac Go2 두 대 (창 + 불. 가볍게: --no-fire --headless)
cd ~/ares-multi && isaacpjt/scripts/run_multi_bridge.sh

# 터미널 3: 웹 → http://localhost:5173  지도 오른쪽 아래 [1호기 | 2호기] 로 로봇을 고르고 (키 1 · 2) [목표 지정] (키 G) 후 클릭
cd ~/ares-multi/ui_web && npm run dev

# 터미널 4: 확인
source /opt/ros/jazzy/setup.bash && source ~/ares-multi/install/setup.bash && export ROS_DOMAIN_ID=102
python3 src/ares_planning/tools/multi_goal_check.py --goal robot1=-14.0,10.0 --goal robot2=-10.0,4.0   # 다른 목표 → 둘 다 ARRIVED
python3 src/ares_planning/tools/bench_cmd_vel.py --robots robot1,robot2 --cmd robot1=0.3 --duration 15  # robot1 만 움직이는지
ros2 run tf2_tools view_frames                                                                         # TF 나무
```

`stuck_timeout:=60` 인 이유: `path_follower` 는 **목표까지 직선 거리**가 10 s 동안 줄지 않으면 FAILED 를 낸다.
처음에 목표에서 멀어지는 우회 경로 (예: (-2, 4) → (-4.8, 10) 은 직선 6.6 m, 경로 26.5 m) 는 정상인데도 FAILED 가 된다 (노드는 고치지 않음).

### 확인 결과 (2026-12-11, RTX 5080 Laptop 16 GB, Core Ultra 9 275HX 24 코어, 62 GB)

성능: cmd_vel 0.3 m/s 30 s (두 대는 동시), spawn `-3.0,10.0,0.0;-6.0,10.0,3.1416` (y = 10 복도, 등을 맞댐). 실시간 맞추기 켬 (RTF 최대 1.0).
`ms` 는 50 Hz 프레임 하나 (예산 20 ms) 의 평균. odom Hz 는 `bench_cmd_vel.py` 로 받은 값.

| 조건 | RTF | odom Hz | 넘어짐 | GPU / VRAM | CPU 전체 / Isaac | 프레임 | PhysX | 렌더 · Kit | 높이 스캔 | 정책 | spin |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 한 대, 원래 브리지 (`run_bridge.sh`), headless 불 끔 | 1.00 | 50.0 | 0 | 26 % / 5.1 GB | 30 % / 6.9 코어 | — | — | — | — | — | — |
| 한 대, headless 불 끔 | 1.00 | 50.0 | 0 | 26 % / 5.0 GB | 17 % / 3.6 코어 | 12.9 | 1.4 | 7.0 | 2.3 | 0.16 | 0.6 |
| **두 대, headless 불 끔** | **1.00** | **50.0 / 50.0** | **0** | 27 % / 5.0 GB | 18 % / 4.1 코어 | 15.3~16.1 | 2.0~2.5 | 8.1 | 3.1 (1.7 + 1.4) | 0.18 | 0.5 |
| 한 대, 창 + 불 | 1.00 | 50.0 | 0 | 37 % / 6.6 GB | 22 % / 5.2 코어 | 15.7 | 1.5 | 9.0 | 1.9 | 0.25 | 0.6 |
| **두 대, 창 + 불** | **1.00** | **49.6~50.0** | **0** | 38 % / 6.6 GB | 24 % / 5.8 코어 | 18.4~19.2 | 1.8~2.4 | 10.6 | 2.9 (1.6 + 1.3) | 0.3 | 0.7 |
| (참고) 두 대, 창 + 불, 고치기 전 (torch 24 스레드) | 0.62 | 31.9 | 0 | 26 % / 6.6 GB | 58 % / 13.7 코어 | 32.3 | 3.3 | 11.7 | 3.0 | **10.9** | 0.5 |
| (참고) 두 대, headless, 고치기 전 (torch 24, spin 10 회) | 0.89~0.91 | 45.2 | 0 | 25 % / 4.9 GB | 41 % / 9.7 코어 | 22.0 | 4.1~4.8 | 8.6 | 3.0 | 1.4~1.9 | **2.8** |

- 여유: 두 대 headless 를 `--no-realtime` 로 돌리면 RTF 1.23~1.25 (프레임 약 16 ms).
- 병목 순서 (두 대, 창 + 불): 렌더 · Kit 10.6 ms > 높이 스캔 2.9 ms (로봇당 약 1.5 ms, 187 레이) > PhysX 2 ms. 정책 묶음 추론은 0.3 ms 로 대수에 거의 무관.
- 두 대일 때만 약 20 s 마다 한 번 프레임이 180~210 ms 걸린다 (odom 최대 간격 0.18~0.23 s, 렌더 · Kit 구간). 원인은 아직 모른다. 한 대에서는 없다.

동작 (두 대, 창 + 불, 같은 세션에서 차례로):

| 시험 | robot1 | robot2 | 결과 |
|---|---|---|---|
| 60 s 정지 | 0.46 m 흔들림, 넘어짐 0 | 0.00 m, 넘어짐 0 | odom 50 Hz |
| `/robot1/cmd_vel` 만 0.3 m/s 15 s | 2.31 m 이동 (브리지 수신 273) | 0.00 m (수신 0) | 섞임 없음 |
| `/robot2/cmd_vel` 만 0.3 m/s 15 s | 0.09 m (수신 그대로 301) | 5.42 m 이동 (수신 301) | 섞임 없음 |
| 두 대 동시 0.3 m/s 30 s | 넘어짐 0 | 넘어짐 0 | 49.6 / 49.7 Hz (둘 다 북쪽 벽에 닿아 이동은 적음) |

목표 (headless 불 끔, `multi_goal_check.py`):

| 로봇 · 시작 | 목표 | fake_go2 | Isaac |
|---|---|---|---|
| robot1 (-4.8, 4.0) | (8.0, 3.0) | ARRIVED 18.4 s, 0.195 m | FAILED: (0.9, 1.5) 에서 막힘. 무너진 I빔 `IBeam_01_Lobby_SouthEntry` (바닥 위 0.46 m) + 잔해 (0.2~0.34 m) 가 지도에 없다 |
| robot2 (-2.0, 4.0) | (-4.8, 10.0) | ARRIVED 35.0 s, 0.229 m (`stuck_timeout:=60`) | FAILED: 같은 동쪽 통로로 가다 robot1 뒤 0.56 m 에서 막힘 (planner 는 다른 로봇을 모른다) |
| robot1 (-6.0, 10.0, π) | (-14.0, 10.0) | — | **ARRIVED 15.0 s, 0.274 m** |
| robot2 (-4.8, 4.0, π) | (-10.0, 4.0) | — | **ARRIVED 7.2 s, 0.293 m** |

웹 (headless Chrome 으로 확인): `2` → `G` → (-10, 4) 클릭 → `/robot2/goal_pose` (-9.99, 4.01) 발행, 오른쪽 위 배지 "2호기 경로 계획 중 → 이동 중 → 도착", 목표 마커는 로봇 색 (1호기 파랑, 2호기 주황).

TF (`view_frames`, fake · Isaac 모두): `map → robot1/odom → robot1/base_link`, `map → robot2/odom → robot2/base_link` (odom → base_link 50.2 Hz).
테스트: `isaacpjt/scripts/tests` 35 (새 `test_go2_multi_core.py` 27 포함), `ares_planning` 48, `ares_control` 14, `ares_ui` 43, `ui_web` 65 (vitest) 통과.

### 걸음 품질 비교 (모터 한계 · actuator · 에셋)

브리지 옵션 (`--actuator` 기본값은 이 비교 결과로 `dcmotor` 로 바꿨다. 원래 방식은 `--actuator pd`):

| 옵션 | 값 | 뜻 |
|---|---|---|
| `--effort-limits` | `original` (기본) / `train` | 모터 힘 상한. original: 모든 관절 35 N·m (원래 스크립트). train: env.yaml 과 같이 hip · thigh 23.7, calf 45.43 |
| `--actuator` | `dcmotor` (기본) / `pd` | pd: PhysX 관절 드라이브 (kp 25, kd 0.5). dcmotor: Isaac Lab `DCMotor` 처럼 물리 스텝 (200 Hz) 마다 토크를 계산해 `set_joint_efforts` (드라이브 kp · kd 는 0, saturation 23.7 / 45.43, velocity limit 30.1 / 15.7 rad/s). 식은 `~/IsaacLab` (커밋 0926c5c04) 의 `actuator_kernels.py dc_motor_clip` · `actuator_pd.py IdealPDActuator.compute` 에서 옮겼다 (`go2_multi_core.py`) |
| `--asset` | `urdf` (기본) / `isaaclab` | isaaclab: Isaac Sim 5.1 에셋 `Isaac/Robots/Unitree/Go2/go2.usd` (관절 이름 · 순서가 정책 순서와 같다. 이름으로 매핑) |

- 참고: URDF 에셋 USD 에도 이미 학습 값 (23.7 / 45.43 N·m, 30.1 / 15.7 rad/s) 이 들어 있는데, 원래 스크립트가 `set_max_efforts(35)` 로 덮어쓴다 (calf 는 학습보다 약하다).
- `/robotN/reset_pose` (std_msgs/Empty) 를 보내면 그 로봇만 시작 위치로 되돌린다 (시험용).
- 측정: `src/ares_planning/tools/gait_check.py` (정지 3 s → 직진 0.5 m/s 20 s → 시작 위치로 되돌림 → 회전 0.5 rad/s 10 s).
  한 대, headless 불 끔. 지도와 씬 모두 장애물이 없는 직선 구간 A (16.1, 8.2) -x 방향, B (5.77, 7.32) +y 방향. 둘 다 폭 ±1.2 m.

| 조합 (구간) | 직진 vx 평균 (오차, RMS) | 20 s 전진 · 옆 · 방향 변화 | 처음 1~9 s 속도 | 회전 실제 wz (명령 0.5) | 넘어짐 | 몸 높이 |
|---|---|---|---|---|---|---|
| urdf · pd · original (A) (예전 기본) | 0.25 (-0.25, 0.33) | 4.8 m · -2.1 m · -91° (12 s 에 벽) | 0.47 | 0.50 | 0 | 0.28 |
| urdf · pd · train (A) | 0.25 (-0.25, 0.33) | 위와 같음 | 0.47 | 0.38 | 0 | 0.28 |
| **urdf · dcmotor (A) 지금 기본** | **0.49 (-0.01, 0.05)** | **9.6 m · +1.2 m · +30°** | 0.48 | 0.38 | 0 | 0.28 |
| isaaclab · pd · original (A) | 0.41 (-0.10, 0.22) | 18~21 s 에 넘어짐 | 0.49 | 0.46, 5.0 s 에 넘어짐 | 2 | 0.37 |
| isaaclab · pd · train (A) | 0.41 (-0.09, 0.22) | 18~21 s 에 넘어짐 | 0.49 | 0.54, 5.8 s 에 넘어짐 | 2 | 0.37 |
| isaaclab · dcmotor (A) | 0.37 (-0.13, 0.20) | 4.7 m · +4.0 m · +137° | 0.37 | 0.29, 5.6 s 에 넘어짐 | 1 | 0.29 |
| urdf · pd · original (B) | 0.20 (-0.30, 0.38) | 3.9 m · -1.2 m · -30° (9 s 에 벽) | — | 0.46 | 0 | 0.31 |
| **urdf · dcmotor (B)** | **0.49 (-0.01, 0.05)** | **9.7 m · -0.6 m · +18°** | — | 0.29 | 0 | 0.27 |

- 직진 20 s 평균은 휘어서 벽에 닿은 뒤의 정지까지 포함한다. "처음 1~9 s 속도" 는 벽에 닿기 전 (trace 위치로 계산).
- original 과 train 은 직진에서 결과가 소수점 셋째 자리까지 같다 (걸을 때는 토크가 23.7 N·m 에 닿지 않는다). 차이는 회전에서만.
- Isaac 에셋은 세 조합 모두 넓은 곳에서 제자리 회전 중에 넘어졌다. 몸 높이도 0.37 m 로 다르다 (원인 미확인).
- 시뮬레이션은 결정적이라 (같은 시작 → 같은 결과) 반복 대신 구간 B 에서 상위 두 조합을 다시 쟀다.

### 알려진 문제 (두 대)

- 경로 계획은 지도만 본다. 두 로봇이 같은 통로를 지나면 서로 막힌다 (위 표). 다른 로봇 odom 을 지도에 얹거나 통로 예약이 필요하다.
- 지도에 없는 잔해가 많다: y = 4 복도 x ≈ -0.6, y = 10 복도 x ≈ -0.8 (`Coal_01`, `Chunk_191`), 로비 남쪽 입구 I빔 · 잔해. 순수 vx 명령으로 걸어도 옆으로 휘어 (30 s 에 0.8~2 m) 벽에 닿는다.
- 정지 명령에서도 몸이 조금 밀린다 (60 s 에 0~0.46 m).

## Git Guidelines

* `build/`, `install/`, `log/`는 커밋하지 않습니다.
* 코드 내 절대 경로(`/home/...`) 사용을 지양하고 패키지 상대 경로(`ament_index_python` 등)를 사용합니다.
* 100MB 이상 대용량 에셋(`.usd`, `.pt`, `.onnx`, 영상 등)은 Git에 직접 올리지 않고 Git LFS 또는 별도 공유 링크를 사용합니다.
