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

## Git Guidelines

* `build/`, `install/`, `log/`는 커밋하지 않습니다.
* 코드 내 절대 경로(`/home/...`) 사용을 지양하고 패키지 상대 경로(`ament_index_python` 등)를 사용합니다.
* 100MB 이상 대용량 에셋(`.usd`, `.pt`, `.onnx`, 영상 등)은 Git에 직접 올리지 않고 Git LFS 또는 별도 공유 링크를 사용합니다.
