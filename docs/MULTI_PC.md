# ARES · 시뮬레이션 PC / 관제 PC 2대로 나눠 실행하기

> 명령은 모두 `integration/stack_cmds.py` 한곳에서 만든다. `integration/run_ares.sh`, `integration/run.py`, `ros2 launch ares_bringup`, `ros2 run` 이 모두 같은 명령을 띄운다.

## 빠른 실행 (원클릭 스크립트)
```bash
# 1) 관제 PC (PC B, CPU 전용 · GPU/YOLO 불필요)
integration/run_ares.sh --pc pc_b

# 2) 시뮬레이션 PC (PC A, GPU · Isaac Sim + v3_highspec + 열화상 + 3카메라 창)
integration/run_ares.sh --pc pc_a
```
*(두 PC는 같은 `ROS_DOMAIN_ID` (기본 `101`, `ROS_DOMAIN_ID=103 integration/run_ares.sh --pc ...` 처럼 두 PC 에 같은 값으로 변경 가능) 와 `RMW_IMPLEMENTATION=rmw_fastrtps_cpp` 를 사용한다.)*

## 노드 배치
| PC | 노드 | 이유 |
|---|---|---|
| A (GPU) | sim, filter, mapper, people, inputs, controller, planner, bridge, heartbeat | 카메라 · 깊이 · 1.6 MB 지도 (`/map_fused`) 를 A 안에서 쓴다. robot1 속도 관문 (bridge) 이 시뮬레이터 옆에 있다 |
| B (관제) | slam, nav (Nav2 두 로봇 · mission_fsm · robot_task_server · rosbridge), web, heartbeat, RViz, 브라우저 | 판단 · 관제. GPU 필요 없음 |

PC 사이는 약 1.8 MB/s (14 Mbit/s, 한 PC 실측 `~/ares_logs/multipc_20261215_180407_bw/bw_all.json`). 가장 큰 것은 `/map_web` (1.57 MB, 0.7 Hz). **유선을 권한다.**

## 준비 (두 PC 모두, 같은 커밋)
```bash
cd <저장소>
git checkout main && git pull origin main
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
export ROS_DOMAIN_ID=101 RMW_IMPLEMENTATION=rmw_fastrtps_cpp   # integration/run_ares.sh 기본값과 같게
unset ROS_LOCALHOST_ONLY
```
- PC A 만: Isaac Sim (`~/isaacsim`, 다르면 `export ISAACSIM_DIR=...`), YOLO 파이썬 (`~/yolo_venv`), `python3 -m pip install --target ~/scope_pylibs --no-deps -r integration/requirements-scope.txt`
- PC B 만: `cd frontend && npm ci && npm run build && cd ..`, apt: `ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox ros-jazzy-rosbridge-server`

## 실행
```bash
# PC B (먼저 켜도 된다: PC A 의 /clock 이 올 때까지 기다린다). RViz · 브라우저가 뜬다 → 출동
ros2 launch ares_bringup pc_b.launch.py

# PC A (Isaac 창이 뜬다)
ros2 launch ares_bringup pc_a.launch.py
# 사람 배치 · 시간 제한 예 (full_slam_1 과 같은 5명)
ros2 launch ares_bringup pc_a.launch.py people:="0.0,0.8,90;14.5,33.0,270,side;23.5,20.2,180;-46.0,2.5,180,prone;-28.0,19.0,270" time_limit:=3600

# 한 PC 에 전부 (python3 integration/run.py 와 같은 명령)
ros2 launch ares_bringup full_mission.launch.py
```
- 인자: `area`, `slam`, `explorer`, `drive`, `yolo`, `imgsz`, `yolo_conf`, `time_limit`, `max_vx`, `wall_side`, `people`, `sim` (sim_2robots.py 에 더 줄 것), `headless`, `log_dir`, `peer_timeout`, `dwa_config` (DWA 값 JSON, 비우면 지금 값). 기본값은 run.py 와 같다. **`slam`, `area`, `drive`, `time_limit` 은 두 PC 에 같은 값을 준다.**
- 기록: `~/ares_logs/version2_<날짜_시간>_pc_a` / `_pc_b` (노드마다 `<이름>.log`, 띄운 명령 `cmd_<pc>.txt`)
- 끄기: 두 PC 에서 각각 `Ctrl+C`.
- 중요 노드 (sim, filter, mapper, planner, controller, inputs, bridge, nav, heartbeat) 가 죽으면 그 PC 묶음 전체가 꺼진다. people, slam, web 은 2초 뒤 다시 켠다 (4번까지).

## 노드 하나만 (점검용)
`ros2 run ares_bringup ares_<이름> [run.py 와 같은 인자]`. 로그는 화면에 나온다.
```bash
ros2 run ares_bringup ares_planner            # 기본값으로 planner 만
ros2 run ares_bringup ares_heartbeat --pc pc_b
```
이름: `ares_sim ares_filter ares_mapper ares_people ares_inputs ares_controller ares_planner ares_bridge ares_slam ares_nav ares_web ares_heartbeat`.
launch 에서 하나를 빼고 따로 켜려면 launch 대신 `python3 integration/run.py --pc pc_b --only nav,web,heartbeat` 처럼 띄운 뒤 빠진 것을 `ros2 run` 으로 켠다.

## run.py 로 나누기 (한 PC 안에서 시험)
```bash
python3 integration/run.py --pc pc_b        # 터미널 1
python3 integration/run.py --pc pc_a        # 터미널 2
python3 integration/run.py --print-commands --pc pc_a     # 띄울 명령만 본다
```

## 안전 장치
- 시뮬레이터: 로봇마다 cmd_vel 이 시뮬 시각 0.5 초 동안 안 오면 정지 (`sim_2robots.py`). PC B 가 죽으면 robot2 는 바로 선다.
- heartbeat: PC 마다 `/ares/heartbeat/pc_a`, `/pc_b` 를 2 Hz (벽시계) 로 낸다. PC A 의 bridge 는 `pc_b` 가 1.5 초 (`peer_timeout`) 넘게 안 오면 robot1 속도를 0 으로 닫는다 (탐색 · 이동 · 몸 빼기 모두). 다시 오면 다시 연다. 상대가 끊기면 heartbeat 로그에 `[ERROR] 상대 ... 없음`.
- 한 PC 실행 (`run.py`, `full_mission`) 은 heartbeat 를 보지 않는다 (지금과 같다).

## 연결이 안 될 때
1. 같은 대역인가: `ip -br addr`, 상대에게 `ping`
2. 양쪽 `echo $ROS_DOMAIN_ID $RMW_IMPLEMENTATION $ROS_LOCALHOST_ONLY $ROS_AUTOMATIC_DISCOVERY_RANGE` 가 `101 rmw_fastrtps_cpp` 이고 (두 PC 가 같은 값) 나머지는 비어 있는가
3. `ros2 run demo_nodes_cpp talker` (A) / `ros2 run demo_nodes_cpp listener` (B) 로 서로 보이는가
4. 멀티캐스트: A `ros2 multicast receive`, B `ros2 multicast send`
5. 방화벽 (`sudo ufw status`): 도메인 101 은 UDP 7400 + 250×101 = 32650 ~ 32899 번대와 멀티캐스트 239.255.0.1. 바꾸기 전에 확인한다
6. B 에서 `ros2 topic hz /clock` 이 약 40 Hz, `ros2 topic echo /ares/heartbeat/pc_a --once`
