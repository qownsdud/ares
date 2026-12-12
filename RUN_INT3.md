# Go2 두 대 + Nav2 + 관제 + 사람 탐지 실행 방법 (feature/int3-nav2-detect)

팀 main (e710e6a) 위에 **새 파일만** 더한 브랜치입니다. main 에 있던 파일은 바꾸지 않았습니다.

## 1. 준비물 (저장소에 없는 것)

| 무엇 | 둘 곳 (기본) | 크기 | 받는 방법 |
|---|---|---|---|
| Isaac Sim 5.1 | `~/isaacsim` (다르면 `export ISAACSIM_DIR=..`) | – | NVIDIA |
| ROS 2 Jazzy 패키지 | `/opt/ros/jazzy` | – | `sudo apt install ros-jazzy-navigation2 ros-jazzy-slam-toolbox ros-jazzy-rosbridge-server ros-jazzy-vision-msgs python3-colcon-common-extensions` |
| 걷기 정책 `policy.pt` | `~/nvidia_policy/exported/policy.pt` (다르면 `export ARES_POLICY=..`) | 1.2 MB | 아래 명령. 원래 노트북 파일 sha256 앞자리 `a6459eca` (직접 변환하면 내용은 같아도 sha 는 다를 수 있음) |
| `yolo11n.pt` (탐지할 때만) | `~/yolo_venv/weights/` | 5.4 MB | 아래 명령. sha256 앞자리 `0ebbc80d`. test1 브랜치에 있는 `yolo11n.pt` 와 같은 파일 |
| Node.js + npm (웹) | – | – | 원래 노트북은 Node 24 |
| 인터넷 | – | – | 병원 건물 · Go2 · 사람 모델을 NVIDIA 서버에서 불러온다 |

저장소에 **있는** 것: 병원 장면 `isaacpjt/scenes/hospital_fire_disaster.usd`, Nav2 지도 `int3/maps/hospital_fire_disaster.yaml · .png`.

```bash
# 걷기 정책: NVIDIA 공개 체크포인트 → policy.pt
mkdir -p ~/nvidia_policy/exported && cd ~/nvidia_policy
wget https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/6.1/Isaac/IsaacLab/PretrainedCheckpoints/rsl_rl/Isaac-Velocity-Rough-UnitreeGo2_physx_none_rsl_rl.pt
~/isaacsim/python.sh <저장소>/int3/export_nvidia_policy.py Isaac-Velocity-Rough-UnitreeGo2_physx_none_rsl_rl.pt exported/policy.pt

# YOLO (CPU 전용, 탐지할 때만)
uv venv ~/yolo_venv --python 3.12          # uv 가 없으면: python3 -m venv ~/yolo_venv (python3-venv 필요)
uv pip install --python ~/yolo_venv/bin/python torch torchvision --index-url https://download.pytorch.org/whl/cpu
uv pip install --python ~/yolo_venv/bin/python ultralytics "numpy<2" pyyaml
mkdir -p ~/yolo_venv/weights && cd ~/yolo_venv/weights && ~/yolo_venv/bin/python -c "from ultralytics import YOLO; YOLO('yolo11n.pt')"
```

받기 · 빌드:

```bash
git fetch origin && git checkout feature/int3-nav2-detect
source /opt/ros/jazzy/setup.bash && colcon build
```

## 2. 실행 (터미널마다 하나)

**모든 터미널에서 먼저** `export ROS_DOMAIN_ID=<번호>` — 같은 네트워크의 다른 사람과 겹치지 않게 (원래 노트북은 102).

```bash
int3/1_bridge.sh          # Isaac + 로봇 2대. HEADLESS=1 을 앞에 붙이면 화면 없이 (빠름)
int3/2_nav2.sh            # Nav2 두 대 + 지도 + rosbridge   (관제까지 쓰려면 이것 대신 int3/2_mission.sh)
int3/3_web.sh             # 관제 웹 http://localhost:5173
int3/4_detect.sh          # [초안] 사람 탐지. 브리지를 CAMERA=1 VICTIMS=1 로 켰을 때만
```

브리지가 쓰는 옵션 전체 (`1_bridge.sh` 안):

```
--robots 2 --names robot1,robot2 --spawns "7.0,7.0,0.0;18.7,3.6,3.1416" --clear-debris low
--policy <policy.pt> --match-train-friction --control-loop post --actuator dcmotor
--match-train ext_forces,damping,depenetration,solver,asset
--cmd-smooth skip-arc --cmd-min-vx 0.43 --cmd-max-wz 1.0 --fall-reset inplace --lidar-layers 0.10,0.30,0.50
(탐지) --person-cam --person-cam-rate 5 --person-cam-res 320x240 --victims isaacpjt/config/victims.yaml
```

걷기는 0.43 m/s 로만 하고 제자리 회전 대신 작은 원을 그린다 (그래야 넘어지지 않는다).
목표 보내기: 웹 지도 (robot1), 또는 `ros2 action send_goal /robot2/navigate nav2_msgs/action/NavigateToPose "{pose: {header: {frame_id: map}, pose: {position: {x: 16.0, y: 6.0}, orientation: {w: 1.0}}}}"`

## 3. 토픽 · 프레임

| 이름 | 형식 | 내는 쪽 |
|---|---|---|
| `/clock` | Clock | 브리지. **모든 노드 `use_sim_time:=true`** |
| `/robotN/odom` + TF `robotN/odom → robotN/base_link` | Odometry | 브리지. 값은 Isaac 의 실제 위치 (오차 없음) |
| `/robotN/scan` | LaserScan, 10 Hz, 360도, frame `robotN/lidar_link` | 브리지, 바닥 위 0.30 m 한 줄 |
| `/robotN/scan_obstacles` | LaserScan | 브리지, 0.10 / 0.30 / 0.50 m 중 가장 가까운 거리 (Nav2 장애물용) |
| `/robotN/camera/image_raw`, `/robotN/camera/camera_info` | Image rgb8, CameraInfo | 브리지 (`CAMERA=1`). TF `robotN/base_link → robotN/camera → robotN/camera_optical_frame` |
| `/map` | OccupancyGrid | map_server (`2_nav2.sh` · `2_mission.sh`) |
| TF `map → robotN/odom` | 고정 (항등) | `nav2_go2.launch.py` 의 static_transform_publisher |
| `/robotN/navigate` | 액션 NavigateToPose | Nav2 (`navigate_to_pose` 이름을 바꾼 것). 관제의 robot_task_server 가 부른다 |
| `/robotN/cmd_vel` | Twist | Nav2 → 브리지 |
| `/robotN/person/detections`, `/robotN/person/image_annotated` | Detection2DArray, Image | 탐지 노드 [초안] |
| `/victim/candidate` | ares_interfaces/VictimCandidate (map 좌표) | 좌표 변환 노드 [초안] → 관제 |

## 4. SLAM 붙이기

입력은 **`/robot1/scan`** 을 권한다 (`scan_obstacles` 는 높이가 섞여 벽이 흔들린다).

1. **먼저 비교만**: 평소대로 다 띄우고 `ros2 launch int3/slam.launch.py` → 지도를 `/slam_map` 으로만 내고 TF 는 내지 않는다. RViz 에서 `/map` 과 겹쳐 본다.
2. **SLAM 지도로 주행**: Nav2 를 `int3/2_nav2.sh start_map:=false map_tf_robots:=robot2` 로 띄우고 (저장 지도 끔, robot1 고정 변환 끔)
   `ros2 launch int3/slam.launch.py mode:=live` → SLAM 이 `/map` 과 `map → robot1/odom` 을 낸다.
   `2_mission.sh` 도 같은 인자를 받는다. 지도 토픽 이름이 다르면 `map_topic:=/이름`.
3. **robot2 가 robot1 지도를 쓰는 법**: 두 로봇의 Nav2 는 같은 `/map` 을 본다. robot2 의 `map → robot2/odom` 은 고정 (항등) 으로 둔다.
   두 odom 이 같은 좌표계 (Isaac 월드) 라서 맞는다. 실제 로봇에서는 robot2 위치 추정 (AMCL 등) 이 따로 필요하다.

같은 변환을 둘이 내면 로봇이 튄다: SLAM 이 `map → robot1/odom` 을 낼 때는 고정 변환을 꼭 끌 것.
1번 (비교) 은 짧게 확인했다: 로비를 돌며 만든 `/slam_map` 벽의 81% 가 저장 지도 벽과 10 cm 안. **2번 (mode:=live) 은 아직 돌려보지 않았다.** 안 되면 `int3/slam.yaml` 값을 slam_toolbox 에 직접 넣어 쓸 것.

## 5. 오늘 결과 (2026-12-12, RTX 5080 Laptop)

- Nav2 두 대만 (화면 · 카메라 없이): 로비 8/8, 서쪽 잔해 복도 6/7 도착, 넘어짐 0, RTF 1.00
- **통합 (16:24 주행)**: 서 있는 생존자 3명을 모두 찾고 (위치 오차 2 · 5 · 9 cm), 세 번 다 robot2 가 전달하고 복귀. 잘못 보낸 후보 0건, 넘어짐 0.
  시뮬레이션 시간 16분 26초, Isaac 창을 띄운 상태로 RTF 0.61
  - **완전 자동은 아니었다**: robot1 이 방 안 조각에 끼어 사람이 cmd_vel 로 빼 줬고, 그동안 순찰 29곳 중 5곳을 건너뛰었다. 그 방의 지점은 뺐고 (지금 28곳), 뺀 뒤로는 다시 돌려보지 않았다

**요구조자 판단** (`victim_candidate_node.py`): 2초 안에 3번 잡힘 → robot1 정지 → 앞이 비면 2 m 앞까지 → 3초 동안 봄
→ 화면의 60% 이상에서 잡히고 신뢰도 가운데값 0.65 이상이면 요구조자 → 온 길로 물러나 자리를 비우고 후보를 보냄. 아니면 순찰을 잇는다.

**보급 로봇**: 출발할 때 먼저 뒤로 1 m 물러난다 (`retreat_robots:=robot2`, `nav2_go2_bt_retreat.xml`). 사람 앞에서 원을 그리며 돌다 부딪히던 문제 때문.

**순찰 경로** (`int3/mission_nav2.yaml`): 로봇이 갈 수 있는 곳만 돈다. 방은 대부분 입구가 좁아 못 들어가서, 방까지 합치면 바닥의 3분의 1 정도만 본다. 제한 시간은 1800초.

**아직 안 된 것 · 알려진 문제**
- **끼면 스스로 못 나온다.** 몸 여유 공간이 물체에 닿으면 Nav2 가 앞뒤 움직임을 모두 충돌로 보고 막는다
- 끼거나 막혀 못 간 순찰 지점도 관제 결과에는 완료로 센다. 지원에 두 번 실패한 사람은 다시 지원하지 않는다
- 누운 사람은 거의 못 잡는다 (탐지 모델은 공개 yolo11n, 추가 학습 없음)
- 사람 위치를 바꿔서는 시험하지 않았다
- Nav2 의 남은 문제는 `NAV2_TODO.md`
