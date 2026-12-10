# ares_ui — ARES 관제 UI

관제 PC(PC5)에서 임무 상황을 지도 위에 보여 주는 PyQt5 UI(`rescue_ui`)와,
다른 노드 없이 UI를 시험하기 위한 가짜 데이터 노드(`ui_mock`)입니다.

| 실행 파일 | 역할 |
|---|---|
| `rescue_ui` | 관제 UI 노드. 지도, 로봇 2대, 경로, 요구조자, 임무 상태, 이벤트 로그 표시. 출동/정지 서비스 호출 |
| `ui_mock` | 병원 지도와 고정 시나리오(랜덤 없음)를 발행. `/mission/start`, `/mission/stop` 서비스 서버 |
| `launch/ui_demo.launch.py` | 위 두 노드를 함께 실행 |

## 실행

```bash
cd ~/ares
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select ares_ui
source install/setup.bash

ros2 launch ares_ui ui_demo.launch.py
ros2 launch ares_ui ui_demo.launch.py mock_speed:=2.0   # 시나리오를 4배 빠르게
```

UI의 **출동** 버튼을 누르면 시나리오가 시작됩니다. 0.5 m/s 기준으로 약 4분 걸립니다.
터미널에서 직접 호출할 수도 있습니다.

```bash
ros2 service call /mission/start std_srvs/srv/Trigger
ros2 service call /mission/stop  std_srvs/srv/Trigger
```

UI만 따로 실행하려면 `ros2 run ares_ui rescue_ui`를 쓰세요.
토픽 이름은 파라미터로 바꿀 수 있습니다.

```bash
ros2 run ares_ui rescue_ui --ros-args -p robot1_odom_topic:=/go2_1/odom
```

## rescue_ui 통신

### 구독

| 파라미터 | 기본 토픽 | 타입 | QoS | 내용 |
|---|---|---|---|---|
| `map_topic` | `/map` | nav_msgs/OccupancyGrid | reliable, TRANSIENT_LOCAL, depth 1 | 지도 |
| `robot1_odom_topic` | `/robot1/odom` | nav_msgs/Odometry | `qos_profile_sensor_data` | 1호기 위치 (map 좌표) |
| `robot2_odom_topic` | `/robot2/odom` | nav_msgs/Odometry | `qos_profile_sensor_data` | 2호기 위치 (map 좌표) |
| `robot1_plan_topic` | `/robot1/plan` | nav_msgs/Path | 기본 (depth 10) | 1호기 계획 경로 (점선) |
| `robot2_plan_topic` | `/robot2/plan` | nav_msgs/Path | 기본 (depth 10) | 2호기 계획 경로 (점선) |
| `robot1_trail_topic` | `/robot1/trail` | nav_msgs/Path | 기본 (depth 10) | 1호기가 지나온 길 (실선) |
| `victims_topic` | `/victims` | geometry_msgs/PoseArray | 기본 (depth 10) | 요구조자 위치 (map 좌표, 전체 목록) |
| `mission_state_topic` | `/mission/state` | std_msgs/String | 기본 (depth 10) | 임무 상태 (아래 상태 값) |

### 서비스 클라이언트

| 파라미터 | 기본 이름 | 타입 | 버튼 |
|---|---|---|---|
| `start_service` | `/mission/start` | std_srvs/Trigger | 출동 |
| `stop_service` | `/mission/stop` | std_srvs/Trigger | 정지 |

서버가 없으면 UI는 멈추지 않고 로그에 `서버 없음`만 남깁니다.
응답이 `service_timeout_sec` 안에 오지 않으면 `응답 없음`을 남깁니다.

### 기타 파라미터

| 파라미터 | 기본값 | 내용 |
|---|---|---|
| `odom_timeout_sec` | 1.0 | 이 시간 넘게 odom이 없으면 "연결 끊김" (회색) |
| `service_timeout_sec` | 3.0 | 서비스 응답 대기 시간 |
| `victim_match_dist` | 1.0 | 이 거리 안이면 같은 요구조자로 보고 번호를 유지 [m] |
| `use_sim_time` | false | true면 로그와 발견 시각을 `/clock` 기준(sim 초)으로 표시 |

> **좌표 가정:** odom, plan, trail, victims는 모두 **map 좌표**라고 가정합니다
> (`header.frame_id`는 보지 않음). 실제 로봇의 odom이 `odom` 프레임이면
> 나중에 TF 변환이나 map 좌표 pose 토픽으로 바꿔야 합니다.

## 임무 상태 값

`ares_ui/mission_states.py`에 정의되어 있으며, mission_fsm도 같은 파일을 사용합니다.

```python
from ares_ui import mission_states as ms
ms.SEARCHING, ms.label_of(state), ms.phase_of(state)
```

| 값 | 표시 이름 | 단계 |
|---|---|---|
| `IDLE` | 대기 | - |
| `DISPATCH_R1` | 1호기 출동 | 1 이동 |
| `SEARCHING` | 탐색 중 | 1 이동 |
| `VICTIM_FOUND` | 요구조자 발견 | 2 탐지 |
| `DISPATCH_R2` | 2호기 출동 | 3 2호기 지원 |
| `DELIVERING` | 물자 전달 중 | 3 2호기 지원 |
| `RETURNING` | 복귀 중 | 4 마무리 |
| `DONE` | 임무 완료 | 4 마무리 |
| `ERROR` | 오류 | - |

## ui_mock 시나리오

지도는 40 m × 20 m, 0.05 m/칸(800×400), origin은 (-20, -10)입니다.
바깥벽, 가운데 복도 1개, 방 4개, 잔해 2개로 되어 있으며 `ares_ui/hospital_map.py`에 정의되어 있습니다.
시나리오 상수(탐색 지점, 요구조자 위치, 시간)는 `ares_ui/mock_scenario.py` 상단에 있습니다.

1. `DISPATCH_R1`: 1호기가 시작점 (-18, 0)에서 지점 1 (-10, 5)로 이동합니다.
2. `SEARCHING`: 지점 2 (10, -5)로 이동합니다.
3. `VICTIM_FOUND`: 지점 2에서 요구조자 (11.5, -6.2)를 발견하고 `/victims`를 발행합니다.
4. `DISPATCH_R2`: 2호기가 1호기 trail을 따라 요구조자 옆까지 갑니다. 지점 1에 들른 구간은 잘라냅니다. 그동안 1호기는 지점 3 (10, 5)을 탐색합니다.
5. `DELIVERING`: 2호기가 2초 동안 멈춰 물자를 내려놓습니다.
6. `RETURNING`: 두 로봇이 시작점으로 돌아갑니다.
7. `DONE`

정지 서비스를 부르면 로봇이 그 자리에서 멈추고 상태가 `IDLE`이 됩니다.
다시 출동하면 멈춘 곳부터 이어서 진행하고, `DONE` 뒤에 출동하면 처음부터 다시 시작합니다.

`ui_mock` 파라미터는 토픽/서비스 이름(rescue_ui와 동일), `speed`(0.5 m/s),
`publish_rate`(odom 20 Hz), `frame_id`(map)입니다.

## 구현 메모

- rclpy와 Qt는 한 스레드에서 돕니다. QTimer(20 ms)가 `executor.spin_once(timeout_sec=0)`를
  최대 10번 호출합니다. spin_once는 한 번에 콜백 하나만 처리하기 때문입니다.
  ROS 콜백은 값만 저장하고, 화면 갱신은 QTimer(100 ms)가 합니다.
- map 좌표 → 픽셀 변환은 `ares_ui/map_geometry.py`의 `world_to_pixel`
  한 곳에서만 합니다. origin, resolution, origin yaw, y축 반전을 처리하며,
  테스트는 `test/test_map_geometry.py`에 있습니다.
- 화면 모듈(`ui_window.py`)과 순수 로직 모듈은 ROS에 의존하지 않으므로 ROS 없이도 테스트할 수 있습니다.

## 테스트

```bash
colcon test --packages-select ares_ui && colcon test-result --verbose
```

한글이 네모로 보이면 한글 폰트를 설치하세요: `sudo apt install fonts-nanum`
