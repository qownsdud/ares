# ares_ui — 관제 웹 UI용 ROS 측 패키지

관제 화면은 레포 루트의 `ui_web/`(React)에 있습니다.
이 패키지는 그 화면이 붙을 ROS 쪽을 담당합니다.

| 구성 | 역할 |
|---|---|
| `ares_ui/mission_states.py` | 임무 상태 상수. mission_fsm도 같은 파일을 사용합니다 (`ui_web/src/config/missionStates.ts`와 같은 값). |
| `ui_mock` (실행 파일) | 가짜 데이터 노드: 병원 지도와 고정 시나리오, `/start_mission`·`/mission/stop` 서비스 서버 |
| `launch/ui_demo.launch.py` | `rosbridge_websocket`(9090)과 `ui_mock`을 함께 실행 |

## 실행

```bash
# 필요 패키지 (처음 한 번)
sudo apt install ros-jazzy-rosbridge-suite

cd ares   # 레포 루트
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select ares_ui
source install/setup.bash

# 터미널 1: rosbridge + ui_mock
ros2 launch ares_ui ui_demo.launch.py
ros2 launch ares_ui ui_demo.launch.py mock_speed:=2.0   # 시나리오를 4배 빠르게
ros2 launch ares_ui ui_demo.launch.py port:=9091        # rosbridge 포트 변경

# 터미널 2: 웹 UI (ui_web/README.md 참고)
cd ui_web && npm install && npm run dev
```

UI 없이 터미널에서 시나리오를 시작·정지할 수도 있습니다.

```bash
ros2 service call /start_mission std_srvs/srv/Trigger
ros2 service call /mission/stop  std_srvs/srv/Trigger
```

## 토픽 · 서비스

| 이름 | 타입 | 발행 | 비고 |
|---|---|---|---|
| `/map` | nav_msgs/OccupancyGrid | ui_mock | TRANSIENT_LOCAL, reliable. 5초마다 재발행 (`map_republish_sec`) |
| `/robot1/odom`, `/robot2/odom` | nav_msgs/Odometry | ui_mock | 20 Hz, pose는 **map 좌표** |
| `/robot1/plan`, `/robot2/plan` | nav_msgs/Path | ui_mock | 남은 경로, 2 Hz |
| `/robot1/trail` | nav_msgs/Path | ui_mock | 1호기가 지나온 길, 2 Hz |
| `/victims` | geometry_msgs/PoseArray | ui_mock | 발견된 요구조자 전체 목록 (map 좌표), 2 Hz |
| `/mission/state` | std_msgs/String | ui_mock (나중에 mission_fsm) | 상태가 바뀌면 즉시, 그 외 2 Hz |
| `/start_mission` | std_srvs/Trigger | ui_mock 서버 | 출동 |
| `/mission/stop` | std_srvs/Trigger | ui_mock 서버 | 정지 |
| `/robot1/goal_pose` | geometry_msgs/PoseStamped | 웹 UI → ui_mock 구독 | 지도에서 지정한 1호기 목표 (`frame_id: map`) |

`/map`을 5초마다 다시 발행하는 이유가 있습니다.
rosbridge가 ui_mock보다 먼저 `/map`을 구독하면 VOLATILE로 연결되어, 한 번만 발행한 지도를 놓칠 수 있기 때문입니다.

### ui_mock 파라미터

| 파라미터 | 기본값 | 설명 |
|---|---|---|
| 토픽/서비스 이름 (`map_topic`, `robot1_odom_topic`, … `stop_service`) | 위 표 | |
| `speed` | 0.5 | 로봇 속도 [m/s] |
| `publish_rate` | 20.0 | odom 발행 주기 [Hz] |
| `frame_id` | `map` | |
| `map_republish_sec` | 5.0 | 0이면 재발행하지 않음 |
| `follow_goal_pose` | true | false면 `/robot1/goal_pose`를 구독하지 않음 (launch 인자 `mock_follow_goal:=false`) |

## 임무 상태 값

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

## ui_mock 시나리오 (랜덤 없음)

지도는 40 m × 20 m, 0.05 m/칸(800×400), origin은 (-20, -10)입니다.
바깥벽, 가운데 복도, 방 4개, 잔해 2개로 되어 있으며 `ares_ui/hospital_map.py`에 정의되어 있습니다.
탐색 지점과 시간 상수는 `ares_ui/mock_scenario.py` 상단에 있습니다.

1. `DISPATCH_R1`: 1호기가 시작점 (-18, 0)에서 지점 1 (-10, 5)로 이동합니다 (0.5 m/s, 직선 보간).
   직선이 벽을 뚫지 않도록 문 앞 경유점(`VIA_POINTS`)을 거칩니다.
2. `SEARCHING`: 지점 2 (10, -5)로 이동합니다.
3. `VICTIM_FOUND`: 지점 2에서 요구조자 (11.5, -6.2)를 발견하고 `/victims`를 발행한 뒤 2초 유지합니다.
4. `DISPATCH_R2`: 2호기가 1호기 trail을 따라 요구조자 옆까지 갑니다. 지점 1에 들른 막다른 구간은 잘라냅니다. 그동안 1호기는 지점 3 (10, 5)을 탐색합니다.
5. `DELIVERING`: 2호기가 2초 동안 멈춰 물자를 내려놓습니다.
6. `RETURNING`: 두 로봇이 시작점으로 돌아갑니다.
7. `DONE` (0.5 m/s 기준 약 4분)

정지 서비스를 부르면 로봇이 그 자리에서 멈추고 상태가 `IDLE`이 됩니다.
다시 출동하면 멈춘 곳부터 이어서 진행하고, `DONE` 뒤에 출동하면 처음부터 다시 시작합니다.

### 수동 목표 (`/robot1/goal_pose`)

웹 UI의 "목표 지정"으로 받은 목표로 1호기를 움직입니다. **UI 확인용 가짜 동작입니다.**

- 1호기가 목표까지 **직선**으로 가서 (0.5 m/s), 목표 방향으로 제자리 회전합니다.
- 경로 계획을 하지 않으므로 **벽을 통과합니다.** 실제 경로 계획과 추종은 경로 계획 노드와 `ares_control`이 맡습니다.
- 시나리오 진행 중에 목표를 받으면 시나리오를 중단하고 목표로 갑니다 (상태 `IDLE`).
- 정지 서비스를 부르면 그 자리에서 멈춥니다. 이후 출동하면 시나리오를 처음부터 시작합니다 (로봇은 시작점으로 돌아간 상태에서 출발).
- `frame_id`가 `map`이 아니면 무시하고 경고 로그를 남깁니다.
- `follow_goal_pose:=false`로 끌 수 있습니다. 경로 계획 + 가짜 Go2로 실제처럼 움직이는 데모는
  `ros2 launch ares_planning web_nav_demo.launch.py`를 쓰세요 (ui_mock을 실행하지 않습니다. 레포 루트 README "웹 데모 실행").

## 테스트

```bash
colcon test --packages-select ares_ui && colcon test-result --verbose
```

다음을 검사합니다.

- 지도의 벽, 문, 잔해 위치
- 시나리오의 상태 순서와 결정성 (항상 같은 결과)
- 로봇이 벽을 통과하지 않는지, 정지/재개 동작
- 좌표 ↔ 셀 변환
