# ares_planning

Go2 **지도 기반 A\* 경로 계획**. 담당: 팀원3

```
관제(mission_fsm) ──navigate 액션──▶ path_planner ──/robotN/plan──▶ path_follower(ares_control) ──cmd_vel──▶ Go2
RViz · 관제 웹  ──goal_pose──────▶      ▲   ▲                              │
                         /map ──────────┘   └──── follow_status (ARRIVED/FAILED)
                         /robotN/odom ─────────────────────────────────────┘
```

지도는 미리 주어지고 SLAM은 쓰지 않습니다. 현재 위치는 Isaac 정답 위치(odom)이며 map과 같은 좌표로 취급합니다.

## 파일 구조

| 파일 | 역할 | ROS 필요 |
|---|---|---|
| `ares_planning/grid_map.py` | 지도 읽기 (map_server yaml+pgm/png, OccupancyGrid) · 좌표 변환 · 벽 부풀리기 · 장애물 추가 | ❌ |
| `ares_planning/astar.py` | A\* (8방향, octile, 모서리 가로지르기 금지, downsample, 시작·목표 옮기기) | ❌ |
| `ares_planning/path_utils.py` | 직선화(line-of-sight) · 0.1 m 간격 다시 찍기 · 경로 길이 · 남은 거리 | ❌ |
| `ares_planning/path_planner_node.py` | 위 로직을 ROS 2 노드로 감싼 것 (액션 + 토픽) | ✅ |
| `config/path_planner.yaml` | 파라미터 | |
| `maps/test_hospital.yaml` + `.pgm` | 테스트 지도 30 m × 15 m (`tools/sim_plan_follow.py`가 코드로 생성) | |
| `tools/sim_plan_follow.py` | 지도 → 계획 → Pure Pursuit 추종 시뮬레이션, 그림 저장 | ❌ |
| `ares_planning/plan_status.py` | plan_status 값, 시작점·목표 검사, follow_status 중계 규칙 | ❌ |
| `launch/web_nav_demo.launch.py` | 웹 데모: map_server + planner + follower + fake_go2 + rosbridge (레포 루트 README "웹 데모 실행") | ✅ |
| `test/` | pytest (좌표 변환, 지도, A\*, 경로 다듬기, 성능) | ❌ |

## 좌표 변환 (Critical Point)

```
  이미지 칸 (row, col)                           세상 좌표 (x, y) [m]
  row 0     ┌─────────────────────┐                   ▲ y
            │(0,0)  ← 지도 위쪽   │                   │
            │                     │                   │
  row H-1   │(H-1,0) ← 지도 아래쪽│                   └────▶ x
            └─────────────────────┘
            ▲ origin = 이미지 "왼쪽 아래" 칸의 왼쪽 아래 모서리 (map yaml 의 origin)

  world_to_cell(x, y):  col = floor((x - ox) / res)
                        row = H - 1 - floor((y - oy) / res)     ← y 축 뒤집기
  cell_to_world(r, c):  x = ox + (c + 0.5) · res
                        y = oy + (H - r - 0.5) · res            ← 칸의 "중심"
```

- 칸 배열은 **이미지 순서**(0번 행 = 맨 위)로 저장합니다.
- `nav_msgs/OccupancyGrid`의 `data`는 0번 행이 지도 **아래쪽**이라 순서가 반대예요. `GridMap.from_occupancy_grid`가 뒤집어서 넣습니다.
- origin yaw가 있으면 origin을 중심으로 회전한 지도로 봅니다 (map_server와 같은 규약).
- 칸 상태는 0 = 빈칸, 1 = 장애물, -1 = 모름입니다. 계획할 때 모름은 장애물로 취급합니다.
- 테스트(`test/test_grid_map.py`)가 확인하는 것:
  - 좌표 왕복 오차가 res/2 이하 (yaw 4가지)
  - 칸 → 좌표 → 칸 왕복이 정확히 같은 칸
  - 맨 아래 왼쪽 칸이 origin 근처, 맨 위 칸이 y 최대
  - 이미지 형식과 OccupancyGrid 형식으로 같은 지도를 만들면 결과가 같음

## 계획 순서

1. `GridMap.inflate(0.35)`: 벽에서 0.35 m 이내(칸 중심 거리) 칸을 막습니다. numpy로 원형 팽창하고, 원래 지도는 그대로 둡니다.
2. `astar.plan(grid, start, goal, downsample=2)`
   - 지도 2×2칸을 계획 칸 1개로 묶습니다 (0.1 m). 묶은 칸 안에 막힌 칸이 하나라도 있으면 막힌 것으로 봅니다.
   - 8방향 이동, 대각선 비용 √2, 휴리스틱은 octile 거리입니다.
   - 대각선은 양옆 두 칸이 모두 비어 있을 때만 갑니다.
   - 시작이나 목표가 막힌 칸이면 0.5 m 안의 가장 가까운 빈칸으로 옮깁니다. 그래도 없으면 `None`입니다.
   - 경로의 첫 점은 로봇 위치 그대로입니다.
3. `simplify`: 장애물을 지나지 않는 한 중간 점을 건너뜁니다.
4. `resample(step=0.1)`: 이웃 점 사이 직선 거리가 정확히 0.1 m가 되게 다시 찍습니다. 마지막 한 칸만 더 짧을 수 있습니다. `ares_control`이 이 간격을 기대합니다.

"가 보니 막혀 있음"은 `grid.add_obstacles([(x, y)], radius_m)`로 더한 뒤 다시 계획하면 됩니다. 원래 지도는 보존되고, `clear_obstacles()`로 되돌릴 수 있습니다.

## 토픽 · 액션 (네임스페이스 /robot1 기준)

| 방향 | 이름 | 타입 | 설명 |
|---|---|---|---|
| 구독 | `/map` | nav_msgs/OccupancyGrid | TRANSIENT_LOCAL. 로봇들이 같이 쓰므로 절대 이름. `map_yaml` 파라미터를 주면 파일에서 읽음 |
| 구독 | `/robot1/odom` | nav_msgs/Odometry | 현재 위치 (map = odom 좌표로 취급) |
| 구독 | `/robot1/goal_pose` | geometry_msgs/PoseStamped | 수동 목표 (RViz "2D Goal Pose", 관제 웹 "목표 지정"). `frame_id`는 `map` 또는 빈 값 |
| 구독 | `/robot1/follow_status` | std_msgs/String | ares_control 상태. ARRIVED · FAILED로 액션 결과를 정함 |
| 발행 | `/robot1/plan` | nav_msgs/Path | `frame_id: map`, 0.1 m 간격. 각 점의 방향은 다음 점 쪽, 마지막 점은 목표 방향. 빈 Path = 추종 중지 |
| 발행 | `/robot1/plan_status` | std_msgs/String | TRANSIENT_LOCAL. 아래 참고 |
| 액션 서버 | `/robot1/navigate` | nav2_msgs/action/NavigateToPose | 아래 참고 |

### plan_status

관제 웹이 보는 상태입니다. 이 노드만 발행합니다 (`ares_planning/plan_status.py`).

| 값 | 언제 |
|---|---|
| `PLANNING` | goal을 받아 계획을 시작할 때 |
| `NO_PATH` | 계획 실패. 지도·odom이 아직 없음, 시작점이나 목표가 **원래 지도에서** 벽·미지 칸·지도 밖, A\*가 길을 못 찾음, goal `frame_id`가 `map`이 아님. 이때 빈 `plan`을 보내 이전 경로 추종도 멈춥니다 |
| `FOLLOWING` | `follow_status`의 FOLLOWING · ROTATING |
| `ARRIVED` / `FAILED` | `follow_status`의 ARRIVED / FAILED (navigate 시간 초과도 FAILED) |

- 부풀린 영역(벽에서 0.35 m 이내)에 있는 시작점·목표는 예전처럼 0.5 m 안의 빈칸으로 옮겨서 계획합니다. 벽·미지 칸 **위**일 때만 NO_PATH입니다.
- 이유는 노드 로그에 남습니다. 예: `plan_status: NO_PATH (목표 (-12.50, 12.40) 가 미지 칸입니다)`

### navigate 액션

- 목표를 받으면 계획해서 `plan`을 발행합니다. 경로가 없으면 바로 abort합니다.
- 결과는 `follow_status`로 정합니다. 경로를 보낸 **뒤에** 받은 상태만 봅니다.
  - ARRIVED → succeed
  - FAILED → abort
  - `result_timeout`(기본 300 s) 안에 결과가 없으면 abort
- feedback에 남은 거리(`distance_remaining`, 로봇 위치를 경로에 투영한 지점부터 끝까지)와 현재 위치를 담습니다.
- 취소하면 빈 경로를 보내 추종을 멈춥니다.
- 새 목표(액션이나 `goal_pose`)가 오면 진행 중이던 목표는 "새 목표로 대체됨"으로 abort합니다.
- Jazzy의 Result `error_code`와 `error_msg`를 채웁니다.
- `nav2_msgs`가 설치되어 있지 않으면 액션 서버만 꺼지고 `goal_pose`는 동작합니다.

### 파라미터 (`config/path_planner.yaml`)

| 이름 | 기본값 | 설명 |
|---|---|---|
| `inflation_radius` | 0.35 | 벽에서 떨어질 거리 [m] |
| `downsample` | 2 | 지도 k×k칸 → 계획 칸 1개 |
| `resample_step` | 0.1 | plan 점 간격 [m] |
| `simplify` | true | 직선화 |
| `map_yaml` | "" | 비우면 `/map` 토픽. 파일 이름만 주면 설치된 `maps/`에서 찾음 |
| `map_topic` | /map | |
| `result_timeout` | 300.0 | 액션 결과 대기 [s], 0이면 무제한 |

## 실행

```bash
# ROS 없이 (맥북도 가능, 레포 루트에서)
pip3 install numpy pillow pyyaml matplotlib pytest      # 없을 때만
python3 -m pytest src/ares_planning/test
python3 src/ares_planning/tools/sim_plan_follow.py      # → src/ares_planning/sim_plan_follow.png
python3 src/ares_planning/tools/sim_plan_follow.py --map <지도.yaml> --start 0,0 --goal 5,2 --goal 8,-3

# ROS 2 (Ubuntu, Jazzy)
colcon build --symlink-install --packages-select ares_planning ares_control
source install/setup.bash
ros2 run ares_planning path_planner --ros-args -r __ns:=/robot1 \
  --params-file install/ares_planning/share/ares_planning/config/path_planner.yaml \
  -p map_yaml:=test_hospital.yaml          # /map 토픽을 쓸 때는 이 줄 빼기
```

## 측정한 계획 시간

측정 환경은 Apple M1 Pro, Python 3.12, numpy 1.26입니다. 5회(큰 지도는 3회) 중앙값이에요.

| 지도 | 경로 | downsample | A\* | 다듬기 + 0.1 m |
|---|---|---|---|---|
| test_hospital 600×300 (0.05 m) | 시작 (-13.5, 0) → 대기실 (10, 4.5), 약 25 m | 1 | 74 ms | 10 ms |
| 〃 | 〃 | **2** | **17 ms** | 8 ms |
| 병원 크기 합성 지도 1532×836 (0.05 m) | 왼쪽 위 방 → 오른쪽 아래 방 (대각선 끝에서 끝) | 1 | 1350 ms | 345 ms |
| 〃 | 〃 | **2** | **308 ms** | 93 ms |
| 〃 | 〃 | 3 | 129 ms | 34 ms |

- 지도 읽기와 부풀리기는 지도를 받을 때 한 번만 합니다 (1532×836에서 약 20 ms).
- 실제 Isaac 병원 지도로는 아직 재지 않았습니다. `--map`으로 돌리면 지점별 계획 시간이 출력됩니다.
- `test/test_planning.py::test_large_map_plans_within_2_seconds`가 2초 기준을 확인합니다.

## 시뮬레이션 결과 (`tools/sim_plan_follow.py`)

| # | 지점 | 계획 | 경로 길이 | 이동 시간 | 결과 | 도착 오차 | 벽 충돌 |
|---|---|---|---|---|---|---|---|
| 1 | 병실 C (-6, -5) | 2 ms | 10.3 m | 13.6 s | ARRIVED | 0.29 m | 0 |
| 2 | 대기실 (10, 4.5) | 21 ms | 24.6 m | 34.3 s | ARRIVED | 0.30 m | 0 |
| 3 | 복도 끝 (13.5, 0) | 3 ms | 6.3 m | 10.8 s | ARRIVED | 0.30 m | 0 |

도착 오차 약 0.3 m는 `ares_control`의 도착 판정 거리(`goal_tolerance` 0.3 m) 때문이에요.

## TODO
- [ ] 실제 Isaac 병원 지도(1532×836)로 `--map` 시뮬레이션과 계획 시간 측정
- [ ] mission_fsm과 navigate 액션 연동 확인 (팀원5)
- [ ] 막힘(FAILED) 시 `add_obstacles` 후 다시 계획하는 흐름 (관제와 협의)
- [ ] 2호기는 1호기 trail을 재사용할지, 같은 노드로 계획할지 결정
