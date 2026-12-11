# ares_control

Go2 **경로 추종(Pure Pursuit)**과 **보행 브리지용 속도 명령 처리**. 담당: 팀원2

```
경로 계획(팀원3) ──/robotN/plan──▶ path_follower ──/robotN/cmd_vel──▶ go2_bridge(Isaac) ──▶ RL 정책 ──▶ 다리
                                       ▲                                  │
                                       └──────────/robotN/odom────────────┘
```

## 파일 구조

| 파일 | 역할 | ROS 필요 |
|---|---|---|
| `ares_control/pure_pursuit.py` | 경로 + 현재 위치 → 속도 (vx, wz). 추종 핵심 로직 | ❌ |
| `ares_control/command_filter.py` | cmd_vel 제한 · 부드럽게 · 끊기면 정지. go2_bridge 안에서 사용 | ❌ |
| `ares_control/path_follower_node.py` | 위 로직을 ROS 2 노드로 감싼 것 | ✅ |
| `ares_control/fake_go2.py` | 가짜 Go2 운동 모델 (명령 지연 tau 0.3 s unicycle, `sim_follow.py`와 같은 모델) | ❌ |
| `ares_control/fake_go2_node.py` | 가짜 Go2 노드: cmd_vel → odom + TF (Isaac 없이 웹 데모용) | ✅ |
| `config/path_follower.yaml` | 추종 파라미터 | |
| `tools/sim_follow.py` | Isaac 없이 추종을 시뮬레이션하고 그림 저장 | ❌ |
| `test/test_core.py` | 단위 테스트 | ❌ |
| `test/test_fake_go2.py` | 가짜 Go2 단위 테스트 (지연, 정지 타임아웃, Pure Pursuit 로 도착) | ❌ |

## 실행

```bash
# Isaac 없이 로직 확인 (집에서도 가능)
python3 tools/sim_follow.py        # → sim_follow.png
python3 -m pytest test

# ROS 2 노드 (ares 레포 src/ 안에 둔 뒤)
colcon build --symlink-install --packages-select ares_control
source install/setup.bash
ros2 run ares_control path_follower --ros-args -r __ns:=/robot1 \
  --params-file install/ares_control/share/ares_control/config/path_follower.yaml
```

## 토픽 (네임스페이스 /robot1 기준)

| 방향 | 토픽 | 타입 |
|---|---|---|
| 구독 | `/robot1/plan` | nav_msgs/Path (지도 좌표) |
| 구독 | `/robot1/odom` | nav_msgs/Odometry |
| 발행 | `/robot1/cmd_vel` | geometry_msgs/Twist (20 Hz) |
| 발행 | `/robot1/trail` | nav_msgs/Path (지나온 길, 1 Hz) |
| 발행 | `/robot1/follow_status` | std_msgs/String: IDLE · FOLLOWING · ROTATING · ARRIVED · FAILED |

- 새 경로를 받으면 바로 `FOLLOWING`(빈 경로면 `IDLE` + 정지 명령)을 한 번 냅니다.
  `ares_planning`이 이 값을 보고 이전 경로의 늦게 온 `ARRIVED`를 걸러 `/robot1/plan_status`로 중계합니다.

## 가짜 Go2 (`fake_go2`)

Isaac이나 실제 로봇 없이 경로 추종을 돌려 보는 노드입니다. 실제 Go2 브리지로 바꿀 때는 이 노드만 빼면 됩니다.

| 방향 | 토픽 | 내용 |
|---|---|---|
| 구독 | `/robot1/cmd_vel` | geometry_msgs/Twist (linear.x, linear.y, angular.z 사용) |
| 발행 | `/robot1/odom` | nav_msgs/Odometry, `odom` → `base_link`, 50 Hz |
| 발행 | `/tf` | `odom` → `base_link` (`map` → `odom`은 launch의 static TF) |

| 파라미터 | 기본값 | 설명 |
|---|---|---|
| `start_x`, `start_y`, `start_yaw` | -4.8, 4.0, 0.0 | 시작 자세 (병원 지도 중앙 복도) |
| `tau` | 0.3 | 명령 속도를 따라가는 시간 상수 [s] |
| `cmd_timeout` | 0.5 | 이 시간 넘게 cmd_vel이 없으면 명령을 0으로 보고 멈춤 [s] |
| `rate` | 50.0 | 적분·발행 주기 [Hz] |
| `odom_frame`, `base_frame`, `publish_tf` | odom, base_link, true | |

```bash
ros2 run ares_control fake_go2 --ros-args -r __ns:=/robot1 -p start_x:=-4.8 -p start_y:=4.0
```

## go2_bridge에서 command_filter 쓰는 법 (Isaac 스크립트 안)

```python
from ares_control.command_filter import CommandFilter
filt = CommandFilter()

def on_cmd_vel(msg):                       # rclpy 구독 콜백
    filt.on_cmd_vel(sim_time(), msg.linear.x, msg.linear.y, msg.angular.z)

# 정책 스텝마다
command = filt.step(sim_time(), policy_dt)  # [vx, vy, wz]
# → 기존 스크립트에서 속도 명령을 넣던 자리를 이 값으로 교체
```

## TODO
- [ ] 정책 `env.yaml`의 commands 범위를 `CommandLimits`에 반영
- [ ] 기존 Go2 스크립트에서 속도 명령 칸 위치 확인 후 go2_bridge 작성
- [ ] 도착 결과를 `/robot1/navigate` 액션 Result로 연결 (팀원3 · 5와 협의)
- [ ] APF 잔해 회피 추가
