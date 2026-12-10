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
| `config/path_follower.yaml` | 추종 파라미터 | |
| `tools/sim_follow.py` | Isaac 없이 추종을 시뮬레이션하고 그림 저장 | ❌ |
| `test/test_core.py` | 단위 테스트 | ❌ |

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
