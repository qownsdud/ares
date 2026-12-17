# version1: 실제 주행 기능의 Nav2 전환

> version2 참고: 이 문서는 Nav2 전환 패치를 만들 때 (version1 기본값, ROS_DOMAIN_ID 77) 기준이다. version2 의 기본값과 실행 방법은 [RUN_INT4.md](../RUN_INT4.md) 를 본다.

기준: `qownsdud/ares`, commit `0c9571e0d5b76458c7e8dd5b92b4c7a4b4f0ea68`.
대상 환경: 기존 RUN_INT4.md의 ROS2 Jazzy / Ubuntu 24.04 / Python 3.12 / Isaac Sim 5.1.

**이 문서는 구현된 패치의 설계·적용·검증 한계를 설명한다. 실환경 주행 검증 완료 보고서가 아니다.**
이전 `version1-cleanup.patch` 위에 덧붙이지 않는다. 변경 없는 원본 기준의 독립 패치다.

## 1. 유지하는 것과 실제로 교체한 것

출동 → 정찰 탐색 → 사람 후보 → 지원/취소 → 보급 이동 → 탐색 재개 → 기지 복귀라는
관제 흐름과 센티널 목표(-50/-51), 기존 메시지·액션 정의를 유지한다. URDF, assets,
scenes, policies, 모델 가중치, 지도, 웹, `src/`, `sim_2robots.py`는 패치에서 변경하지 않는다.

| 역할 | 통합 실행 경로의 변경 |
|---|---|
| 탐색 경로 계산 | 자체 A* 대신 `/robot1/compute_path_to_pose`, 기존 NavFn A* 설정 사용 |
| 경로 평활화 | 자체 평균화 대신 `/robot1/smooth_path`, SimpleSmoother, 충돌 검사 요청 |
| 경로 추종/회피 | 기존 Python 로컬 제어기 대신 `/robot1/follow_path`, DWBLocalPlanner |
| 주행 장애물 팽창 | 자체 팽창 배열 대신 실제 Nav2 global costmap의 InflationLayer 결과 사용 |
| 정체 확인 | Nav2 PoseProgressChecker, 거리/회전각 진행 기준 |
| 일반 탈출 복구 | 직접 속도를 강제하는 `unstick()` 제거; Nav2 BackUp → Wait → 재계획 |
| 막다른 곳 카메라 확인 | 기존 LEFT/RIGHT 탐색 상태를 Nav2 Spin 액션으로 실행 |
| 탐색 경계 | 환경변수 INT4_BOUNDS 유지, Nav2 KeepoutFilter에 마스크 전달 |
| 깊이 센서 | 원래 높이 기준을 가진 점군 어댑터 → Nav2 ObstacleLayer 표시/제거 입력 |

목표 후보를 고르는 탐색 정책은 Nav2 표준 기능이 아니므로 유지한다. 지도 격자에서 frontier를
찾는 연산, 카메라 방문기록, 벽 쪽 후보에 대한 점수, 순찰점 선정은 여전히 프로젝트 코드다.
`fit()` 목표 보정, `aside()` 비켜서기, 사람 후보 판단·전달도 유지한다.
이는 모든 수치나 프로젝트 로직을 Nav2로 바꾼다는 뜻이 아니다.

원본 `isaacsim/scripts/go2_global_planner.py`, `go2_local_controller.py` 등은 독립 시험 실행과
기존 import 호환을 위해 삭제하지 않았다. 통합 실행에서는 새 mixin이 `_plan_to`,
`_build_cropped_cost_layers`, `_publish_path`를 덮어써 자체 A*/주행용 팽창/평균화가 실행되지 않는다.
기존 로컬 제어기 프로세스도 더 이상 띄우지 않는다. 소스 트리 전체의 중복이 모두 제거된 것은 아니다.

## 2. 실행 구조

```text
기존 관제 /robot1/navigate
 └─ mission_bridge (정지/취소/이동 소유권 조정)
     ├─ 탐색 센티널: epoch가 있는 탐색 gate 활성화
     │   └─ 기존 frontier + 카메라 순찰 정책
     │       └─ Nav2 ComputePathToPose → SmoothPath
     │           └─ /explorer_path
     │               └─ nav2_path_follower
     │                   ├─ FollowPath → DWB
     │                   └─ BackUp / Wait / Spin
     └─ 일반 목표: 기존 /robot1/nav2_navigate → NavigateToPose BT

Nav2 controller/behavior → /robot1/cmd_vel_nav
 └─ mission_bridge 출력 gate → /robot1/cmd_vel → 기존 Isaac/보행 정책

robot2: 기존 NavFn + RPP 구성 유지, 관제 액션 전달의 취소 bookkeeping만 보강
```

탐색 정책은 경로 존재 여부를 반복 질의한다. 이를 별도 NavigateToPose BT와 동시에 실행하면
같은 planner action server의 목표를 서로 선점할 수 있으므로 탐색 중에는
ComputePathToPose + SmoothPath + FollowPath로 분리했다. 기지 복귀/비켜서기 NavigateToPose는
탐색 작업의 종료 확인 후에만 허용한다.

FollowPath의 경로 갱신은 매번 취소/새 실행이 아니라 동일 progress checker를 사용하는 선점이다.
따라서 재계획 주기마다 정체 검사 시간을 초기화하는 구조를 피했다. 새 요청뿐 아니라 선점된
이전 요청도 모두 추적하여 모드 전환 시 남은 목표를 확인한다.

## 3. 수정 구조

```text
integration/
 ├─ run.py                         수정: 프로세스 구성/셸 인용/중요 프로세스 fail-stop
 ├─ t1_nodes.py                    수정: 기존 정책 + Nav2Planning 연결
 ├─ mission_bridge.py              수정: blind unstick 제거, 명령 gate/취소 장벽
 ├─ nav.launch.py                  수정: robot1 overlay, smoother, 경로 토픽 정리
 ├─ int4_common.py                 추가: 범위/QoS 공통 설정
 ├─ nav2_config.py                 추가: robot1만 안전하게 설정 병합
 ├─ nav2_runtime.py                추가: 액션 요청/취소/늦은 응답 추적
 ├─ nav2_geometry.py               추가: 깊이·좌표·마스크 순수 계산
 ├─ nav2_inputs.py                 추가: 점군/Keepout/센서 준비 상태
 ├─ nav2_planning.py               추가: Nav2 계획·평활화 어댑터
 ├─ nav2_path_follower.py          추가: 추종·복구 액션 어댑터 (Twist 직접 발행 안 함)
 ├─ check_nav2_runtime.py           추가: 읽기 전용 의존성 사전 검사
 └─ config/
     ├─ nav2_int4.yaml             변경 없음
     ├─ nav_bt.xml                 변경 없음
     ├─ nav2_robot1.yaml           추가: DWB/깊이/Keepout/smoother overlay
     └─ nav2_migration.yaml        추가: 어댑터 파라미터

tests/nav2_migration/              추가: 순수 계산/모의 노드/정책 보존/설정 테스트
docs/VERSION1_NAV2_MIGRATION.md    추가
```

## 4. 취소·일시정지·실패 처리

- 관제 → 탐색 작업자 사이에 session UUID + epoch를 사용한다. 이전 실행의 늦은 상태는 무시한다.
- 탐색 중단 시 compute/smooth/follow/behavior 요청을 취소한다. 아직 승인 응답이 없는 요청도
  기록하며 나중에 승인되면 취소한다. 취소 서비스 응답만으로 완료라고 처리하지 않고 목표의
  terminal result까지 기다린다.
- 양쪽 탐색 작업자의 현재 epoch에 대한 idle 응답을 받은 뒤 일반 Nav2 이동을 시작한다.
- 센서 준비 상태/작업자 heartbeat/명령 갱신이 끊기면 robot1 출력 gate가 0 속도를 발행한다.
- 중요한 프로세스가 죽으면 `run.py`는 전체 스택을 종료한다. 기존처럼 탐색 액션 클라이언트만
  재시작하면 서버에 이전 목표가 남을 수 있기 때문이다. 이는 원본과 달라진 운영 동작이다.
- 로그의 `up`은 프로세스 생성 표시일 뿐 Nav2 lifecycle 활성화 완료 표시가 아니다.
- 장애 발생 후에는 로그를 확인하고 전체 실행을 다시 시작한다. 자동 복구/하드웨어 비상정지
  시스템으로 검증된 코드는 아니며 실제 로봇에 바로 적용하지 않는다.

## 5. 센서·파라미터에서 달라지는 점

실제 원본 로컬 제어기의 장애물 높이 조건은 주석의 0.24m가 아니라 코드의 **0.14–1.50m**였다.
패치는 실제 계산 조건을 사용하며 깊이 범위 0.22–2.8m, 전방 제한 2.6m, 몸체 pitch 조건을 유지한다.
취득 시각의 TF를 사용하고 optical frame과 원래 stamp를 보존한다. TF가 없을 때 최신 TF로
임의 대체하지 않는다. 장애물 marking과 모든 유효 깊이점의 clearing을 분리해 잔상을 줄인다.

주요 튜닝값은 다음과 같다. 원본 주행과 동일한 속도·경로·시간을 보장하는 값이 아니라
시뮬레이션에서 검토할 초기값이다.

| 항목 | 초기값/위치 |
|---|---|
| 최대 전진 속도 | 기존 CLI `--max-vx`, 기본 1.0m/s, 범위 (0,1.5] |
| 횡방향 속도 | DWB ±0.25m/s, `nav2_robot1.yaml` |
| 진척 검사 | 0.25m 또는 0.6rad, 10초 |
| 탐색 후진 복구 | 0.30m, 0.15m/s, 5초 제한; 대기 0.5초 |
| 카메라 확인 | LEFT/RIGHT 각각 ±0.60rad 요청, 1.1초 제한 |
| 낮은 잔해 감속 | 깊이 0.07–0.14m 관측 시 Nav2 SpeedLimit 0.35m/s |
| 탐색 경계 여유 | 0.45m; 목표 후보가 아닌 주행 경로에도 Keepout 적용 |
| 센서 준비 제한 | 1초; body pitch/TF 누락이 지속되면 정지 |
| 비용지도 제한 | 3초; Keepout이 반영된 실제 비용지도 수신 전 계획 보류 |

Spin이 기존 2.2초 확인 구간에서 각도를 전부 달성하는지는 실제 로봇 모델에서 확인해야 한다.
안전 경계 0.45m가 기존 통과 경로를 막을 수 있으며, DWB 회피·미지영역 처리·Nav2 비용지도의
차이로 탐색 순서나 도달 가능성도 달라질 수 있다. 기존의 강제 대각선 탈출과는 동작이 다르다.
`--stuck`은 CLI 호환상 남아 있지만 직접 탈출에는 쓰지 않으며 경고한다. 정체 기준은 Nav2 설정에서 변경한다.

## 6. 설치 후 검사

원래 RUN_INT4.md의 빌드/YOLO 준비 절차는 유지한다. 새 파일은 저장소에서 직접 실행하는
Python 코드이므로 새 ROS 패키지를 만들지는 않았다. 필요한 Nav2 플러그인/메시지 의존성은
`check_nav2_runtime.py`가 읽기 전용으로 검사한다.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
python3 integration/check_nav2_runtime.py
python3 -m pytest -q -ra tests/nav2_migration
python3 integration/run.py --log /tmp/ares-nav2-inspect --print-commands
```

사전 검사는 설치 XML 선언·메시지 필드까지 확인할 뿐 C++ 플러그인 로드 성공이나 DDS/TF 연결을
검증하지 않는다. 실제 ROS 환경이 없으면 해당 테스트는 skipped로 표시한다.

## 7. Isaac 시뮬레이션 확인 순서 (아직 미실행)

기존 프로젝트의 YOLO 환경/웹 빌드를 준비한 후, 실제 로봇이 아닌 Isaac에서 먼저 실행한다.
초기 검토는 낮춘 최대 속도로 실행한다.

```bash
export ROS_DOMAIN_ID=77
python3 integration/run.py --log ~/ares_logs/nav2_migration/run1 --stack full \
  --max-vx 0.6 \
  --sim "--headless --lidar2 ray --people=0.0,0.8,90;5.5,3.2,180;-4.0,-0.5,90"
```

별도 터미널에서 ROS와 workspace를 source하고 같은 domain을 사용한다.

```bash
ros2 lifecycle get /robot1/planner_server
ros2 lifecycle get /robot1/smoother_server
ros2 lifecycle get /robot1/controller_server
ros2 param get /robot1/controller_server FollowPath.plugin
ros2 action list -t
ros2 topic echo /robot1/nav2_inputs_ready --once
ros2 topic echo /robot1/explore_follower_status --once
ros2 topic echo /robot1/explore_planner_status --once
```

합격 기준: controller의 플러그인이 DWB이며 depth readiness가 true이고, global/local costmap에
깊이 장애물과 탐색 경계가 표시되어야 한다. 시작/취소/재개/복귀 시 액션이 겹치지 않아야 한다.
전체 사람 발견→지원/취소→보급→탐색재개→복귀 시나리오를 반복 확인한다. 센서 입력 중단과
관제 취소 시 robot1이 정지하는지, 중요 프로세스 종료 시 전체 스택이 정지하는지 확인한다.
회피·후진·카메라 확인과 좁은 문 통과 결과는 원본 trace/영상과 비교한다.
`fit`, `aside` 등 원본 정책의 도달 가능성도 Nav2의 실제 비용지도와 맞는지 확인한다.

검사 중 정지한다면 `inputs.log`, `planner.log`, `controller.log`, `bridge.log`, `nav.log`에서
TF, sensor timeout, Keepout, lifecycle, action cancellation fault를 확인한다. 정지 gate를
제거하여 억지로 움직이는 방식으로 해결하지 않는다.

## 8. 검증 범위 및 한계

개발 환경은 Python 3.13.5였으며 ROS2 Jazzy/Python3.12, Isaac, GPU가 없었다. ROS 액션 API는
공식 Jazzy 메시지 정의와 대조했고, 테스트에서는 Future/goal handle/ROS 노드를 모의 구현했다.
단위/모의 테스트 통과는 실제 노드·플러그인·DDＳ 주행 통과를 의미하지 않는다.

검증에는 깊이 endian/stride/좌표변환, Keepout, 액션 늦은 승인·취소·선점·서버 소실,
경로·상태 stamp/epoch 결합, 탐색→복귀 장벽, 센티널 -50/-51 흐름, bridge 명령 gate,
robot2 설정 보존, 기존 순찰·사람 판단 함수 AST 비교, 실행 명령과 문법 검사가 포함된다.
정확한 실행 횟수와 결과는 배포 ZIP의 VALIDATION.md/pytest.txt를 참조한다.

전체 저장소를 여기서 빌드하지 않았다. 변경하는 원본 4개와 의존 설정 파일은 Git blob 해시를
확인했고, 그 파일 집합을 사용해 패치 적용/역적용을 검사했다. 대형 플래너 클래스는 변경하지
않고 공개된 상속 인터페이스를 사용한다. 사용자의 완전한 원본 체크아웃에서 별도 검증이 필요하다.

## 9. 공식 API 근거 (Jazzy)

- https://api.nav2.org/actions/jazzy/computepathtopose.html
- https://api.nav2.org/actions/jazzy/smoothpath.html
- https://api.nav2.org/actions/jazzy/followpath.html
- https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_msgs/action/SmoothPath.action
- https://api.nav2.org/nav2-jazzy/html/controller__server_8cpp_source.html
- https://api.nav2.org/nav2-jazzy/html/back__up_8cpp_source.html
- https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/controller_plugins/dwb_controller/
- https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/costmap_2d/costmap_filters/keepout_filter/
