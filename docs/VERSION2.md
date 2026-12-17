# ARES version2

팀원 Nav2 전환 패치와 불 에셋 · 맵 위에 main 의 기능을 기능별 커밋으로 얹은 브랜치입니다.
옵션 없이 `python3 integration/run.py` 만 실행하면 아래 기본값으로 돕니다.

| 항목 | 기본값 | 바꾸는 옵션 |
|---|---|---|
| 정찰로봇 탐색 걷기 | Nav2 적용 전 방식 (`--drive dwa`): SCOPE 원본 A* 길 + DWA 컨트롤러, 끼면 관제 다리가 몸 빼기 (main 135d138 그대로) | `--drive nav2` (FollowPath · Spin, DWB) |
| 그 밖의 이동 | Nav2: 정찰로봇 기지 복귀 · 비켜서기 (DWB), 보급로봇 (RPP) | - |
| 화면 | Isaac Sim 창 (정찰로봇을 따라감) + RViz (`integration/config/version2.rviz`) + 웹 브라우저 | `--headless` (셋 다 끔), `--sim "--view robot2\|both\|split\|auto"` |
| 탐색 목표 | SCOPE | `--explorer legacy` |
| 위치 추정 | SLAM on (`/map_fused`) | `--slam off` / `shadow` |
| 구역 | 병원 전체 | `--area part` |
| 시간 제한 | 없음 (0) | `--time-limit 3600` 등 |
| 맵 | 불 맵 (`isaacsim/scenes/hospital_fire_disaster.usd`) | - |
| 사람 찾기 | YOLO recall 가중치, imgsz 640 | `--yolo base`, `--imgsz 416` |
| 기록 폴더 | `~/ares_logs/version2_<날짜_시각>` | `--log <폴더>` |
| ROS_DOMAIN_ID | 102 | 환경변수 `ROS_DOMAIN_ID` |

실행 방법과 토픽 · TF 표는 저장소 루트의 `RUN_INT4.md` 1~4장에 있습니다.

## 1. 커밋 구성 (`0c9571e..version2`)

| 커밋 | 내용 |
|---|---|
| `[nav2]` | 팀원 Nav2 전환 패치 원본 |
| `[map]` | 불 에셋 추가 · 맵 수정 (필요 없는 NVIDIA 에셋은 뺌) |
| `[fix]` ×2 | 기울어진 로봇이 깊이 입력 끊김으로 영원히 서는 문제 / 탐색 신호 좌표 판정을 x < -40 그리고 y < -40 으로 |
| `[area]` | `--area full`: 병원 전체 구역, 큰 지도 매퍼, 웹용 지도 줄이기 |
| `[slam]` | `--slam on`: slam_toolbox + `/map_fused` |
| `[scope]` | SCOPE 탐색기: 목표만 SCOPE, 길 · 이동은 Nav2 |
| `[mission]` | 기지 복귀를 포기하지 않음 (BackUp → Spin → 지나온 자리로 되돌아가기 → Wait, `home_retry.csv`) |
| `[web]` | 웹 화면 (frontend) 과 관제 (src/ares_mission): main 것 |
| `[yolo]` | `--yolo recall|base`, `--imgsz` |
| `[people]` | `--people` 에 누운 자세 (side, prone) |
| `[run]` | 시간 제한 0 = 제한 없음 |
| `[tools]` / `[bridge]` / `[docs]` | 기록 · 분석 도구, Isaac Go2 ROS 2 브리지, 문서: main 것 |
| `[mission]` | 복귀를 멈춘 이유를 관제 · 웹에 보이게 |
| `[defaults]` | 위 기본값 |

넣지 않은 것 (`--drive nav2` 일 때): main 의 scan_repeat (SCOPE 는 `turn_timeout` 으로 멈추지 않음), main 의 unstick (Nav2 behavior 로 대신함).
`--drive dwa` (기본) 는 main 135d138 의 `t1_nodes.py` · `scope_explorer.py` 를 `integration/dwa_nodes.py` · `integration/scope_explorer_dwa.py` 로 그대로 옮겨 쓰고, unstick 은 `mission_bridge.py --explore-drive dwa` 에 되살렸다.
이번에 바꾸지 않은 것: DWB 파라미터 (theta_scale, PreferForward), 카메라 구성.

## 2. 설치 (다른 PC 에서)

이 PC 에서 확인한 버전입니다. 저장소 밖에 있어야 하는 것은 3장에 모았습니다.

1. Ubuntu 24.04, ROS 2 Jazzy (apt)
   - `ros-jazzy-navigation2` 1.3.14, `ros-jazzy-nav2-bringup` 1.3.14, `ros-jazzy-slam-toolbox` 2.8.5, `ros-jazzy-rosbridge-server` 2.7.1
   - `python3-numpy` (1.26.4), `python3-scipy` (1.11.4)
2. Isaac Sim 5.1 을 `~/isaacsim` 에 (다른 곳이면 `ISAACSIM_DIR`)
3. 작업공간 빌드 (저장소 루트에서):
   ```bash
   source /opt/ros/jazzy/setup.bash
   colcon build --symlink-install
   python3 integration/check_nav2_runtime.py      # 0 failed 여야 함 (읽기만 하는 점검)
   ```
4. SCOPE 용 라이브러리 (`~/scope_pylibs`, 다른 곳이면 `SCOPE_PYLIBS`):
   ```bash
   python3 -m pip install --target ~/scope_pylibs --no-deps -r integration/requirements-scope.txt
   ```
   scikit-image 0.25.2, lazy-loader 0.6. numpy · scipy 는 1 의 apt 것을 씁니다.
5. YOLO 가상환경 (`~/yolo_venv`, 다른 곳이면 `YOLO_PY`):
   ```bash
   python3 -m venv ~/yolo_venv
   ~/yolo_venv/bin/pip install -r integration/requirements-yolo.txt
   ```
   ultralytics 8.4.234, torch 2.15.0+cpu, torchvision 0.29.2+cpu, numpy 1.26.4, opencv-python 4.11.0.86.
6. 웹 화면:
   ```bash
   cd frontend && npm ci      # node 18.18 이상 또는 20 이상 (이 PC: node 24.24, npm 11.21)
   ```
7. YOLO recall 가중치: `~/ares_models/go2_person_yolo11n_recall.pt`. 없으면 `run.py` 가 `origin/test1` 에서 꺼내 둡니다 (git 원격에 test1 이 있어야 함). `YOLO_WEIGHTS` 로 다른 파일을 줄 수 있습니다.

## 3. 저장소 밖에 의존하는 것

| 무엇 | 기본 위치 | 바꾸는 법 |
|---|---|---|
| Isaac Sim 5.1 | `~/isaacsim` | `ISAACSIM_DIR` |
| YOLO 파이썬 | `~/yolo_venv/bin/python` | `YOLO_PY` |
| YOLO recall 가중치 | `~/ares_models/go2_person_yolo11n_recall.pt` | `YOLO_WEIGHTS` (없으면 `origin/test1` 에서 꺼냄) |
| SCOPE 라이브러리 | `~/scope_pylibs` | `SCOPE_PYLIBS` |
| 웹 라이브러리 | `frontend/node_modules` | `npm ci` |
| ROS 2 패키지 | `/opt/ros/jazzy` | - |
| 빌드 결과 | 저장소의 `install/` | `colcon build` |
| **NVIDIA 자산 서버 (인터넷)** | `omniverse-content-production.s3-us-west-2.amazonaws.com` | - |

걷는 정책과 기본 `yolo11n.pt` 는 저장소 안에 있습니다.

### NVIDIA 자산 서버 (인터넷 필요)

Isaac 은 병원 장면의 참조 · 재질 · 텍스처, Go2 로봇 (`Isaac/Robots/Unitree/Go2/go2.usd`), 사람 (`Isaac/People/Characters/...`) 을 NVIDIA 자산 서버에서 https 로 받습니다.
- 인터넷이 없으면 장면이 비거나 로봇 · 사람이 나오지 않습니다.
- 처음 받을 때는 몇 분 걸립니다. 그다음부터는 캐시를 씁니다.
- **데모 전에 같은 PC 에서 미리 한 번 켜 두세요** (`python3 integration/run.py` → `[READY] 로봇 2대 준비` 가 나올 때까지). 데모 때 네트워크가 느려도 캐시로 뜹니다.

## 4. 검증 (2026-12-15)

- 테스트: `tests/nav2_migration` 166 통과 (12/15 저녁 `--drive` · 화면 기본값 뒤 185) (ROS 켬), `ares_mission` + `ares_planning` 152 통과, `ui_web` vitest 81 통과 · `npm run build` 성공
- `check_nav2_runtime.py`: 0 failed
- 시뮬 1회: 기본값 + `--time-limit 3600`, 사람 5명 (main `scope/full_slam_1` 과 같은 배치). 기록: `~/ares_logs/version2_20261215_121239/` (`analysis.txt`, `NOTE.txt`, `shots/`)

| | version2 (Nav2) | main `full_slam_1` (DWA) |
|---|---|---|
| 끝 | COMPLETED, sim 1418 s (정찰로봇 기지 도착) | 773 s 에 책상에 걸림, 복귀 실패 |
| 카메라로 본 곳 (SCOPE 기준) | 276 / 404 m² (68%) | 531 / 601 m² (88%) |
| 찾은 사람 / 관제 후보 오탐 | 3 / 5, 2 | 2 / 5, 3 |
| 탐색 평균 속도 · 정지 | 끼이기 전 0.28 m/s, 21% (전체 0.09 m/s, 23%) | 0.37 m/s, 4% |
| robot2 | 끼임 0, 물자 전달 3번 | - |
| RTF | 평균 0.79, 1초 구간 최저 0.60, /clock 최대 간격 0.23 s | 평균 0.78, 최저 0.65 |
| 노드 오류 · fail-stop | 노드 죽음 없음, fail-stop 없음 | - |

### 4-1. 탐색 걷기를 Nav2 적용 전 방식 (`--drive dwa`) 으로 되돌림 (2026-12-15 저녁)
Nav2 로 탐색할 때 정찰로봇이 앞이 비어도 자주 섰다. 원인: SCOPE 가 도착 뒤 방향을 맞추라고 하면 `nav2_path_follower.py` (`run_scan`) 가
0.6 rad Spin 을 상태마다 한 번만 보낸다. 덜 돌았으면 SCOPE `turn_timeout` 5초 + `look_time` 1초 동안 그냥 선다.
같은 기본 사람 배치, 창 모드, 임무 시작 뒤 sim 116초, 정지 = 명령 속도 0 이 1초 넘게:

| | `--drive nav2` | `--drive dwa` |
|---|---|---|
| 걸은 거리 | 14 m (0.12 m/s) | 70 m (0.60 m/s) |
| 정지 (후보 확인 정지 빼고) | 47 s (40%) | 1 s (1%) |
| 기록 | `~/ares_logs/version2_20261215_172716_gui` | `~/ares_logs/version2_20261215_174913_dwa` |

그래서 기본값을 `--drive dwa` 로 바꿨다. 기지 복귀 · 비켜서기 · 보급로봇은 그대로 Nav2 다. `--drive nav2` 로 고치려면 `run_scan` 이 SCOPE 의 남은 각도만큼 돌게 해야 한다.

## 5. 남은 문제 (우선순위 순)

1. **탐색 중 끼임: 계단 난간에서 약 910 s.**
   - 정찰로봇이 sim 405 s 부터 1314 s 까지 (-43.8, 4.5) 계단 난간에 걸려 서 있었습니다.
   - 그동안 Nav2 follower 는 "Failed to make progress" → BackUp 만 되풀이했습니다 (robot1 BackUp 66, Spin 14, Wait 12, Failed to make progress 59).
   - 기지 복귀에는 단계적 탈출 (BackUp → Spin → 지나온 자리로 되돌아가기) 이 있어서, 복귀 때는 BackUp 거부 (코드 711) → Spin 거부 (703) → BackUp 거부 → 되돌아가기 1.0 m 성공으로 빠져나왔습니다 (`home_retry.csv`).
   - **탐색 중에는 이 단계적 탈출이 없습니다.**
2. **explore_done 이 "다 버려서" 나왔습니다.**
   - 로봇이 끼어 있는 동안 SCOPE 가 목표 47개를 차례로 '막힘 요청' (블랙리스트) 으로 버렸고, 남은 목표가 없어져 sim 1157 s 에 explore_done 이 나왔습니다.
   - 마지막 '도착' 은 sim 379 s 입니다. 끝날 때 카메라로 못 본 곳이 128 / 404 m² 였고, 병원 동쪽 사람 2명 ((14.5, 33.0), (23.5, 20.2)) 은 못 찾았습니다.
3. **속도.**
   - 끼이기 전 0.28 m/s, 정지 약 21% 입니다 (어제 Nav2 0.18 m/s · 22%, main DWA 0.37 m/s · 4%).
   - DWB 조정 (진행 2) 이 필요합니다.
4. **불이 센서에 안 잡힘 → keepout 후보.**
   - 불 (NVIDIA Flow) 은 물리 물체가 아니라서 라이다 · 깊이에 잡히지 않습니다. costmap 에 찍힌 것은 불 밑의 잔해입니다 (물리로 만든 정답 지도로 확인).
   - 복도 불 4곳은 밑에 낮은 잔해 (0.05 ~ 0.15 m) 만 있어 로봇이 그 위로 걸어갑니다. robot1 이 복도 불 중심에서 0.18 m 까지 들어갔습니다 (sim 123 ~ 129 s).
   - 불 위치는 `isaacsim/config/hospital_fire_config.json` 에 있으므로 keepout 마스크 후보입니다.
5. **그 밖에:**
   - '비켜서기 완료' 오기록: sim 681 s 에 정찰로봇이 움직이지 못했는데 완료로 기록됐습니다.
   - YOLO 확정 단계 오탐 9 / 12. 관제 후보로 올라간 오탐은 2건이고, 불 근처의 1건은 불빛 받은 의자 등받이입니다.
   - smoother "Smoothed path leads to a collision" 경고 203건.

### 참고: 난간이 왜 못 막았는지 (기록만, 고치지 않음)

- **센서 높이와 필터:**
  - 라이다 (ray, 720줄) 는 몸 기준 0.47 m 높이의 한 평면만 봅니다.
  - 깊이 장애물은 `nav2_migration.yaml` 의 `min_obstacle_height: 0.14` ~ `max_obstacle_height: 1.50` 만 냅니다.
- **costmap 이 본 것:**
  - 난간 대부분 (x ≥ -43.9) 은 로봇이 다가가기 전부터 지역 · 전역 costmap 에 lethal 로 찍혀 있었습니다 (sim 367 s 전역, 372 s 지역).
  - 끼인 뒤에도 라이다는 왼쪽 0.39 m 에서 난간을 봤습니다.
- **로봇이 걸린 곳은 난간 서쪽 끝입니다** (x -44.1 ~ -43.9).
  - 정답 지도에서는 이 부분이 0.05 ~ 0.15 m 높이의 '낮은 것' 으로만 나옵니다. 그래서 라이다 평면 (0.47 m) 과 깊이 필터 하한 (0.14 m) 아래라 costmap 에 찍히지 않은 것으로 봅니다 (추정).
  - 로봇은 sim 380 ~ 387 s 에 SCOPE 목표 #069 로 가면서 옆걸음 (`cmd_vy` 0.25) 으로 이 끝을 돌다가 다리가 걸렸습니다.
  - 그 뒤로는 몸 중심이 lethal 칸 안에 있어서, BackUp 이 거부되고 (711) DWB 는 유효 궤적을 못 찾았습니다 ("No valid trajectories" 16건).
