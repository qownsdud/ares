# int4 실행 안내 — test1 스택 + 로봇 2대 + 관제 · 웹

robot1(정찰)이 스스로 돌아다니며 지도를 만들고 사람을 찾는다 → 웹에 후보가 뜬다 → [지원] 을 누르거나 15초가 지나면 robot2(보급)가 다녀온다 → robot1 은 이어서 탐색하고 기지로 돌아온다.

> **지도는 시뮬레이터 위치 기반 매핑이다.** `/robotN/odom` 은 Isaac 이 알려 주는 정답 위치이고, 매퍼는 그 위치에 라이다 · 깊이를 찍어 지도를 만든다.
> SLAM 이나 위치 추정(AMCL)이 아니므로 실제 로봇에서는 위치 추정을 따로 붙여야 한다.

## 1. 필요한 것
| 무엇 | 어디 (환경변수로 바꿀 수 있음) |
|---|---|
| Isaac Sim 5.1 | `ISAACSIM_DIR` (기본 `~/isaacsim`) |
| ROS 2 Jazzy + Nav2 + rosbridge_suite | `/opt/ros/jazzy` |
| ultralytics 가 있는 파이썬 (ROS 파이썬과 같은 3.12) | `YOLO_PY` (기본 `~/yolo_venv/bin/python`) |
| YOLO 가중치 (커밋하지 않음) | `YOLO_WEIGHTS` (기본 저장소의 `yolo11n.pt`, 없으면 ultralytics 가 받는다) |
| Node 20 이상 | 웹 빌드 |
| 정책 · 씬 | test1 저장소에 있는 것 그대로 (mixed_74k, 병원 재난 씬) |

`ROS_DOMAIN_ID` 는 우리 조에 배정된 101 ~ 107 안의 값만 쓴다 (기본 102).

## 2. 빌드 (처음 한 번)
```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
cd ui_web && npm ci && npm run build && cd ..
```

## 3. 실행
긴 작업이라 tmux 안에서 한다. 아래 한 줄이 시뮬레이터 · 노드 · 관제 · 웹을 모두 띄우고, 죽은 것이 있으면 다시 띄운다.
```bash
tmux new -s int4
export ROS_DOMAIN_ID=102
python3 int4/run.py --log ~/ares_logs/int4/run1 --stack full \
    --sim "--headless --lidar2 ray --people=0.0,0.8,90;5.5,3.2,180;-4.0,-0.5,90"
```
1. `~/ares_logs/int4/run1/up` 파일이 생기면 다 뜬 것 (보통 1분, 처음에는 재질 컴파일로 4분쯤).
2. 브라우저에서 `http://localhost:5175` → **출동**. 첫 지도가 와야 눌린다 (출동 조건에 표시).
3. 후보 창이 뜨면 **지원 / 취소**. 15초 동안 안 누르면 자동 지원.
4. 끄기: tmux 에서 `Ctrl+C` (모두 함께 꺼진다).

`--people` 은 `x,y,방향(도)` 을 `;` 로 잇는다. 첫 값이 음수일 수 있으니 `--people=` 처럼 등호를 붙인다.

| 자주 쓰는 인자 | 뜻 |
|---|---|
| `--stack sim` / `explore` / `full` | 시뮬레이터만 / 탐색까지 / 관제 · 웹까지 |
| `--slam shadow` | slam_toolbox 를 옆에서 돌려 비교만 한다 (기본 `off`). 지도 `/slam/map`, TF `/slam/tf`. 탐색에는 영향이 없고 RTF 가 약 0.05 낮아진다 |
| `--sim "--lidar1 ray ..."` | robot1 의 원래 라이다를 광선 라이다로 바꾼다 (시험용, 기본은 `rtx`) |
| `--max-vx 1.0` | robot1 탐색 속도 한도 [m/s] |
| `--time-limit 0` | 임무 제한 시간 [s]. 0 = 제한 없음 (기본) |
| `--sim "--lidar2 rtx"` | robot2 도 RTX 라이다 (RTF 가 0.76 으로 내려간다) |
| `--sim "--view robot1\|robot2\|both\|fix:..."` | 녹화 카메라 |
| `INT4_BOUNDS=-11.5,9.0,-2.2,9.5` | 탐색 범위 x최소,x최대,y최소,y최대 |

### SCOPE 탐색기로 병원 전체 돌기 (`--explorer scope`)
SCOPE 코드는 저장소에 들어 있다. 지도에서 뼈대 길을 뽑을 때 쓰는 `scikit-image` 만 처음 한 번 설치한다.
기본 탐색기(`legacy`)만 쓰면 설치하지 않아도 된다.
```bash
sudo apt install python3-pip python3-numpy python3-scipy   # 이미 있으면 건너뛴다
python3 -m pip install --target ~/scope_pylibs --no-deps scikit-image==0.25.2 lazy-loader==0.6
```
`~/scope_pylibs` 에만 깔리므로 ROS · Isaac Sim 의 파이썬은 바뀌지 않는다. 다른 폴더에 깔았으면 `SCOPE_PYLIBS` 로 알려 준다.
```bash
export ROS_DOMAIN_ID=102   # 자기 PC 에 배정된 번호로
python3 int4/run.py --log ~/ares_logs/int4/scope1 --stack full --explorer scope --area full \
    --sim "--headless --lidar2 ray --people=0.0,0.8,90;5.5,3.2,180;-4.0,-0.5,90"
```
| 인자 | 뜻 |
|---|---|
| `--explorer legacy` / `scope` | 원래 탐색기 (기본) / SCOPE |
| `--area part` / `full` | 지금까지 쓰던 구역 (기본) / 병원 전체 |

`No module named 'skimage'` 오류가 나면 위 설치가 안 된 것이다. 설정값은 `int4/config/scope.yaml` 에 있다.

### 시험 · 녹화 도구 (`int4/tools/`)
| 파일 | 하는 일 |
|---|---|
| `walk_test.py` | 두 로봇에 다른 명령을 줘서 따로 걷는지 잰다 (`--stack sim`) |
| `explore_goal.py 240 60` | 관제 없이 탐색만 (60초에 멈췄다 재개) |
| `nav_goals.py "2.0,-1.5;-4.5,-1.5"` | robot2 이동 시험 |
| `ghost_check.py <run>/trace.csv` | robot1 이 지나간 자리가 robot2 지도에 벽으로 남았는지 |
| `web_driver.mjs`, `map_film.py`, `compose.py` | 웹 · 지도를 화면 없이 찍고 Isaac 영상과 나란히 붙인다 |
| `slam_live.py` | 실행 중에 SLAM 위치 오차를 2초마다 보여 준다 (`--slam shadow` 일 때) |
| `slam_eval.py <run>` | `--slam shadow` 일 때 SLAM 위치를 정답과 비교해 기록 ([결과](int4/SLAM_LOG.md)) |
| `rtabmap_shadow.sh` | 팀원 RTAB-Map 설정을 기록 재생으로 비교 (`ros-jazzy-rtabmap-ros` 필요) |
| `summary.py`, `perf_log.py` | 결과 표, RTF · GPU · CPU |

Isaac 녹화는 화면 캡처가 아니라 뷰포트 렌더다: `<run>/rec.ctl` 에 저장할 mp4 경로를 쓰면 시작, 파일을 지우면 끝.

## 4. 구성
원본은 고치지 않았다. test1 스크립트는 불러와서 상속하고, 관제 · 웹은 main 것 그대로다.
| 파일 | 역할 |
|---|---|
| `int4/sim_2robots.py` | test1 `run_go2_hospital_mapping.py` 를 불러와 로봇 2대. 걷다가 명령이 0 이 되면 몸이 멈출 때까지 정책이 걷게 둔다 |
| `int4/t1_nodes.py` | test1 매퍼 · 전역 플래너 · DWA · YOLO + 일시정지, 카메라로 안 본 곳 순찰 |
| `int4/robot_filter.py` | 매퍼 입력에서 robot2 (반경 0.5 m) 와 바닥에 닿은 라이다 점 제거 |
| `int4/clean_map.py` | 지도의 외톨이 벽 점 제거 |
| `int4/mission_bridge.py` | 관제 ↔ 탐색기 · Nav2 · 탐지를 잇는 어댑터 |
| `int4/nav.launch.py`, `config/` | 로봇별 Nav2, 관제, rosbridge |
| `int4/config/mission_int4.yaml` | 원본 `mission.yaml` 의 시험용 사본 (바꾼 줄에 `[int4]`) |
| `int4/run.py` | 전체 실행 · 감시 |

### 토픽
| 토픽 | 내는 쪽 → 받는 쪽 |
|---|---|
| `/clock` | 시뮬레이터 (하나) → 전부 |
| `/robotN/odom`, `/robotN/scan` | 시뮬레이터 → 필터, Nav2, 관제, 웹 |
| `/robot1/camera/image_raw`, `.../depth/image_raw`, `.../camera_info` | 시뮬레이터 (robot1 만) → YOLO, 매퍼, DWA |
| `/robot1/scan_map`, `/robot1/depth_map` | 필터 → 매퍼 |
| `/robotN/scan_nav` | 필터 → Nav2 (안 맞은 빔 -1 → inf) |
| `/map` | 매퍼 → 플래너, 어댑터 |
| `/map_web` (1 Hz), `/map_ui` (바뀔 때, 5초 간격) | 어댑터 → Nav2 · 관제, 웹 (rosbridge 에서 `/map` 으로 보인다) |
| `/robot1/cmd_vel_explore`, `/robot1/cmd_vel_nav` | DWA, Nav2 → 어댑터 → `/robot1/cmd_vel` |
| `/robot2/cmd_vel` | Nav2 → 시뮬레이터 |
| `/robot1/explore_enable`, `/planner/explore_done` | 어댑터 → 플래너 · DWA, 플래너 → 어댑터 |
| `/detected_people` → `/victim/candidate` | YOLO → 어댑터 → 관제 |
| `/robotN/navigate` (액션) | 관제 → 어댑터 → `/robotN/nav2_navigate` |

### TF (모든 프레임의 부모는 하나)
| 부모 → 자식 | 내는 쪽 |
|---|---|
| `map` → `robot1/odom` | test1 매퍼 (고정, 0) |
| `map` → `robot2/odom` | `nav.launch.py` (고정, 0) |
| `robotN/odom` → `robotN/base` | 시뮬레이터 (시뮬 시간 47 Hz) |
| `robotN/base` → `robotN/lidar`, `robot1/base` → `robot1/FrontCamera` | 시뮬레이터 (고정) |

![TF 트리](int4/tf_tree.png)

### 탐색을 시작 · 멈춤하는 방법
관제는 좌표만 보낼 수 있어서 약속한 가짜 좌표를 쓴다: `(-50, -50)` = 탐색 시작 (1 m 움직이면 성공), `(-51, -51)` = 탐색기가 다 돌았다고 할 때까지.
관제가 목표를 취소하면 어댑터가 속도를 막고 정지시킨다. 다시 목표가 오면 이어서 탐색한다.

## 5. 알려진 문제
- 지도는 시뮬레이터 정답 위치로 만든다 (맨 위 설명). 실제 로봇에 그대로 쓸 수 없다.
- 휠체어를 사람으로 잘못 잡는 일이 있다 (최종 4번 중 1번). 웹에서 [취소] 로 거른다.
- robot1 이 좁은 구석에서 잔해에 걸리면 10초 뒤 스스로 빼낸다. 그만큼 늦어진다.
- 두 로봇이 좁은 통로에서 만나면 관제가 최대 15초씩 세운다.
- 씬이 먼 벽을 지워 건물 밖이 빈 땅으로 보인다. `INT4_BOUNDS` 는 이 씬에만 맞는 값이다.
- RTF 는 약 0.82 (RTX 5080 Laptop GPU, 녹화 포함). GPU 메모리 5.4 GB.
- 창 없이 (`--headless`) 만 시험했다. RViz 는 이 노트북에 없어 시험하지 않았다.

## 6. 결과와 영상
결과 표와 고친 문제는 [NIGHT_LOG.md](NIGHT_LOG.md).

개인 저장소 Release (비공개, 로그인 필요): https://github.com/YunYeong89/rokey-project2-test/releases/tag/int4-night-20261212

| 파일 | 내용 |
|---|---|
| [01_baseline_1robot.mp4](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-night-20261212/01_baseline_1robot.mp4) | test1 그대로 로봇 1대 (1분 40초) |
| [02_two_robots_walk.mp4](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-night-20261212/02_two_robots_walk.mp4) | 로봇 2대가 서로 다른 명령으로 걷기 |
| [03_robot1_explore_map.mp4](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-night-20261212/03_robot1_explore_map.mp4) | robot1 자율 탐색 + 만들어지는 지도 |
| [04_robot2_nav2_on_map.mp4](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-night-20261212/04_robot2_nav2_on_map.mp4) | robot1 이 만드는 지도로 robot2 이동 (목표 4곳) |
| [05_full_scenario_run8.mp4](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-night-20261212/05_full_scenario_run8.mp4) | 전체 시나리오, 처음 배치: Isaac + 웹 |
| [05_full_scenario_run7.mp4](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-night-20261212/05_full_scenario_run7.mp4) | 전체 시나리오, 배치 4 (가장 빠름, 238초) |
| [05_full_scenario_run6.mp4](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-night-20261212/05_full_scenario_run6.mp4) | 전체 시나리오, 배치 3 |
| [05_full_scenario_run5d.mp4](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-night-20261212/05_full_scenario_run5d.mp4) | 전체 시나리오, 배치 2 (휠체어를 잘못 잡은 것 1건 포함) |
| [06_problem_fall_on_stop.mp4](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-night-20261212/06_problem_fall_on_stop.mp4) | 문제: 걷다 멈출 때 넘어짐 |
| [06_problem_goal_in_narrow_gap.mp4](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-night-20261212/06_problem_goal_in_narrow_gap.mp4) | 문제: 정차 위치가 가구 틈이라 지원 실패 (2배속) |
| [06_problem_stuck_on_debris.mp4](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-night-20261212/06_problem_stuck_on_debris.mp4) | 문제: 서쪽 구석 잔해에 끼임 (2배속) |
| [06_problem_phantom_wall.mp4](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-night-20261212/06_problem_phantom_wall.mp4) | 문제: 가짜 벽이 통로를 막음 (3배속) |
| [web_candidate.png](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-night-20261212/web_candidate.png) | 웹: 후보 창 |
| [web_map_end.png](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-night-20261212/web_map_end.png) | 웹: 임무 완료 화면 지도 |
| [tf_tree.png](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-night-20261212/tf_tree.png) | TF 트리 |

## SLAM 을 더한 전체 실행 (창 모드, 녹화 없음)

```bash
cd ~/ares-int4 && export ROS_DOMAIN_ID=102 && L=~/ares_logs/int4slam/live_$(date +%H%M) && mkdir -p $L && python3 int4/run.py --log $L --note $L/restarts.md --stack full --slam shadow --sim "--lidar2 ray --people=0.0,0.8,90;5.5,3.2,180;-4.0,-0.5,90"
```

웹 http://localhost:5175 의 지도 칸 오른쪽 아래 [매퍼 지도 | SLAM 지도] 로 바꾼다. http://localhost:5175/?map=slam 이면 SLAM 지도로 시작한다. 끄기는 같은 창에서 Ctrl+C.
