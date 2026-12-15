# int4 실행 안내 (ARES version2) — Nav2 + SCOPE + SLAM + 로봇 2대 + 관제 · 웹

robot1(정찰)이 SCOPE 로 갈 곳을 고르고 Nav2 로 걸으며 SLAM 지도를 만들고 사람을 찾는다 → 웹에 후보가 뜬다 → [지원] 을 누르거나 15초가 지나면 robot2(보급)가 다녀온다 → robot1 은 이어서 탐색하고, 다 돌면 기지로 돌아와 임무가 끝난다.

> **위치는 SLAM (slam_toolbox) 이 낸다** (`map` → `robot1/odom`). robot2 는 시뮬레이터 정답 위치 (`map` → `robot2/odom` 고정) 를 쓴다.
> 예전 방식 (시뮬레이터 정답 위치로 만든 매퍼 지도) 은 `--slam off`.

## 1. 필요한 것
| 무엇 | 어디 (환경변수로 바꿀 수 있음) |
|---|---|
| Isaac Sim 5.1 | `ISAACSIM_DIR` (기본 `~/isaacsim`) |
| ROS 2 Jazzy + Nav2 + slam_toolbox + rosbridge_suite | `/opt/ros/jazzy` |
| ultralytics 가 있는 파이썬 (ROS 파이썬과 같은 3.12) | `YOLO_PY` (기본 `~/yolo_venv/bin/python`) |
| YOLO 가중치 (커밋하지 않음) | 기본 recall: `~/ares_models/go2_person_yolo11n_recall.pt` (없으면 `origin/test1` 에서 꺼내 둔다). `--yolo base` 는 저장소의 `yolo11n.pt`. `YOLO_WEIGHTS` 가 있으면 그것이 먼저 |
| SCOPE 가 쓰는 scikit-image | `SCOPE_PYLIBS` (기본 `~/scope_pylibs`, 아래 2번) |
| Node 20 이상 | 웹 빌드 |
| 정책 · 씬 | 저장소 안 (`isaacpjt/`). 기본 씬은 불 맵 `isaacpjt/scenes/hospital_fire_disaster.usd` |

`ROS_DOMAIN_ID` 는 우리 조에 배정된 101 ~ 107 안의 값만 쓴다. run.py 기본은 102, 환경변수가 있으면 그 값을 쓴다.

## 2. 빌드 (처음 한 번)
```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
cd ui_web && npm ci && npm run build && cd ..
# SCOPE 탐색기 (기본) 가 지도에서 뼈대 길을 뽑을 때 쓴다. ~/scope_pylibs 에만 깔려 ROS · Isaac 파이썬은 바뀌지 않는다
sudo apt install python3-pip python3-numpy python3-scipy   # 이미 있으면 건너뛴다
python3 -m pip install --target ~/scope_pylibs --no-deps scikit-image==0.25.2 lazy-loader==0.6
```
`No module named 'skimage'` 오류가 나면 마지막 줄이 안 된 것이다. 다른 폴더에 깔았으면 `SCOPE_PYLIBS` 로 알려 준다.

## 3. 실행
긴 작업이라 tmux 안에서 한다. 아래 한 줄이 시뮬레이터 · 노드 · 관제 · 웹을 모두 띄운다.
```bash
tmux new -s int4
python3 int4/run.py                      # 기록은 ~/ares_logs/version2_<날짜_시간>/
python3 int4/run.py --print-commands     # 띄울 명령만 본다 (아무것도 켜지 않음)
```
1. 기록 폴더에 `up` 파일이 생기면 다 뜬 것 (보통 1분, 처음에는 재질 컴파일로 4분쯤).
2. 브라우저에서 `http://localhost:5175` → **출동**. 첫 지도가 와야 눌린다 (출동 조건에 표시).
3. 후보 창이 뜨면 **지원 / 취소**. 15초 동안 안 누르면 자동 지원.
4. 시간 제한이 없어서 탐색기가 다 돌았다고 할 때 복귀 → 기지 도착으로 임무가 끝난다. 중간에 끄려면 tmux 에서 `Ctrl+C` (모두 함께 꺼진다).

### 기본값과 옵션
| 항목 | 기본 | 다른 값 |
|---|---|---|
| 정찰로봇 탐색 걷기 | `--drive dwa`: Nav2 적용 전 방식 (SCOPE 원본 A* 길 + DWA 컨트롤러 → `/robot1/cmd_vel_explore`, 10초 못 움직이면 관제 다리가 몸 빼기) | `--drive nav2` (길 ComputePathToPose, 걷기 FollowPath/DWB, 막힘 BackUp · Spin · Wait) |
| 그 밖의 이동 | Nav2: 정찰로봇 기지 복귀 · 비켜서기, 보급로봇 | - |
| 화면 | Isaac Sim 창 (정찰로봇을 따라감) + RViz (`int4/config/version2.rviz`) + 웹 브라우저. 창을 닫아도 스택은 계속 돈다 | `--headless` (셋 다 끔) |
| 탐색기 | `--explorer scope` | `--explorer legacy` (version1 탐색기) |
| SLAM | `--slam on` (slam_toolbox 지도 + 깊이 장애물 = `/map_fused`) | `--slam shadow` (옆에서 비교만), `--slam off` |
| 구역 | `--area full` (병원 전체, 라이다 둘 다 광선) | `--area part` (로비 둘레, version1) |
| 시간 제한 | `--time-limit 0` (없음, 시뮬 시간 기준) | `--time-limit 초` |
| 맵 | 불 맵 (Flow 불 효과 켬) | `--sim "--no-fire"` (같은 씬, 불 효과만 끔) |
| YOLO | `--yolo recall --imgsz 640` | `--yolo base --imgsz 416` |
| ROS_DOMAIN_ID | 102 | `export ROS_DOMAIN_ID=10x` |
| 기록 | `~/ares_logs/version2_<날짜_시간>` | `--log 폴더` |

| 자주 쓰는 인자 | 뜻 |
|---|---|
| `--stack sim` / `explore` / `full` | 시뮬레이터만 / 탐색까지 / 관제 · 웹까지 (기본 full) |
| `--sim "--people=0.0,0.8,90;5.5,3.2,180,side"` | 생존자 `x,y,방향(도)[,stand\|side\|prone]` 을 `;` 로 잇는다. 첫 값이 음수일 수 있으니 `=` 를 붙인다 |
| `--sim "--view robot1\|robot2\|both\|split\|auto\|fix:..."` | 화면 · 녹화 카메라 (기본 robot1. auto 는 보급로봇이 움직이면 그쪽으로 간다) |
| `--max-vx 1.0` | robot1 속도 한도 [m/s] |
| `INT4_BOUNDS`, `INT4_MAP` | 탐색 범위 · 지도 범위 (x최소,x최대,y최소,y최대). `--area` 가 정한다 |

### 기지 복귀
복귀는 취소될 때까지 포기하지 않는다. Nav2 복귀가 실패하면 BackUp → (뒤가 막혔으면) Spin → 다른 방향 BackUp → 왔던 길 되짚기 → Wait 순서로 점점 세게 빼낸 뒤 다시 Nav2 로 복귀한다. 모든 움직임은 Nav2 behavior 서버가 내고 robot1 은 관문을 거친다. 시도마다 기록 폴더의 `home_retry.csv` 와 `bridge.log` 에 남는다. Nav2 액션 상태를 알 수 없게 되면 (두 명령이 겹칠 수 있어) 멈추고, 웹 이벤트 기록에 `복귀 이동 실패: robotN 정지: Nav2 액션 상태를 몰라 ...` 로 보인다. robot2 는 Spin 이 없다 (`config/nav2_int4.yaml`).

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
test1 스크립트는 불러와서 상속하고, 관제 · 웹은 main 것 그대로다. Nav2 쪽 설계는 [docs/VERSION1_NAV2_MIGRATION.md](docs/VERSION1_NAV2_MIGRATION.md) (팀원 문서, 그때의 기본값 기준).
| 파일 | 역할 |
|---|---|
| `int4/sim_2robots.py` | test1 `run_go2_hospital_mapping.py` 를 불러와 로봇 2대 + 불 효과 (`hospital_fire_module.py`) |
| `int4/t1_nodes.py` | test1 매퍼 (`--slam-on` 이면 SLAM 지도 + 깊이 장애물 → `/map_fused`), legacy 탐색기, YOLO |
| `int4/scope_explorer.py`, `scope_core.py`, `config/scope.yaml` | SCOPE 탐색기 (기본). 길은 `nav2_planning.py` 로 Nav2 에 묻는다 |
| `int4/nav2_path_follower.py` | 탐색 길을 Nav2 FollowPath 로 걷고, 막히면 BackUp / Wait, 도는 곳은 Spin (cmd_vel 을 직접 내지 않음) |
| `int4/nav2_inputs.py` | 깊이 점 · 금지 구역 · 속도 제한을 Nav2 에 넣는다 |
| `int4/robot_filter.py` | 매퍼 입력에서 robot2 (반경 0.5 m) 와 바닥에 닿은 라이다 점 제거 |
| `int4/clean_map.py` | 지도의 외톨이 벽 점 제거 |
| `int4/mission_bridge.py` | 관제 ↔ 탐색기 · Nav2 · 탐지를 잇는 어댑터. `/robot1/cmd_vel` 관문, 기지 복귀 재시도 |
| `int4/nav.launch.py`, `config/` | 로봇별 Nav2, 관제, rosbridge |
| `int4/slam.launch.py`, `config/slam_int4.yaml` | slam_toolbox (`mode:=on` / `shadow`) |
| `int4/config/mission_int4.yaml` | 원본 `mission.yaml` 의 시험용 사본 (바꾼 줄에 `[int4]`) |
| `int4/run.py` | 전체 실행 · 감시. 중요 프로세스가 죽으면 전체를 멈춘다 |

### 토픽 (기본값 기준)
| 토픽 | 내는 쪽 → 받는 쪽 |
|---|---|
| `/clock` | 시뮬레이터 (하나) → 전부 |
| `/robotN/odom`, `/robotN/scan` | 시뮬레이터 → 필터, Nav2, 관제, 웹 |
| `/robot1/scan` (병원 전체면 광선 라이다) → `/robot1/scan_slam` | 시뮬레이터 → 필터 → slam_toolbox |
| `/robot1/camera/image_raw`, `.../depth/image_raw`, `.../camera_info` | 시뮬레이터 (robot1 만) → YOLO, 매퍼, `nav2_inputs` |
| `/map` | slam_toolbox → 매퍼 |
| `/map_fused` | 매퍼 → 탐색기, 어댑터 (둘 다 `/map` 을 이 이름으로 바꿔 받는다) |
| `/map_web` (1 Hz), `/map_ui` (바뀔 때, 5초 간격, 60만 칸 넘으면 2x2 로 줄임) | 어댑터 → Nav2 · 관제, 웹 (rosbridge 에서 `/map` 으로 보인다) |
| `/explorer_path`, `/robot1/explore_state` | 탐색기 → `nav2_path_follower` |
| `/robot1/cmd_vel_nav` | robot1 Nav2 (컨트롤러 · behavior) → 어댑터 관문 → `/robot1/cmd_vel` |
| `/robot2/cmd_vel` | robot2 Nav2 → 시뮬레이터 |
| `/robot1/explore_gate`, `/planner/explore_done` | 어댑터 → 탐색기 · follower (epoch 관문), 탐색기 → 어댑터 |
| `/detected_people` → `/victim/candidate` | YOLO → 어댑터 → 관제 |
| `/robotN/navigate` (액션) | 관제 → 어댑터 → `/robotN/nav2_navigate` |

### TF (모든 프레임의 부모는 하나)
| 부모 → 자식 | 내는 쪽 |
|---|---|
| `map` → `robot1/odom` | slam_toolbox (`--slam off`/`shadow` 면 test1 매퍼가 고정 0 으로) |
| `map` → `robot2/odom` | `nav.launch.py` (고정, 0) |
| `robotN/odom` → `robotN/base` | 시뮬레이터 (시뮬 시간 47 Hz) |
| `robotN/base` → `robotN/lidar`, `robot1/base` → `robot1/FrontCamera` | 시뮬레이터 (고정) |

### 탐색을 시작 · 멈춤하는 방법
관제는 좌표만 보낼 수 있어서 약속한 가짜 좌표를 쓴다: `(-50, -50)` = 탐색 시작 (1 m 움직이면 성공), `(-51, -51)` = 탐색기가 다 돌았다고 할 때까지.
관제가 목표를 취소하면 어댑터가 속도를 막고 정지시킨다. 다시 목표가 오면 이어서 탐색한다.

## 5. 알려진 문제
version2 기본값으로 처음 돌린 결과는 `int4/VERSION2.md` 에 적는다. 아래는 version1 (DWA, 로비) 때 본 것이다.
- 지도는 시뮬레이터 정답 위치로 만든다 (맨 위 설명). 실제 로봇에 그대로 쓸 수 없다.
- 휠체어를 사람으로 잘못 잡는 일이 있다 (최종 4번 중 1번). 웹에서 [취소] 로 거른다.
- (version1) robot1 이 좁은 구석에서 잔해에 걸리면 10초 뒤 스스로 빼냈다. version2 는 Nav2 follower 의 BackUp · Wait · 재계획이 맡는다.
- 두 로봇이 좁은 통로에서 만나면 관제가 최대 15초씩 세운다.
- 씬이 먼 벽을 지워 건물 밖이 빈 땅으로 보인다. `INT4_BOUNDS` 는 이 씬에만 맞는 값이다.
- RTF 는 약 0.82 (RTX 5080 Laptop GPU, 녹화 포함). GPU 메모리 5.4 GB.
- 창 없이 (`--headless`) 만 시험했다. RViz 는 이 노트북에 없어 시험하지 않았다.

## 6. 결과와 영상 (version1 때 기록)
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

## (version1 때 기록) SLAM 을 옆에서 비교하던 실행
version2 는 옵션 없이 SLAM 이 켜진다 (`--slam on`). 아래는 예전 `--slam shadow` 실행 예다.

```bash
cd ~/ares-int4 && export ROS_DOMAIN_ID=102 && L=~/ares_logs/int4slam/live_$(date +%H%M) && mkdir -p $L && python3 int4/run.py --log $L --note $L/restarts.md --stack full --slam shadow --sim "--lidar2 ray --people=0.0,0.8,90;5.5,3.2,180;-4.0,-0.5,90"
```

웹 http://localhost:5175 의 지도 칸 오른쪽 아래 [매퍼 지도 | SLAM 지도] 로 바꾼다. http://localhost:5175/?map=slam 이면 SLAM 지도로 시작한다. 끄기는 같은 창에서 Ctrl+C.
