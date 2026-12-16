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
| 합성 열화상 가중치 (커밋하지 않음) | 화염: `THERMAL_FIRE_WEIGHTS` / `--thermal-weights`; 사람: `THERMAL_PERSON_WEIGHTS` / `--thermal-person-weights` |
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

기본으로 병원 침대 메쉬 중 최대 5개를 무작위 선택해 매트리스 위에 WispyFire를 배치한다. 재실행마다 위치를 바꾸며, 같은 배치로 반복하려면 `--bed-fire-seed` 를 준다. `--sim` 을 직접 지정할 때 기본 `--headless` 는 대체되므로 화면을 띄우려면 `--view split` 을 포함한다.

침대 화염은 실제 Isaac Sim Flow 볼륨이며, 시뮬레이션 시간에 따라 불꽃 점과 플룸이 갱신된다. 밑부분에는 푸른색이 살짝 섞이고 위쪽은 주황·노란색으로 이어지도록 색상 램프를 적용했다. 이는 시각적 구분을 돕지만, 화염 검출 모델의 오인식을 완전히 막는 보장은 아니다.

침대 외의 바닥이나 고정 오브젝트 표면에도 월드 좌표로 추가 배치할 수 있다. 좌표는 미터 단위이며 `z`는 불꽃 밑부분이 놓일 표면 높이다. 예를 들어 침대 배치 없이 두 군데에 놓으려면:
```bash
python3 int4/run.py --sim "--view split --bed-fires 0 --fire-positions '1.2,0.8,0.0;2.4,1.1,0.0'"
```

RGB와 **합성 열화상** 을 같이 보려면 test1의 화염 segmentation checkpoint 경로를 지정해 실행한다:
```bash
YOLO_PY=~/.venvs/go2-person/bin/python \
THERMAL_FIRE_WEIGHTS=~/ares/isaacpjt/runs/bed_thermal/wispy_seg/weights/best.pt \
THERMAL_PERSON_WEIGHTS=~/ares/isaacpjt/runs/person_thermal/yolo11n-seg.pt \
  python3 int4/run.py --thermal-camera --rqt-cameras --sim "--view split"
```
`--rqt-cameras` 를 주면 실행 관리자가 두 `rqt_image_view` 창도 함께 띄운다. GUI를 나중에 따로 열려면 다른 터미널에서:
```bash
cd ~/ares-version2-test
bash int4/view_cameras.sh
```
두 창은 RGB 검출 결과 `/robot1/camera/detection/image_raw` 와 그 프레임의 동일한 검출 mask로 만든 `/robot1/camera/thermal/image_raw` 를 나란히 보여 준다. 열화상 노드는 RGB 색상 임계값을 사용하지 않고, 화염 및 사람 segmentation 모델의 instance mask와 confidence로 열화상 영역을 정한다. RGB 검출 화면의 box·색상 mask와 열화상 영역은 같은 inference 결과에서 생성된다. 화염은 confidence 0.60 이상이면서 프레임 면적의 20% 이하인 mask만, 사람은 confidence 0.35 이상이면서 50% 이하인 mask만 표시한다. 감지 객체가 없거나 모든 mask가 기준에서 제외되면 열화상은 검은 화면이다. 사람은 22–38°C 범위를 Ocean 팔레트로, 불은 22–1000°C 범위를 Inferno 팔레트로 **각각 독립적으로** 매핑한다. 색과 온도 모두 가상 추정치이며 실제 열 센서, 방사측정값 또는 보정값이 아니다. 모델 자체가 조명 등을 화염으로 오검출하면 confidence·mask 크기 기준만으로 모든 오검출이 없어지는 것은 아니며, 그런 예시는 화염 모델의 hard negative로 추가해야 한다. 둘 중 하나라도 모델 파일이 없으면 `--thermal-camera` 실행이 명시적으로 실패한다. `--sim "--view split --bed-fire-seed 42"` 는 같은 침대 배치를 다시 선택한다.

허용 기준을 통과한 화염이 포함된 프레임마다 검출 표시 RGB와 같은 mask의 합성 열화상 PNG 쌍을 저장하려면, 통합 런처에 새 저장 폴더를 지정한다. 같은 ROS 카메라·모델 결과를 사용하고, 재실행해도 이전 파일을 덮어쓰지 않는다:

```bash
cd ~/ares-version2-test
THERMAL_CAPTURE_DIR="$PWD/isaacpjt/runs/fire_camera_review" \
  bash int4/run_fire_thermal_test.sh
```

각 pair는 `fire_<실행시각>_<번호>_rgb.png` 와 `fire_<실행시각>_<번호>_thermal.png` 로 저장된다. 화염 검출이 없으면 파일이 만들어지지 않는다.

### hard-negative 화염 모델을 내 ROS domain에서 단독 확인

학습 결과는 기존 데이터셋 폴더와 이름이 겹쳐 `isaacpjt/runs/fire_hardneg_run1-2/weights/best.pt` 에 저장됐다. 아래는 사람 탐색·Nav2·웹/rosbridge 없이 시뮬레이터와 RGB/열화상 파이프만 띄운다. `run.py` 는 `ROS_DOMAIN_ID` 를 모든 자식 프로세스와 Isaac ROS bridge에 전달하므로 `101` 로 실행하면 다른 domain의 ROS 노드와 통신하지 않는다. 다만 다른 사용자가 같은 domain 101을 쓰고 있으면 그 노드와는 통신한다.

#### 전체 통합을 한 번에 실행

웹 UI와 미션, RGB·열화상 rqt 창까지 한 번에 실행하고 웹 서버 준비 후 브라우저도 자동으로 열려면 저장소 루트에서 다음 명령 하나만 실행한다:

```bash
bash int4/run_fire_thermal_test.sh
```

런처는 ROS domain `101` 과 현재 학습된 화염 가중치를 사용하고, `RMW_IMPLEMENTATION=rmw_fastrtps_cpp` 를 ROS 자식 프로세스마다 명시한다. 정찰로봇 시작 경로의 바닥 구역에 실제 Level 3 Flow 방출기 8개를 밀집 배치하고, 이 시험에서는 침대 화염을 끈다. 사진이나 카드형 표적은 사용하지 않는다. 화염 시험 시 Go2 전방 카메라가 Isaac Sim 주 뷰포트에 표시되고, `/robot1/camera/image_raw` 는 Flow가 포함된 뷰포트 render product에서 발행된다. 기본 포트 `5175`/`9090` 과 겹치지 않도록 웹 `5176`, rosbridge `9091` 을 사용한다. 웹 주소는 `http://localhost:5176/?ws=ws://localhost:9091` 이다. `YOLO_PY`, `THERMAL_FIRE_WEIGHTS`, `THERMAL_PERSON_WEIGHTS`, `WEB_PORT`, `ROSBRIDGE_PORT` 를 export해 기본값을 덮어쓸 수 있다. 조원과 domain이 다르더라도 웹·rosbridge TCP 포트는 별도이므로, 같은 포트를 쓰면 충돌할 수 있다.

```bash
cd ~/ares-version2-test
export ROS_DOMAIN_ID=101
export YOLO_PY=~/.venvs/go2-person/bin/python
export THERMAL_FIRE_WEIGHTS=~/ares-version2-test/isaacpjt/runs/fire_hardneg_run1-2/weights/best.pt
export THERMAL_PERSON_WEIGHTS=~/ares/isaacpjt/runs/person_thermal/yolo11n-seg.pt
python3 int4/run.py --stack sim --slam off --thermal-camera --rqt-cameras --sim "--view split"
```

`YOLO_PY` 는 ROS `rclpy` 와 CPU 추론을 제공하는 기존 환경이다. 이 방식은 통합 추론을 위해 학습용 CUDA 환경을 쓰지 않아 Isaac Sim과 GPU 자원을 덜 경쟁한다. `rqt` 창에서 RGB 객체 검출과 열화상 결과를 확인하고, 종료는 실행 터미널에서 `Ctrl+C` 를 누른다. 전체 미션/web까지 시험할 때는 `--stack full` 을 쓰되, ROS domain과 별개인 웹·rosbridge 포트 충돌도 확인한다.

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
| 침대 화재 | 최대 5개 무작위 선택 | `--sim "--view split --bed-fires 3 --bed-fire-seed 42"` |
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

## 화염 hard-negative 데이터셋과 fine-tuning

기존 양성 샘플을 재사용하면서 Isaac Sim/Omniverse Replicator 로 새 blue-base WispyFire 를 120개 시점에서 렌더링한다. 카메라 방위·거리·높이와 불꽃의 시간 변화를 바꾸고, 파랑·주황 RGB contour 로 YOLO segmentation polygon 을 만든다. 학습 split 양성에는 밝기·대비·색상 및 좌우 반전 증강을 적용하며, 검증 양성은 원본을 유지한다. 별도로 화염을 끈 병원 장면에 주황·황색 발광 경고등을 추가해 빈 라벨 hard-negative 이미지 120장을 렌더링한다.

```bash
cd ~/ares-version2-test
~/isaacsim/python.sh isaacpjt/scripts/generate_bedside_fire_dataset.py \
  --positive-source ~/ares/isaacpjt/runs/bed_thermal/labels_wispy \
  --synthetic-positive-count 120 --fire-position 2.7 1.25 0.0 \
  --negative-count 120 --augmentations 2 \
  --output isaacpjt/runs/fire_hardneg_run1
```

`data.yaml`, `generation.json`, `wispy_positive_preview.png`, `hard_negative_preview.png` 가 만들어졌는지 확인한다. 생성기는 파랑·주황 화염 픽셀이 없는 양성 프레임과 주황 픽셀이 보이지 않는 hard-negative 프레임을 거부한다. 실제 source 경로가 다르면 `--positive-source` 를 수정하고, dataset 생성이 실패했거나 `data.yaml` 이 없으면 학습하지 않는다. 합성 양성 라벨도 렌더 RGB 색상으로 만든 pseudo-label 이므로, preview 와 polygon 을 확인한 뒤 학습한다.

자판기를 화염으로 오인한 실제 프레임도 hard negative 로 넣는다. 로봇 카메라를 자판기에 여러 각도로 향하게 한 뒤 원본 RGB 토픽에서 30장을 저장한다. 실제 화재가 함께 찍힌 프레임은 넣지 않는다:

```bash
cd ~/ares-version2-test
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=101 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
# 다른 터미널에서 같은 domain의 시뮬레이터를 실행하고 카메라를 자판기에 향하게 한다.
~/.venvs/go2-person/bin/python int4/capture_fire_hard_negatives.py \
  --output isaacpjt/data/fire_vending_negatives \
  --topic /robot1/camera/image_raw --count 30 --interval 1.5
```

수집된 RGB 프레임을 먼저 확인해 실제 불이 없고 자판기가 잘 보이는지 검수한다. `--hard-negative-images` 로 새 데이터셋을 만들면 이 폴더의 프레임은 화염이 없는 빈 라벨로 기록되고, 학습/검증 split 에 중복되지 않게 나뉜다:

```bash
~/isaacsim/python.sh isaacpjt/scripts/generate_bedside_fire_dataset.py \
  --positive-source ~/ares/isaacpjt/runs/bed_thermal/labels_wispy \
  --hard-negative-images isaacpjt/data/fire_vending_negatives \
  --negative-count 120 --augmentations 2 \
  --output isaacpjt/runs/fire_vending_hardneg_run1
```

GPU fine-tuning 은 INT4 실행용 `requirements-yolo.txt` (CPU 전용) 와 분리한 환경에서 한다. RTX 5080 에 CUDA wheel 을 쓰도록 아래 학습 환경을 만들고, GPU 인식까지 확인한다:

```bash
cd ~/ares-version2-test
python3 -m venv ~/yolo_train_venv
~/yolo_train_venv/bin/python -m pip install -r int4/requirements-yolo-train.txt
~/yolo_train_venv/bin/python -c 'import torch, ultralytics; assert torch.cuda.is_available(), "CUDA unavailable"; print(torch.__version__, torch.cuda.get_device_name(0))'
```

GPU fine-tuning 과 baseline/후속 validation plot 생성:

```bash
~/yolo_train_venv/bin/python isaacpjt/scripts/train_bedside_fire_model.py \
  --data isaacpjt/runs/fire_vending_hardneg_run1/data.yaml \
  --weights ~/ares/isaacpjt/runs/bed_thermal/wispy_seg/weights/best.pt \
  --epochs 60 --imgsz 640 --batch 8 --device 0 --name fire_vending_hardneg_run1
```

결과 모델 및 confusion/performance plot 은 `isaacpjt/runs/` 아래 baseline, train, validation 폴더에 저장된다. 기존 및 새 합성 양성 라벨은 RGB threshold 방식으로 만든 pseudo-label 이므로, 이 fine-tuning 은 데이터 다양성과 hard-negative 를 보강하지만 라벨 자체의 한계까지 제거하지는 않는다.
새 모델을 기존 통합 런처에서 확인할 때는 경로를 명시해 실행한다:

```bash
THERMAL_FIRE_WEIGHTS="$PWD/isaacpjt/runs/fire_vending_hardneg_run1/weights/best.pt" \
  bash int4/run_fire_thermal_test.sh
```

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
