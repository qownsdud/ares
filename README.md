# ARES — 재난 현장 자율 정찰 및 다중 로봇 협업 구조 시스템

ROKEY 협동3 A1 팀 프로젝트 워크스페이스입니다.  
화재·연기·붕괴 잔해가 존재하는 재난 현장에서 4족 보행 로봇(Go2 1호기 정찰 / 2호기 지원)의 자율 탐색, 조난자 탐지, 조건부 구조물품 전달 및 관제 보고 시나리오를 디지털 트윈 기반으로 구현·검증합니다.

## Workspace Structure

```text
ares/
├── build/              # colcon 빌드 중간 산출물 (gitignore)
├── install/            # colcon 빌드 실행 패키지 및 환경 설정 (gitignore)
├── log/                # colcon 빌드 및 실행 로그 (gitignore)
├── src/                # ROS 2 패키지 소스 코드 (Ubuntu 24.04, System Python 3.12)
├── isaacpjt/           # Isaac Sim 시뮬레이션 및 에셋 (Isaac Sim 내장 Python 3.11, ROS 2 Bridge 연동)
│   ├── COLCON_IGNORE   # colcon build 탐색 제외 마커
│   ├── scenes/         # 시뮬레이션 USD 씬 파일
│   └── scripts/        # Isaac Sim standalone 실행 스크립트
├── scripts/            # 공통 환경 설정 및 실행 스크립트
└── docs/               # 요구사항·설계·실험 문서
```

## Runtime Separation

* **`src/` (ROS 2 Jazzy / Python 3.12):** ROS 2 노드, 인터페이스, 네비게이션, 인식, 관제 UI 패키지를 관리합니다.
* **`isaacpjt/` (Isaac Sim / Python 3.11):** Isaac Sim 씬 및 standalone 스크립트를 관리합니다. `COLCON_IGNORE` 파일이 포함되어 있어 `colcon build` 시 자동으로 제외됩니다.

## Quick Start

```bash
# 1. 저장소 클론
git clone https://github.com/qownsdud/ares.git
cd ares

# 2. ROS 2 워크스페이스 빌드
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## Git Guidelines

* `build/`, `install/`, `log/`는 커밋하지 않습니다.
* 코드 내 절대 경로(`/home/...`) 사용을 지양하고 패키지 상대 경로(`ament_index_python` 등)를 사용합니다.
* 100MB 이상 대용량 에셋(`.usd`, `.pt`, `.onnx`, 영상 등)은 Git에 직접 올리지 않고 Git LFS 또는 별도 공유 링크를 사용합니다.

## Go2 사람 감지 테스트

Isaac Sim 5.1과 ROS 2 Jazzy에서 실행합니다. 기존 Go2 USD의 `front_camera` 링크에 RGB 센서를 달고, Go2와 NVIDIA 기본 캐릭터 `F_Business_02`를 3 m 간격으로 마주 보게 배치합니다. RViz의 3D 뷰에는 배치를 간략한 도형과 방향 화살표로 표시하고, 영상 패널에는 YOLO11n이 검출한 `person` 박스와 신뢰도를 표시합니다.

최초 1회 ROS 메시지 패키지와 CPU 추론 환경을 준비합니다.

```bash
sudo apt install ros-jazzy-rviz2 ros-jazzy-vision-msgs python3-venv
/usr/bin/python3 -m venv --system-site-packages ~/.venvs/go2-person
~/.venvs/go2-person/bin/python -m pip install torch torchvision --index-url https://download.pytorch.org/whl/cpu
~/.venvs/go2-person/bin/python -m pip install 'numpy<2' 'opencv-python>=4.6,<4.12' ultralytics
```

저장소 루트에서 아래 명령으로 Isaac Sim, 추론 노드, RViz를 함께 실행합니다.

```bash
bash isaacpjt/scripts/launch_go2_person_test.sh
```

첫 실행에는 NVIDIA 캐릭터와 YOLO 가중치 다운로드에 인터넷 연결이 필요합니다. 로컬 파일이 있으면 `--person-usd /path/to/F_Business_02.usd`와 환경 변수 `GO2_PERSON_WEIGHTS=/path/to/yolo11n.pt`를 사용할 수 있습니다. Isaac Sim 설치 경로는 `ISAAC_SIM_ROOT`로 변경할 수 있습니다.

같은 카메라에서 사람을 제거한 대조 조건은 실행 명령에 `--no-person`을 추가해 확인합니다. 이때 영상에는 `No person detected`가 표시되고 감지 배열은 비어 있어야 합니다. ROS에서 개별 감지를 확인하려면 아래 명령을 실행합니다.

```bash
source /opt/ros/jazzy/setup.bash
ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}" ros2 topic echo /go2/person_test/detections
```

### 어두운 환경·누운 조난자용 YOLO 미세조정

현재 `yolo11n.pt`는 COCO 사전학습 가중치이며, 저장소에 조난자 전용 라벨 데이터는 없습니다. 아래 절차는 병원 USD와 `F_Business_02` 에셋을 Isaac Replicator로 렌더링해 YOLO 라벨을 자동 생성하고, 기존 가중치에서 별도 조난자 모델을 미세조정합니다. 누운 자세는 캐릭터 에셋 전체를 회전해 근사하므로 실제 관절 애니메이션과 같지는 않습니다.

1. Isaac Sim 5.1의 내장 Python으로 합성 학습/검증 데이터를 생성합니다.

```bash
~/isaacsim/python.sh isaacpjt/scripts/generate_go2_person_dataset.py \
  --count 800 --negative-count 200 \
  --output isaacpjt/data/go2_person_synthetic_hardneg
```

출력은 `isaacpjt/data/go2_person_synthetic_hardneg/`에 생성됩니다. `--negative-count`는 사람 캐릭터를 숨겨 라벨이 비어 있는 배경 프레임을 추가합니다. 조명, 카메라 시점, 사람의 기립/누움 회전, 장면 내 가림도 무작위화합니다. 이미 출력 폴더가 있으면 덮어쓰지 않으므로 다른 경로나 폴더명을 사용하세요.

2. CUDA PyTorch가 있는 Python 환경으로 미세조정합니다. Isaac Sim 5.1의 내장 CUDA Torch를 사용할 경우 Ultralytics가 아직 없다면:

```bash
~/isaacsim/python.sh -m pip install --user --no-deps \
  'ultralytics==8.4.233' 'pandas>=2.1,<3' tqdm py-cpuinfo \
  polars ultralytics-thop polars-runtime-32
```

다른 환경에서의 성능을 확인하려면 먼저 학습에 사용하지 않은 USD 씬으로 평가 전용 데이터를 생성합니다. `--evaluation-only`를 지정한 데이터는 `val`에만 저장되므로, 아래 학습 명령에서 `--test-split val`로 평가합니다. `--scene-usd`, `--person-usd`, 위치 좌표는 실제 PC의 에셋과 씬에 맞게 바꾸세요.

```bash
# held-out 씬을 test 용도로 렌더링 (학습 데이터와 다른 씬 사용)
~/isaacsim/python.sh isaacpjt/scripts/generate_go2_person_dataset.py \
  --scene-usd /path/to/unseen_office.usd \
  --person-usd /path/to/alternate_person.usd \
  --person-spot 0,0 --person-spot 4,2 --floor-z 0 \
  --evaluation-only --count 300 \
  --output isaacpjt/data/go2_person_eval_office

# 학습 후 best checkpoint를 held-out 씬에서 평가
~/isaacsim/python.sh isaacpjt/scripts/train_go2_person_model.py \
  --device 0 \
  --test-data isaacpjt/data/go2_person_eval_office/data.yaml \
  --test-split val \
  --output isaacpjt/models/go2_person_yolo11n_office.pt \
  --name yolo11n_rescue_office
```

평가 결과는 `isaacpjt/runs/go2_person/yolo11n_rescue_office_test/`에 저장됩니다. `PR_curve.png`, `F1_curve.png`, `P_curve.png`, `R_curve.png`, `confusion_matrix.png`, `confusion_matrix_normalized.png`, `test_metrics.json`을 확인하세요. 학습 곡선 `results.png`와 `results.csv`는 `isaacpjt/runs/go2_person/yolo11n_rescue_office/`에 있습니다. 기존 `yolo11n.pt`는 수정하지 않으며, 위 명령은 새 가중치를 `isaacpjt/models/go2_person_yolo11n_office.pt`에 저장합니다.

현재 생성 데이터의 합성 validation 160장 기준, base에서 fine-tuned로 mAP50은 0.1565에서 0.7050, recall은 0.1857에서 0.6190으로 높아졌습니다. 이는 합성 데이터 결과일 뿐 실제 Go2 영상 성능을 입증하지 않습니다. CPU 전용 환경도 사용할 수 있지만 학습과 평가는 훨씬 느립니다.

#### 미학습 환경·에셋 일반화 평가

일반화를 보이려면 학습용 병원 씬과 다른 USD 씬 또는 다른 사람 에셋을 평가 전용으로 생성하고, 이 데이터는 학습이나 모델 선택에 섞지 않습니다. `--person-spot`은 해당 씬의 바닥 위 월드 좌표(m)이며 여러 위치를 반복 지정할 수 있습니다. 다른 실제 카메라 영상도 YOLO 형식으로 라벨링해 `data.yaml`의 `val` 경로에 두면 같은 평가 스크립트로 비교할 수 있습니다.

```bash
# 미학습 환경에서 평가 전용 합성셋 생성: 모든 프레임이 val에만 저장됨
~/isaacsim/python.sh isaacpjt/scripts/generate_go2_person_dataset.py \
  --scene-usd /path/to/unseen_office.usd \
  --person-usd /path/to/alternate_person.usd \
  --person-spot 0,0 --person-spot 4,2 --floor-z 0 \
  --evaluation-only --count 300 \
  --output isaacpjt/data/go2_person_eval_office

# 기본 YOLO와 미세조정 YOLO를 동일한 미학습 도메인들에서 비교
~/.venvs/go2-person/bin/python isaacpjt/scripts/evaluate_go2_person_domains.py \
  --domain unseen_office=isaacpjt/data/go2_person_eval_office/data.yaml \
  --domain unseen_ward=isaacpjt/data/go2_person_eval_ward/data.yaml \
  --device 0
```

평가 스크립트는 각 도메인의 `val` split에 대해 Precision, Recall, mAP50, mAP50-95를 두 모델에 동일한 설정으로 계산하고 CSV/JSON 보고서를 저장합니다. `--base`와 `--fine-tuned`로 가중치 경로를 바꿀 수 있습니다. 결과 발표에는 도메인별 표와 대표적인 성공/실패 검출 화면을 함께 보여주고, 학습 데이터 수·평가 이미지 수·사람 에셋·씬을 명시하세요. 씬이나 에셋이 train과 평가에 함께 들어가면 일반화 성과로 해석할 수 없습니다.

3. 실제 Go2 실행에서 새 가중치를 명시합니다.

```bash
bash isaacpjt/scripts/launch_go2_light_map.sh
```

학습 가중치가 있으면 실행 스크립트가 자동으로 선택하며, 없으면 원래 `yolo11n.pt`로 되돌아간다는 경고를 출력합니다. 필요하면 `GO2_PERSON_WEIGHTS=/path/to/model.pt`, `GO2_PERSON_CONFIDENCE=0.35`, `GO2_PERSON_IMGSZ=640`으로 가중치/threshold/입력 크기를 지정할 수 있습니다.

병원 씬에는 생존자 3명을 기립, 옆으로 누움, 엎드림 포즈로 배치합니다. 누운 포즈는 캐릭터 에셋 전체를 회전해 근사하며, 자세를 바꾼 뒤에는 실행 중인 시뮬레이션을 종료하고 다시 실행해야 반영됩니다.

각 실행은 `/map`에 빈 맵을 먼저 발행한 뒤 LiDAR/Depth 입력으로 새 지도를 만듭니다. 정찰·지원 로봇의 360° LiDAR와 정찰 카메라 Depth를 합치며, 유효 범위(최대 12m) 안에서 측정된 벽 반사는 유지하고 무응답 빔은 최대 4m까지만 자유공간으로 표시해 초기 맵이 과도하게 넓어지는 것을 줄입니다. 기존 `latest` 결과와 감지 목록은 `ares_maps/previous_runs/`에 보관하며, RViz에서는 새 원시 맵과 `/costmap` 장애물 팽창 오버레이, 로봇 위치/카메라 시야각을 표시합니다. TF 좌표축은 기본 화면에서 꺼져 있어 좌표 프레임 표시가 탐색 화면을 가리지 않습니다.

시뮬레이션에는 정찰 Go2와 지원 Go2가 각각 생성됩니다. 지원 로봇은 `/robot2/camera/image_raw`, `/robot2/scan`, `/robot2/odom`을 발행하고, 정찰 로봇의 확정 감지 목록과 공유 `/map`을 사용해 조난자 근처의 안전 지점까지 이동합니다. RViz에는 지원 카메라, 위치/시야각, 접근 경로가 추가됩니다. 현재 구현은 시뮬레이션 안에서의 접근·정지까지만 수행하며, 보급품 투하 장치는 포함하지 않습니다. 통합 동작을 반영하려면 기존 Isaac Sim 실행을 종료한 뒤 `bash isaacpjt/scripts/launch_go2_light_map.sh`로 다시 시작하세요.

합성 검증 점수만으로 현장 성능이 보장되지는 않습니다. 먼저 별도 수집한 실제 카메라 영상(어두움/누움/가림)을 기준 가중치와 미세조정 가중치 양쪽에 적용해 재현율과 오검출을 비교하세요. 시뮬레이터의 조난자별 추가 조명은 제거했고, `run_go2_hospital_mapping.py --headlight-intensity 0`으로 카메라 헤드라이트가 없는 조건도 시험할 수 있습니다.
