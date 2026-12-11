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
