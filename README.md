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
