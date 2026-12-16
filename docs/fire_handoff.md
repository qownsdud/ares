# ARES 병상 화염 적용 안내

기준 커밋은 `7e55909`(화염 에셋 개선 및 요구조자 열화상 인식 구현)입니다. 기존 ARES 병원 프로젝트와 Isaac Sim 5.1이 있는 환경을 기준으로 합니다.

**화염만 통합할 때는 아래 4개 파일을 적용하세요.** 병상 표면에서 NVIDIA Flow 화염이 발생하도록 실행 중에 생성합니다. 병원 USD를 그대로 열거나 프리셋 하나만 복사하면 새 효과가 나타나지 않습니다.

| 저장소 기준 경로 | 역할 |
|---|---|
| `isaacpjt/config/level3_fire.json` | 대상 병상, 화염 크기, 연기, 조명, 활성화 설정 |
| `isaacpjt/scripts/level3_fire.py` | Flow 방출기, 화염과 연기, 조명 생성 및 갱신 |
| `isaacpjt/scripts/bed_surface.py` | 매트리스 표면을 찾아 방출점 배치 |
| `isaacpjt/scripts/fetch_wispy_fire.py` | NVIDIA WispyFire 프리셋 다운로드 및 SHA-256 검증 |

## 먼저 병실에서 확인하기

독립 실행에는 같은 scripts 폴더의 `launch_level3_fire.sh`, `run_level3_fire.py`, `report_level3_fire.py`도 필요합니다. 첨부 ZIP에는 위 4개와 실행용 3개가 들어 있습니다. 기준 커밋이 이미 반영된 팀원은 파일 복사를 건너뛰고 실행하면 됩니다. ZIP을 사용한다면 별도 폴더에 풀고 로컬 수정 사항을 비교한 뒤 ARES 루트에 경로를 유지해 병합하세요. 기존 `isaacpjt/scenes/hospital_fire_disaster.usd`와 참조 에셋은 그대로 사용합니다.

저장소 루트에서 실행합니다.

```bash
bash isaacpjt/scripts/launch_level3_fire.sh --gui
```

- Isaac Sim 기본 설치 위치는 `~/isaacsim`입니다. 다르면 실행 전에 `export ISAAC_SIM_ROOT=/실제/설치경로`로 지정하세요. RTX와 `omni.flowusd`가 필요합니다. 성능 기록에는 nvidia-smi와 Isaac Python의 psutil, 결과 처리에는 시스템 Python의 NumPy, Pillow 및 ffmpeg 또는 uv가 필요합니다.
- 첫 실행은 인터넷 연결이 필요합니다. 프리셋 캐시는 `isaacpjt/runs/level3/assets/WispyFire.usda`입니다. 다운로드가 막힌 환경에서는 같은 버전의 검증된 캐시를 이 경로에 놓으세요.
- 처음에는 화재가 없는 기준 장면을 측정합니다. 이후 병상 위에 화염과 연기가 보이고 Stage에 `/World/ARESLevel3`가 생성되면 적용된 상태입니다. GUI를 닫으면 결과 처리가 이어집니다. 창 없이 실행하려면 `--gui`를 빼세요.
- 결과는 `isaacpjt/runs/level3/`의 `before.png`, `after.png`, `level3.mp4`에서 확인합니다. 재실행하면 같은 이름의 결과를 덮어씁니다.

## 기존 임무 실행 코드에 붙이기

독립 실행기는 별도 시험용입니다. 기존 임무 런처에는 자동 반영되지 않습니다. `run_level3_fire.py`의 초기화와 갱신 부분만 참고하세요. 새 SimulationApp을 띄우거나 병원 씬을 다시 열 필요가 없습니다.

1. 현재 스테이지가 로드된 후 `isaacpjt/scripts`를 Python 모듈 검색 경로에 포함하고 `level3_fire.json`을 읽습니다. enabled가 false이면 초기화와 갱신 모두 건너뜁니다.
2. `omni.flowusd`를 활성화하고 세션 레이어에서 `Level3Fire(stage, cfg)`를 한 번만 생성합니다. 독립 실행기는 중복을 피하려고 `/World/Disaster` 아래 FlowFire, SmokeCanopy, Lights를 비활성화합니다. 본 임무에서는 다른 조명까지 꺼지지 않도록 기존 효과와 겹치는 항목만 확인하세요.
3. 기존 시뮬레이션 업데이트 루프에서 `fire.update(timeline.get_current_time())`를 호출합니다. 기존 물리 스텝과 렌더 호출은 유지하세요. 원본 USD를 저장하거나 로봇, Nav2, SLAM, RL 정책을 수정할 필요가 없습니다.

## 배치 변경 및 문제 확인

기본 대상은 `/World/Hospital/SM_HospitalBed_01b_141`입니다. 다른 병상으로 옮길 때는 JSON의 `attach_to`를 변경하세요. 동일한 모델로 하위에 `SM_HospitalBed_01b/Section1` 메시가 있어야 합니다. 부착 모드에서는 `position`만 바꿔도 불이 이동하지 않습니다. 시험 카메라의 `eye`, `target`과 Go2 주시점 `position`도 맞춰 주세요.

기본 폭은 1.92 m, 목표 높이는 1.74 m, 연기 배율은 1.0입니다. `width_m`, `height_m`, `smoke`를 조정하고 다시 실행하세요. 우선 병상 한 곳으로 성능을 확인하세요. 시각 효과만으로 열 피해, 위험 구역이나 경로 변경이 자동 적용되지는 않습니다.

## 선택 사항 — Go2 합성 열화상

이 단계는 화염 전용 ZIP에 포함되지 않습니다. 기준 커밋 전체와 Go2 에셋, Ultralytics 환경이 있는 경우에만 실행하세요. `GO2_PERSON_PYTHON` 기본값은 `~/.venvs/go2-person/bin/python`입니다. 화염 분할 가중치가 없으면 첫 실행 시 렌더링과 학습이 진행됩니다.

```bash
# 서 있는 사람과 화염을 실시간으로 확인
bash isaacpjt/scripts/launch_bedside_person.sh

# 네 가지 자세를 촬영하고 비교 이미지 생성
bash isaacpjt/scripts/launch_pose_postures.sh
```

자세한 내용은 [화재 시험 설명](level3_fire.md)과 전체 저장소의 `docs/bedside_person.md`를 참고하세요.
