# ARES 병실 대형 화재 실험

저장소 루트에서 다음 명령으로 실행한다.

```bash
bash isaacpjt/scripts/launch_level3_fire.sh
bash isaacpjt/scripts/launch_level3_fire.sh --gui
```

기본 환경은 ~/isaacsim의 Isaac Sim 5.1이다. 다른 경로는 ISAAC_SIM_ROOT로 지정한다.
보고서는 시스템 Python의 NumPy와 Pillow를 사용한다. 영상 인코더는 ffmpeg를 쓰며
없으면 uv로 imageio-ffmpeg를 실행한다. GUI에서는 비교 이후에도 시뮬레이션이 계속되며 종료 후 영상이 인코딩된다.

## 동작 범위

기존 hospital_fire_disaster.usd를 열고 세션 레이어에서만 작업한다.
기존 FlowFire, SmokeCanopy, Lights를 두 조건에서 공통으로 비활성화한다.
병상 SM_HospitalBed_01b_141 매트리스 위의 화재 한 곳만 비교한다.
주행 런처를 실행하거나 원본 씬을 저장하지 않는다.
[Flow 사용 안내](https://docs.omniverse.nvidia.com/extensions/latest/ext_fluid-dynamics/using.html)에 따라
omni.flowusd를 활성화한다. [NVIDIA Extensions Samples Asset Pack](https://docs.omniverse.nvidia.com/usd/latest/usd_content_samples/downloadable_packs.html#extensions-samples-asset-pack)의
Flow/105.1/presets/Fire/WispyFire.usda에서
FlowSimulate, FlowOffscreen, FlowRender와 FlowEmitterSphere를 참조한다.
첫 실행 시 NVIDIA 아카이브에서 해당 파일만 범위 요청으로 내려받고 SHA-256 검증 후
isaacpjt/runs/level3/assets에 저장한다. 캐시가 있으면 재사용한다.
FlowEmitterPoint 하나에 바닥을 따라 이어지는 점과 12개의 접히는 곡면 형태로 분포한 방출점을 공급한다.
위로 갈수록 폭을 줄이고 좌우 경계의 온도와 상승 위상을 다르게 줘 끝이 말리도록 한다.
기본 복셀 크기는 0.012 m다. 모든 형상은 런타임에서 생성되며 텍스처나 영상이 필요하지 않다.
병원 미터 단위와 Z축 방향에 맞춰 중력과 색상, 방출 조건을 조정한다.
발광은 Flow 볼륨으로 렌더링하고 주변 반사광은 두 개의 변동 광원으로 보강한다.

bed_surface.py는 병상 로컬 좌표에서 Section1 삼각형의 상단을 1 cm 간격으로 읽는다.
불꽃의 시작점은 이 표면을 따르며 방출점을 갱신할 때마다 병상의 루트 변환을 적용한다.
처음 읽은 메시 형상은 고정된다. 개별 등받이 애니메이션, 열전도, 물질 소실 및 화재 확산은 모델링하지 않는다.
이전의 바닥 배치는 attach_to를 삭제하고 position을 [-13.35, 10.55, 0.24]로 지정하면 된다.

## 설정

기본 파일은 isaacpjt/config/level3_fire.json이다. 다른 파일은 --config에 절대 경로로 전달한다.

| 키 | 의미 |
|---|---|
| enabled | false이면 대조군만 실행한다. 이전 실행의 영상은 남는다. |
| attach_to | 기본 병상 USD 경로. 같은 SM_HospitalBed_01b 모델의 인스턴스만 지원한다. |
| position | Go2가 바라보는 목표점과 비부착 모드의 화원 중심 [x,y,z], m |
| rail_bounce | 난간을 비추는 보조 반사광 강도 |
| width_m, height_m | 방출기 배치 폭과 상승 높이 목표, m. 동적 화염 경계는 매 순간 달라진다. |
| ceiling_z | 연기층 위치 기준과 목표 높이 제한, m. 물리적 천장 충돌은 꺼져 있다. |
| smoke | 연기 생성 배율 |
| cell_m | 밀도 복셀 크기, 하한 0.012 m |
| max_blocks | RTX Flow 블록 예산 |
| light | 보조 광원 강도 |
| eye, target | 시험 카메라와 주시점의 월드 좌표. 화원 이동 시 함께 조절한다. |

## Go2 WispyFire 합성 학습 데이터

Isaac Sim이 설치된 환경에서 저장소 루트 기준으로 실행한다. 기본 실행은 세 월드 위치에서 각각 양성 240장과 음성 40장을 Go2 전방 RGB 카메라로 캡처한다.

```bash
python3 isaacpjt/scripts/generate_wispy_multisite_dataset.py
```

기본 런처는 `~/isaacsim/python.sh`이며 다른 설치 경로는 `ISAAC_SIM_ROOT`로 지정한다. 위치별 새 시뮬레이션은 Flow를 300프레임 예열한 뒤 캡처한다. 배경 소품은 화원과 카메라 사이 시야를 가리지 않도록 배치한다. 시험용 소량 생성은 별도 출력 경로를 지정한다.

```bash
python3 isaacpjt/scripts/generate_wispy_multisite_dataset.py \
  --count-per-site 12 --negative-count-per-site 4 --frames-per-view 2 \
  --output /tmp/wispy_multisite_pilot
```

최종 데이터는 `isaacpjt/runs/wispy_curriculum_multisite`에 저장된다. `images/`와 `labels/`는 YOLO segmentation 형식이고, `previews/`에는 마스크 오버레이, `frames.jsonl`에는 프레임별 위치·난이도·카메라 정보, `generation.json`에는 사이트별 집계가 기록된다. 각 위치는 별도 Isaac Sim 프로세스에서 렌더링하며 easy에서 hard로 거리·시점·조명·중립색 소품을 단계적으로 변화시킨다. 화염 없는 음성 프레임도 포함한다.

라벨은 통제된 어두운 장면에서 RGB의 주황/파랑 픽셀과 연결 성분으로 생성한 pseudo-label이며 수작업 정답 마스크가 아니다. 학습 전에 `previews/`를 검토하고, 실제 Go2 카메라의 별도 held-out 이미지로 성능을 평가해야 한다. 합성 데이터만으로 실제 환경의 인식 성능을 보장하지 않는다.

## 검증 방법

두 조건을 한 프로세스에서 순차 실행한다. 조건별 190회 준비 업데이트 후 정지 화면과 센서 배열을 저장한다.
다음 550회 업데이트 중 타임라인 증가량을 실제 경과 시간으로 나눠 RTF를 구한다.
CPU는 psutil 시스템 전체 평균이고 GPU와 VRAM은 nvidia-smi로 250 ms 간격으로 수집한 장치 전체 평균이다.
캐시와 그 밖의 프로세스 영향을 포함한다. 영상 저장 시간은 제외한다.

runs/level3 아래에 before와 after 각각 PNG, NPZ, JSON, CSV를 저장한다.
NPZ의 depth는 광축 방향 거리이고 lidar는 고정 PhysX 거리 센서 측정값이다.
이미지와 센서 배열 비교는 python3 isaacpjt/scripts/report_level3_fire.py로 반복할 수 있다.
화재 영상은 시뮬레이션 업데이트 3회당 한 장씩 총 100장을 20 fps로 인코딩한다.
이 측정으로 실제 연기 산란이나 Go2 주행 성능을 판단할 수 없다.

## 파일 구성

```text
.gitignore                               생성 결과 제외
docs/level3_fire.md                      사용법과 검증 조건
isaacpjt/
├── config/level3_fire.json              화원, 연기, 광원, 카메라 설정
├── scripts/
│   ├── fetch_wispy_fire.py              NVIDIA 프리셋 다운로드 및 검증
│   ├── level3_fire.py                   Flow 프리셋과 시각 효과 제어
│   ├── run_level3_fire.py               세션, 센서 및 성능 측정
│   ├── launch_level3_fire.sh            실행 및 MP4 인코딩
│   └── report_level3_fire.py            전후 센서 배열과 측정값 비교
└── runs/level3/                         생성 파일
    ├── before.png, after.png
    ├── before.npz, after.npz
    ├── before.json, after.json
    ├── before.csv, after.csv
    ├── fire000.png … fire099.png
    └── level3.mp4
```

## 성능 조절

단일 Flow 레이어에 화원과 상부 연기를 모으고 저정밀 밀도 및 속도 채널을 사용한다.
방출기와 조명 속성 갱신은 시뮬레이션 시간 기준 최대 30 Hz로 제한한다.
더 가벼운 설정을 시험하려면 cell_m을 0.05로 늘려 같은 비교를 반복한다.
max_blocks가 너무 작으면 볼륨이 잘릴 수 있다.

## 이전 바닥 배치에서의 화염 모양 검증

신규 화염과 기존 화염은 runs/fire_style/comparison.mp4에서 좌측 기존, 우측 신규 순서로 비교할 수 있다.
신규 영상은 runs/fire_style/wispy.mp4이며 640×480, 20 fps, 100프레임이다.
기존 Go2 YOLO 모델은 신규 영상 100장 중 99장에서 마스크를 출력했다.
얇은 불꽃과 불꽃 사이 배경은 분할 오차가 있다. 형상 변경 이후 성능 비교는 재측정하지 않았다.
기존에 저장한 열화상 녹화는 그대로 유지했다. 새 모양을 보려면 --preview 없이 launch_go2_thermal.sh를 실행한다.

## 2026-12-15 이전 화염 형상의 검증 결과

Isaac Sim 5.1 헤드리스, RTX 5080 Laptop GPU, 960×540, 기본 설정 한 곳.
전후 한 번씩 측정했으며 측정 구간은 각각 3.97초와 6.80초다.

| 지표 | 화재 끔 | 화재 켬 |
|---|---:|---:|
| 타임라인 RTF | 2.307 | 1.349 |
| 업데이트/초 | 138.42 | 80.91 |
| CPU | 22.8% | 16.9% |
| GPU | 98.0% | 76.6% |
| VRAM | 6020 MiB | 5494 MiB |
| GPU 표본 수 | 16 | 28 |

처리율이 약 42% 낮아졌다. CPU·GPU 평균 사용률 및 VRAM 감소에는 처리율과 초기 로딩,
캐시 상태의 영향이 섞일 수 있어 효과 자체의 자원 절감량으로 해석할 수 없다.
추가 화원은 배치하지 않았다.

동일 시점의 고정 카메라 전후 한 쌍에서 RGB 채널 평균 절대 차이는 34.21/255였다.
Depth 518400개와 PhysX LiDAR 수평 거리 720개의 최대 절대 차이는 각각 0 m였다.
영상은 960×540, 20 fps, 100프레임 전체 디코딩을 확인했다.
Go2 임무, ROS 센서 경로, RTX LiDAR, YOLO, Nav2, SLAM 및 GUI 모드는 이번 실험에서 실행하지 않았다.
