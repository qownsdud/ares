# Go2 전방 카메라와 합성 열화상 단일 병상 테스트

저장소 루트에서 아래 명령을 실행한다.

```bash
# Isaac Sim에서 받은 RGB로 실시간 분할 및 온도 표시
bash isaacpjt/scripts/launch_go2_thermal.sh

# 100프레임 녹화와 검사
bash isaacpjt/scripts/launch_go2_thermal.sh --frames 100 --record
~/.venvs/go2-person/bin/python isaacpjt/scripts/verify_go2_thermal.py

# 저장된 영상을 두 창에서 반복 재생
bash isaacpjt/scripts/launch_go2_thermal.sh --preview
```

Q 또는 Esc로 두 창을 닫는다. 창 없이 검사하려면 녹화 명령에 --headless를 추가한다.
--replay는 학습 데이터 수집 때 확보한 RGB에 모델을 다시 실행한다.
--preview는 녹화된 MP4를 재생하며 Isaac Sim과 모델을 다시 실행할 필요가 없다.

기본 경로는 ~/isaacsim과 ~/.venvs/go2-person/bin/python이다.
ISAAC_SIM_ROOT와 GO2_PERSON_PYTHON으로 바꿀 수 있다. 첫 실행 시 전용 가중치가 없으면
WispyFire 병상 화면을 수집하고 YOLO11n-seg로 학습한다. 초기 프리셋과 모델 다운로드에
인터넷이 필요하다. 녹화에는 ffmpeg 또는 uv와 imageio-ffmpeg를 사용한다.

## 병원 순찰 WispyFire 평가

Isaac Sim에서 Go2를 주행시키고 어두운·중간·밝은 구역에 실제 WispyFire를 각각 두 개 배치한다.
100 epoch 체크포인트를 CUDA에서 실행하고 10 렌더 프레임마다 Go2 전방 RGB 분할과 마스크 기반
합성 열화상을 저장한다.

```bash
~/isaacsim/python.sh isaacpjt/scripts/run_go2_hospital_disaster.py \
  --wispy-fire-eval --eval-frames 2500 --eval-stride 10
```

가중치, 출력 폴더와 프레임 설정은 `--fire-model`, `--fire-eval-output`, `--eval-frames`,
`--eval-stride`로 바꿀 수 있다. 기본 출력은 `isaacpjt/runs/wispy_hospital_eval/`이다.
폴더가 이미 있으면 덮어쓰지 않으므로 새 `--fire-eval-output`을 지정한다. `frame_*.png`는
RGB와 열화상을 나란히 표시하고, `frames.csv`, `summary.json`, `confusion_matrix.csv`는
샘플별 검출과 혼동 행렬을 기록한다. 현재 정답 기준은 화원 위치·카메라 수평 시야각·8m 범위이며
가림(occlusion)은 판정하지 않는다. 그러므로 이 혼동 행렬은 실제 객체별 정답 라벨을 이용한
독립 성능 인증이 아니다. 열화상은 센서 측정이 아닌 검출 마스크 기반 합성 영상이다.

## WispyFire 라벨 검토 파일럿

새 병원 데이터의 라벨 후보를 사람이 검토하려면 작은 조명·시점 파일럿을 먼저 캡처한다.
어두운 조건은 씬 조명을 끄고 화염의 국소 광원만 유지하며, 어려운 조건은 USD 씬의 기존 조명을 복원한다.
어두운 캡처에서도 비조명 배경 형상이 남을 수 있으므로 이미지로 확인한다.
Flow 확장을 씬 로드 전에 활성화하고 Go2를 병원 평가와 같은 articulation 경로로 초기화해 RGB에 실제 화염이 렌더링되도록 한다.

```bash
~/isaacsim/python.sh isaacpjt/scripts/capture_wispy_fire_label_pilot.py
```

결과는 `isaacpjt/runs/wispy_fire_label_pilot_<timestamp>/`에 저장된다.
`rgb/`, `proposal_masks/`, `overlays/`에는 난이도별 원본, 점 기하 투영으로 만든 마스크 후보,
그리고 검토 오버레이가 들어간다. 이 마스크는 Flow 화염의 검증된 정답 분할이 아니므로
사람이 RGB와 대조해 승인하기 전에는 병합·학습에 사용하지 않는다. 조건과 라벨 상태는
`pilot.json`에 기록된다.

## 주행 중 RGB 화염 인식 시험 표적

Go2 ROS 카메라에서 검출 모델을 확인하려면 별도 터미널에서 다음처럼 실행한다.
`--fire-test`는 Go2 시작 경로 바닥(z=0.14m, x=0.80~2.45m, y=0.90~1.55m)에 실제
FlowEmitterSphere 8개를 배치한다. 사진이나 카드형 표적은 사용하지 않는다. `--full-scene`
에서 RTX Flow 렌더링을 활성화하고 기존 병원 Flow 화염도 유지한다. 카메라 프레임은
`/go2/camera/image_raw`로 발행된다. Flow가 포함되는 Viewport render product를 RGB 토픽에
사용하며, 시험 중 Isaac Sim 화면은 Go2 전방 카메라 시점으로 따라간다. 일반 실행의 추적
뷰와 RGB 발행 경로는 변경하지 않는다.

```bash
cd ~/ares
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=101 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
~/isaacsim/python.sh isaacpjt/scripts/run_go2_hospital_mapping.py \
  --full-scene --fire-test --no-people
```

## 무작위 복도 WispyFire 및 RQT 통합 보기

저장소 루트에서 아래 스크립트 하나로 Isaac Sim, RGB 기반 합성 열화상 노드, RQT를 실행한다.
복도에서 어두움·중간·밝음으로 추정한 세 위치 구역에 WispyFire를 각각 두 개 무작위 배치한다.
최근 100-epoch 학습 체크포인트를 기본 사용한다. 위치는 실행 로그에 출력되며, `FIRE_SEED`를
지정하면 재현할 수 있다. 난이도 구역은 기존 stage
조명 위치를 기준으로 한 공간상의 근사이며 lux를 측정한 분류는 아니다. 기존 stage 조명은 변경하지
않고, 혼동을 줄이기 위해 원래 Flow 화염만 숨긴다. WispyFire 테스트 모드는 Go2의 기존 탐색 정책이나
`/cmd_vel`, `/robot2/cmd_vel` 입력을 덮어쓰지 않는다. 로봇 이동에는 기존 탐색/제어 노드가 실행 중이어야
한다. 로봇 헤드라이트도 꺼 stage
조명을 보존한다. Isaac Sim에는 로봇 두 대를 보는 추적 뷰와 불꽃 렌더링용 Go2 RGB 카메라 뷰를
별도 창으로 연다. RQT도 RGB(`/go2/camera/image_raw`)와 합성 열화상(`/go2/thermal/image_raw`)을
각각 별도 창으로 표시한다. 열화상은 센서 측정이 아닌 RGB 검출 마스크 기반이다.

```bash
bash isaacpjt/scripts/launch_wispy_fire_corridor.sh
```

VS Code에서 클릭 실행하려면 `Ctrl+Shift+P` → `Tasks: Run Task` → `Run WispyFire corridor demo`를 선택한다.
이 task는 저장소 루트를 기준으로 위 스크립트를 실행하므로 홈 디렉터리에서 상대 경로가 깨지지 않는다.
RQT 창 중 하나를 닫거나 Ctrl+C를 누르면 Isaac Sim과 열화상 노드도 종료한다. Isaac Sim, Python, 모델
경로는 `ISAAC_SIM_ROOT`, `GO2_PERSON_PYTHON`, `GO2_FIRE_MODEL`로 바꿀 수 있다. 재현 가능한
배치 예: `FIRE_SEED=42 bash isaacpjt/scripts/launch_wispy_fire_corridor.sh`.
ROS 2 Jazzy와 `rqt_image_view`가 설치되어 있어야 한다.
현재 `go2-person` 가상환경의 PyTorch는 CPU 빌드이므로 열화상 모델 추론은 CPU에서 실행된다.

## 구성

- render_go2_thermal.py에서 기존 병원 장면의 세션 레이어에 Go2를 고정한다.
  위치는 x=-12.90 m, y=9.02 m다. 기존 level3_fire.json의 화원 중심을 향하도록 회전한다.
  front_camera에 수직으로 24도 올린 시험용 광각 RGB 카메라를 붙인다.
  640×480 RGB 프레임을 파이프로 넘기며 주행과 ROS 토픽은 사용하지 않는다.
- train_go2_thermal.py는 같은 시점의 불꽃 RGB 색상으로 자동 라벨을 만든다.
  화재 64장과 무화재 1장으로 학습하고 화재 12장으로 확인한다.
  무화재 화면은 학습과 유사한 대조군이다. 독립적인 탐지 정확도 평가는 아니다.
- go2_thermal.py는 신뢰도 0.35 이상인 fire 마스크들의 합집합에서 RGB 조건(R>148, R−B>90, G>35)을 만족하는 픽셀만 사용한다. 이 조건은 어두운 난간과 배경을 제외하기 위한 장면별 근사다.
  flame_field.py에서 높이와 행별 상대 반경에 따른 가우시안 분포를 RGB 강도로 보정한다.
  행 경계를 평활화한 뒤에도 온도 계산 영역은 원래 분할 마스크로 제한한다.
  온도 범위 22~1000°C는 표시용이다. 실제 측정값 또는 Flow 복셀 온도로 해석할 수 없다.
  불꽃 끝을 놓치거나 병상 일부를 포함하는 분할 오차가 열화상에도 그대로 반영된다.

## 출력

isaacpjt/runs/bed_thermal/에 저장된다. 녹화 파일명은 다음 실행에서 재사용한다.

- thermal.mp4는 20 fps 비교 영상이다. 재생 속도와 추론 속도는 다를 수 있다.
- pair000.png와 thermal000.png는 나란히 배치한 화면과 열화상 창이다.
- frame000.npz의 bgr, mask, celsius, heat는 동일 프레임의 영상과 계산 결과다.
  celsius는 float32이고 마스크 바깥은 NaN이다. heat의 배경은 검정이다.
- off_check.png는 검증 스크립트가 저장한 무화재 대조 화면이다.
- render.log는 실시간 렌더링 로그다.
