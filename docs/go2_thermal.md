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
