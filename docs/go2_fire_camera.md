# Go2 화염 카메라 단독 테스트

저장소 루트에서 실행한다.

```bash
bash isaacpjt/scripts/launch_go2_fire_test.sh --frames 24
```

기존 사람 테스트의 Isaac Sim 5.1과 Ultralytics Python 환경을 사용한다.
기본 경로는 각각 `~/isaacsim`, `~/.venvs/go2-person/bin/python`이며
`ISAAC_SIM_ROOT`, `GO2_PERSON_PYTHON`으로 변경할 수 있다.
첫 실행 시 모델이 없으면 Flow 영상 76장을 렌더링하고 YOLO11n-seg를 내려받아
64장으로 학습하고 12장으로 검증한다. 어두운 배경에서 적색과 청색의 차이가 큰
최대 영역을 자동 라벨로 사용한다. 이후 `isaacpjt/runs/flow_seg/weights/best.pt`를 재사용한다.

병원 USD에서 LobbyHearth 화원 하나를 구성하는 세 개의 Flow 구형 방출기와
시뮬레이션, 렌더 설정만 참조한다. 화원 중심은 월드 x=2.35 m에 두고
Go2 전방 카메라에서 640×480 RGB를 저장한다.

추론 시 YOLO 마스크 내부 각 픽셀의 상대 높이와 행별 중심으로부터의 거리에
가우시안 분포를 적용하고 RGB로 강도를 보정한다. 22~1000°C는 합성용 범위다.
Flow 복셀의 온도나 실제 열복사 측정값으로 해석할 수 없다.

`isaacpjt/runs/flow_camera/`에 결과가 저장된다. 같은 번호는 재실행 시 덮어쓴다.

- `preview.gif`, `panel0.png` — 중앙을 자른 RGB, 분할 오버레이, Inferno 비교
- `rgb0.png`, `mask0.png` — 전체 전방 영상과 YOLO 분할 마스크
- `celsius0.npy` — 480×640 float32 합성 섭씨 배열. 마스크 밖은 NaN
