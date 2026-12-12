# int4 밤샘 기록 (2026-12-12 밤)

목표: 팀원 test1 스택(mixed_74k·지도·자율 탐색·YOLO)에 로봇 2대 + 관제·웹을 붙여 전체 흐름을 자동으로 돌린다.

## 단계별 결과

### 0) 보고서 정리
- `20261212_131001_stop_compare/raw/` 는 전체 화면 녹화라 다른 창이 찍혀 있었다. 여기서 온 것 2개를 보고서에서 뺐다:
  `cmp_stop_4vs5.mp4`(영상), `stop_scene.jpg`(그 영상의 정지 화면).
- 덧붙여 `web4_end.jpg` 는 이벤트 창에 개인 폴더 경로가 보여 아래쪽을 잘라 다시 만들었다.
- 남은 영상 5개의 첫·중간·끝 프레임과 사진을 눈으로 확인: 터미널·채팅·브라우저 탭이 찍힌 것 없음.

### 1) 브랜치
- `feature/int4-test1-2robots` = test1 `fc440aa` + main `e710e6a` 의 `src/`, `ui_web/` (그대로, 수정 없음).
- 두 브랜치에 다 있고 내용이 다른 파일 → 모두 test1 것을 남김:
  `.gitignore`, `README.md`, `isaacpjt/scenes/hospital_fire_disaster.usd`, `isaacpjt/scripts/build_hospital_disaster.py`,
  `isaacpjt/scripts/go2_walk_run.py`, `isaacpjt/scripts/run_go2_hospital_disaster.py`, `isaacpjt/scripts/view_hospital_disaster.py`
- `.gitignore` 에는 웹 빌드 폴더(`node_modules/`, `dist/`) 제외 줄만 덧붙였다.
- 빌드: `colcon build` 5 패키지 성공, `npm ci && npm run build` 성공.

### 자동으로 고른 결정 (이유)
| 결정 | 이유 |
|---|---|
| 화면 캡처(x11grab) 대신 Isaac 뷰포트 렌더를 파일로, 웹은 헤드리스 크롬으로 녹화 | 화면을 잠가도 되고 다른 창이 찍힐 수 없다 |
| 기준선은 `fc440aa` 를 따로 꺼낸 폴더(`~/ares-int4-baseline`)에서 실행 | test1 매퍼가 저장소의 `ares_maps/` 를 덮어쓴다 |
| `--no-rviz` 로 실행 | 이 노트북에 rviz2 가 없다 (시스템 패키지 설치는 하지 않음) |
| test1 노드는 복사하지 않고 불러와서 상속 (`int4/t1_nodes.py`, `int4/sim_2robots.py`) | 원본을 고치지 않고, 팀원이 원본을 바꾸면 그대로 따라온다 |
| robot2 기지 (7.0, -1.0) | test1 저장 지도에서 robot1 출발점과 떨어진 넓은 곳 |
| robot1 의 기지 복귀 · 비켜서기도 Nav2 | test1 탐색기는 '지정한 곳으로 가기' 기능이 없다 |
| 넘어지면 출발점이 아니라 그 자리에서 다시 세움 | 출발점으로 순간 이동하면 임무가 처음부터 꼬인다 (`--fall-reset spawn` 으로 원본 방식) |
| 탐색기가 멈춰 있는 동안 '막힘 · 시간 초과' 시계도 멈춤 | 안 그러면 관제가 세운 15초 동안 목표를 '막힌 곳' 으로 버린다 |

### 2) 기준선 (test1 그대로, 로봇 1대)
| 조건 | 시간 | RTF 평균 (최저) | GPU 메모리 | GPU 사용 | 최고 온도 | CPU | 
|---|---|---|---|---|---|---|
| 전체 (창 + 매퍼·탐색·YOLO, `--no-rviz`) | 248 s | 1.03 (0.84) | 5.0 GB | 91% | 76°C | 38% |
| 시뮬만 | 43 s | 1.00 (0.97) | 5.0 GB | 95% | 68°C | 27% |
| 시뮬만 `--no-rgb` | 43 s | 0.99 (0.97) | 5.0 GB | 95% | 67°C | 27% |
| 시뮬만 `--no-lidar` | 43 s | 1.03 (1.02) | 4.9 GB | 97% | 65°C | 24% |
- 넘어짐 0번, `/map` 나옴. `/detected_people`: 배치한 3명 중 2명 (5.5, 3.2) 은 5분 동안 못 찾음 (robot1 이 x = -10 ~ 3.5 만 돌았다).
- RTF 가 1.0 근처에서 막힌 값이라 카메라·라이다를 꺼도 차이가 안 보인다 (화면 주사율 제한으로 보임).
- 처음 켤 때 병원 재질을 컴파일하느라 약 4분 걸렸다. 두 번째부터는 1분 안쪽.

### 3) 로봇 2대
- RTX 라이다 2대 + robot1 카메라: 서 있을 때 RTF 1.0, 걸으면서 녹화까지 하면 0.89 (최저 0.80), GPU 5.4 GB, 64°C, 넘어짐 0번 → robot2 도 RTX 라이다 유지.
- `int4/tools/walk_test.py`: 두 로봇에 다른 명령을 동시에 줘도 각자 따른다. 제자리 회전 0.9 → 0.78, 느린 걸음 0.4 → 0.38 m/s (mixed_74k 는 우리 int3 정책과 달리 둘 다 된다).
- 토픽: clock·tf·odom 47 Hz, 라이다 9.4 Hz, 깊이 11.6 Hz, RGB 6.4 Hz, 시각 차이 0.02 s.
