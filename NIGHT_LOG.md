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
