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
