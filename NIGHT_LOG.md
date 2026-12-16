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
| robot2 기지 (8.0, -1.6) | 처음 (7.0, -1.0) 은 robot1 이 지나는 통로 옆이라 서로 15초씩 기다렸다 → 로비 구석으로 |
| robot2 라이다는 가벼운 가상 2D (`--lidar2 ray`) | 전체를 켜고 RTX 2대로 돌리니 RTF 0.76 (기준 0.8 아래) → 0.82 |
| 사람 위치를 바꿔 반복 (무작위 시드 대신) | 씬과 탐색기에 시드가 없다. 배치 4종으로 대신했다 |
| 탐색 범위를 건물 안 (x -11.5 ~ 9.0, y -2.2 ~ 9.5) 으로 좁힘 | 씬이 먼 벽을 지워 건물 밖으로 나가고, 서쪽 구석 잔해에 몸이 끼었다 |
| robot1 이 10초 못 움직이면 몸을 뒤 · 옆으로 빼는 동작 | 끼이면 사람이 손대지 않는 한 끝나지 않는다 |
| Isaac 과 웹을 나란히 붙인 영상은 1920x540 | 720p 로 줄이면 웹 글씨를 읽을 수 없다 |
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

### 4) robot1 정찰
- 관제 없이 4분 (`exp2`): 배치한 3명 모두 찾음, 넘어짐 0, 끼임 0, 60초에 멈춤 → 재개 됨. RTF 0.83 (최저 0.66).
- robot2 가 서 있는 자리에 벽으로 찍힌 칸 0개 (빈칸 254) → 반경 0.5 m 필터가 맞게 동작.
- TF: 부모가 둘인 프레임 없음 (그림 `tf_tree.png`).
- 영상 속 지도는 바닥 점 필터를 넣기 전 것이다.
### 5) robot2 지원 이동
- robot1 이 탐색하는 동안 그 지도로 이동: (2.0,-1.5) 11 s, (-4.5,-1.5) 14 s, (4.6,6.8) 42 s, 기지 25 s → 4/4 도착, 오차 0.33 ~ 0.38 m.
- robot1 이 지나간 빈 자리 438곳 가운데 robot2 지도에 벽으로 남은 곳 0.
### 6) 관제 · 웹
- 지도 · 두 로봇 · 궤적 · 요구조자가 웹에서 제자리에 나온다. 첫 지도가 온 뒤 [출동] 이 된다.
- 웹 지도가 첫 장에서 멈추던 문제: 웹은 `map_load_time` 이 같으면 같은 지도로 본다 → 중계에서 시각을 넣었다 (웹 코드는 그대로).
- 웹용 지도는 5초 간격, 넓이가 1 m2 넘게 바뀌었을 때만 보낸다. rosbridge 에 무리 없음.
- [지원] · [취소] 버튼을 직접 누르는 것은 오늘 밤 시험하지 않았다 (모두 15초 자동 지원).
### 7) 전체 시나리오
| 주행 | 끝난 상태 | 찾은 사람 | 잘못 찾음 | 지원 성공 | 걸린 시간 (시뮬) | 넘어짐 | 끼임 (10초 넘게 못 움직임) | 관제 양보 · 대기 | 프로세스 재시작 | RTF 평균 (최저) |
|---|---|---|---|---|---|---|---|---|---|---|
| run5d | COMPLETED | 3/3 | 1 | 4/4 | 318 s | 0 | 1 | 1 | 0 | 0.82 (0.72) |
| run6 | COMPLETED | 3/3 | 0 | 3/3 | 365 s | 0 | 0 | 4 | 0 | 0.82 (0.70) |
| run7 | COMPLETED | 3/3 | 0 | 3/3 | 238 s | 0 | 0 | 1 | 0 | 0.82 (0.73) |
| run8 | COMPLETED | 3/3 | 0 | 3/3 | 268 s | 0 | 1 | 1 | 0 | 0.82 (0.72) |

위 4번이 **최종 코드**다: 12명 중 12명 발견, 잘못 찾음 1 (휠체어), 지원 13/13, 넘어짐 0, 수동 개입 0.
사람 자리: run5d (-9.6,-0.9)(1.3,-1.5)(6.7,6.0) / run6 (-2.1,-1.4)(4.8,7.5)(8.1,3.8) / run7 (-6.3,-1.8)(1.6,4.2)(9.0,-0.8) / run8 (0,0.8)(5.5,3.2)(-4,-0.5).
'끼임' 은 10초 동안 0.3 m 안에 머문 횟수로, 모두 스스로 빠져나왔다. run6 에서는 위 기준에 안 잡혔지만 몸 빼기가 3번 돌았다.

고치는 중의 주행 (코드가 매번 달라서 위와 합쳐 비율을 내면 안 된다):

| 주행 | 끝난 상태 | 찾은 사람 | 잘못 찾음 | 지원 성공 | 걸린 시간 (시뮬) | 넘어짐 | 끼임 (10초 넘게 못 움직임) | 관제 양보 · 대기 | 프로세스 재시작 | RTF 평균 (최저) |
|---|---|---|---|---|---|---|---|---|---|---|
| run0 | COMPLETED | 2/3 | 3 | 5/5 | 227 s | 1 | 1 | 7 | 0 | 0.76 (0.67) |
| run1 | 못 끝냄 | 3/3 | 0 | 0/3 | 0 s | 0 | 0 | 0 | 0 | 0.85 (0.74) |
| run2 | COMPLETED | 3/3 | 0 | 2/3 | 296 s | 0 | 6 | 12 | 0 | 0.83 (0.71) |
| run3 | COMPLETED | 3/3 | 0 | 2/3 | 289 s | 0 | 14 | 3 | 0 | 0.82 (0.69) |
| run4 | COMPLETED | 3/3 | 0 | 3/3 | 241 s | 0 | 0 | 5 | 0 | 0.81 (0.70) |
| run5 | 못 끝냄 | 3/3 | 1 | 4/4 | 0 s | 0 | 2 | 2 | 0 | 0.84 (0.71) |
| run5b | 못 끝냄 | 2/3 | 1 | 2/3 | 0 s | 0 | 0 | 8 | 0 | 0.82 (0.72) |
| run5c | COMPLETED | 2/3 | 0 | 2/2 | 228 s | 0 | 0 | 0 | 0 | 0.82 (0.67) |

run1, run5, run5b 는 원인을 확인한 뒤 내가 일찍 껐다.

| 문제 | 원인 | 고친 방법 |
|---|---|---|
| run0: 로봇이 사람으로 3번 잡힘 | YOLO 가 robot2 를 사람으로 봄 | robot2 둘레 1 m 에서 본 것은 세지 않음 |
| run0: 걷다 멈출 때 넘어짐 | 원본은 명령이 0 이 되면 곧바로 정책을 끄고 자세를 고정 | 몸이 멈출 때까지 정책이 걷게 둠 |
| run1: robot2 가 뒷걸음으로 지도 밖까지 감 | 길을 못 찾을 때마다 후진하는 복구 동작 | 길이 없으면 후진하지 않고 기다렸다 다시 |
| run2: 안 본 곳이 남았는데 탐색 끝 | test1 A* 한도 6만 칸이 먼 길에서 모자람 | 한도 40만 칸 |
| run2, run3: 지원 실패 | 정차 위치가 가구 틈 (20 ~ 50 cm) | 몸이 들어가는 가장 가까운 자리로 바꿈 |
| run5: 서쪽 구석에서 끼임 | 벽 바깥 잔해 지대로 들어감 | 탐색 범위를 좁히고 몸 빼기 동작 추가 |
| run5b: 로봇 둘 다 길 없음 | 걸을 때 몸이 기울어 라이다가 먼 바닥을 맞힘 → 긴 가짜 벽 | 점마다 실제 높이를 계산해 바닥 점 제거 |
| run5c: 1명 놓침 | 외톨이 벽 점이 부풀려져 남쪽 통로가 막힘 | 4칸 이하 점 제거, 두세 번만 본 사람은 다시 보러 감 |

가짜 벽과 A* 한도는 test1 원본에도 있는 성질이라 팀에 알리면 좋겠다 (원본은 고치지 않았다).

### 8) 영상
개인 저장소 Release (비공개, 로그인 필요): https://github.com/YunYeong89/rokey-project2-test/releases/tag/int4-night-20261212

| 파일 | 내용 |
|---|---|
| [01_baseline_1robot.mp4](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-night-20261212/01_baseline_1robot.mp4) | test1 그대로 로봇 1대 (1분 40초) |
| [02_two_robots_walk.mp4](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-night-20261212/02_two_robots_walk.mp4) | 로봇 2대가 서로 다른 명령으로 걷기 |
| [03_robot1_explore_map.mp4](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-night-20261212/03_robot1_explore_map.mp4) | robot1 자율 탐색 + 만들어지는 지도 |
| [04_robot2_nav2_on_map.mp4](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-night-20261212/04_robot2_nav2_on_map.mp4) | robot1 이 만드는 지도로 robot2 이동 (목표 4곳) |
| [05_full_scenario_run8.mp4](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-night-20261212/05_full_scenario_run8.mp4) | 전체 시나리오, 처음 배치: Isaac + 웹 |
| [05_full_scenario_run7.mp4](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-night-20261212/05_full_scenario_run7.mp4) | 전체 시나리오, 배치 4 (가장 빠름, 238초) |
| [05_full_scenario_run6.mp4](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-night-20261212/05_full_scenario_run6.mp4) | 전체 시나리오, 배치 3 |
| [05_full_scenario_run5d.mp4](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-night-20261212/05_full_scenario_run5d.mp4) | 전체 시나리오, 배치 2 (휠체어를 잘못 잡은 것 1건 포함) |
| [06_problem_fall_on_stop.mp4](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-night-20261212/06_problem_fall_on_stop.mp4) | 문제: 걷다 멈출 때 넘어짐 |
| [06_problem_goal_in_narrow_gap.mp4](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-night-20261212/06_problem_goal_in_narrow_gap.mp4) | 문제: 정차 위치가 가구 틈이라 지원 실패 (2배속) |
| [06_problem_stuck_on_debris.mp4](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-night-20261212/06_problem_stuck_on_debris.mp4) | 문제: 서쪽 구석 잔해에 끼임 (2배속) |
| [06_problem_phantom_wall.mp4](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-night-20261212/06_problem_phantom_wall.mp4) | 문제: 가짜 벽이 통로를 막음 (3배속) |
| [web_candidate.png](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-night-20261212/web_candidate.png) | 웹: 후보 창 |
| [web_map_end.png](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-night-20261212/web_map_end.png) | 웹: 임무 완료 화면 지도 |
| [tf_tree.png](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-night-20261212/tf_tree.png) | TF 트리 |
### 확인해 주세요
1. 휠체어를 사람으로 잡는 일이 있다. 신뢰도 기준을 올리면 줄지만 진짜 사람도 신뢰도 0.48 로 잡힌 적이 있어 (run6) 올리지 않았다.
2. 웹에서 [지원] · [취소] 를 직접 눌러 보기.
3. 제한 시간 600초는 시험용이다. 최종 코드의 완주 시간은 238 ~ 365초라 원본 180초로는 모자란다.
4. robot2 를 RTX 라이다로 되돌릴지 (RTF 0.76).
5. 바닥 점 필터와 A* 한도를 test1 원본에 넣을지 팀장과 상의.
6. 원격 브랜치 정리 (삭제) 는 허락받은 적이 없어 하지 않았다.

### 커밋
- `e68dd79` fix(int4): 라이다 바닥 점 · 외톨이 점 제거 (가짜 벽), 걸림 탈출, 두세 번만 본 사람 다시 확인
- `241b8cf` fix(int4): 웹 지도가 처음 한 장에서 멈추던 문제 (map_load_time), 웹용 지도는 바뀔 때만
- `71c863f` feat(int4): 전체 시나리오 첫 성공 (3명 발견 · 3명 지원 · 넘어짐 0), robot2 목표 자리 다듬기, 결과 표 도구
- `e5c7374` fix(int4): 먼 순찰 지점 경로, 비켜서는 자리, 보급 기지 위치
- `f697be9` fix(int4): 로봇을 사람으로 본 후보 제외, 걷다 멈출 때 넘어짐, 카메라로 안 본 곳 순찰
- `fb044c2` feat(int4): robot1 자율 탐색 확인, 지도 녹화 도구, robot2 이동 시험 도구
- `7d8123c` feat(int4): 로봇 2대 걷기 확인, 기준선 기록
- `948b995` feat(int4): 로봇 2대 시뮬레이션, test1 노드 래퍼, 관제 어댑터, 실행 관리자 초안
- `cbe5ab4` feat(int4): test1 위에 main 의 src, ui_web 추가
- 이 기록과 RUN_INT4.md 는 그다음 커밋
- 12-16 17:47:50 version2_20261216_174708: nav exited (1); stop entire stack (Nav2 ownership safety)
- 12-16 17:48:47 version2_20261216_174804: nav exited (1); stop entire stack (Nav2 ownership safety)
- 12-16 17:56:20 version2_20261216_175535: web exited (1); restarted
- 12-16 17:56:20 version2_20261216_175535: web exited (1); restarted
- 12-16 17:56:21 version2_20261216_175535: web exited (1); restarted
- 12-16 17:56:21 version2_20261216_175535: web exited (1); retry limit reached
- 12-16 17:59:38 version2_20261216_175535: sim exited (0); stop entire stack (Nav2 ownership safety)
