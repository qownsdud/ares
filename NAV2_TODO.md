# Nav2 남은 일 (2026-12-12 기준)

실행: `ros2 launch src/ares_planning/launch/nav2_go2.launch.py robots:=robot1,robot2 scan_topic:=scan_obstacles rosbridge:=true`
브리지: `run_go2_multi_bridge.py … --clear-debris low --lidar-layers 0.10,0.30,0.50 --cmd-smooth skip-arc --cmd-min-vx 0.43 --cmd-max-wz 1.0 --fall-reset inplace`

## 되는 것 (두 대 동시, `/robotN/navigate` 액션으로 시험)
- planner 를 도착 방향을 안 보는 NavFn 으로 바꿈 (Smac Hybrid 는 방향이 안 맞으면 길이 있어도 실패했다). 8방향 선택 코드는 지움.
- (모든 주행은 원래 노트북 · 화면 없이)
- 로비 8/8 도착 (복구 0), 서쪽 잔해 복도 6/7 도착, 넘어짐 0. 화면 없이 RTF 1.00.

## 남은 문제
1. **robot2 가 (-41.3, 10.7) 에서 막힘** (방 (-44.26, 8.66) 에서 (-29, 13) 으로 나오는 길, error 104). 북쪽으로 걷다가 앞쪽 충돌 예측이 계속 걸려
   멈췄고 (`detected collision ahead` → `Controller patience exceeded`), 29 초 동안 복구를 22 번 했지만 못 나왔다.
   서쪽 벽과 잔해 사이의 좁은 곳이다. 경로가 벽 쪽에 붙어 있었다. 후진이 왜 듣지 않았는지는 확인하지 않음.
2. robot1 이 (-38.5, 14.0) 문틀에 한 번 부딪힘 (도착은 함). 목표 근처에서 벽에 붙는 경로.
3. (-44.07, 30.27) 은 목표점 자체가 물체에서 22 cm 라 로봇 반폭 (24 cm) 보다 좁다. 목표를 옮길 것.
4. 걸린 자리를 기억하지 못함: 복구가 costmap 을 지운다. 센서에 안 보이는 물체면 같은 곳으로 다시 간다.
5. 복구 조건이 늦음: 10 초 동안 0.3 m 못 가야 시작.

## 시험하며 알게 된 것
- Isaac 화면 표시 모드에서 render product 는 3 프레임 켜고 6 프레임째 읽어야 새 영상이 온다. 1 프레임만 켜면 옛 영상이 그대로 나와 가짜 장애물이 생긴다.
- 큰 화면이나 패널을 다 숨기고 떠 있는 추적 창만 쓰면 RTF 0.3 으로 떨어진다. 큰 화면을 첫 로봇 창으로 쓰면 0.7 (`--only-follow-cams`).
- 같은 이름의 Nav2 가 두 벌 떠 있으면 lifecycle 이 "Failed to change state" 로 바로 실패한다. 새로 띄우기 전에 남은 것이 없는지 확인할 것.
