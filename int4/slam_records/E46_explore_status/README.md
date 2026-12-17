# E46 탐색 끝 이유 표시 (/planner/explore_status)

- 목적: 관제 웹에서 SCOPE 탐색 끝이 "다 봄" 인지 "포기 포함 끝" 인지 구분 (E45 에서 포기 포함으로 끝난 것을 웹이 알 수 없었다)
- 바꾼 것 (로봇 동작은 그대로):
  - int4/scope_core.py `ScopePlanner.status(origin)`: reason (all_seen / gave_up), left_m2, area_m2, active_n, blacklist_n, dead_m2, dead_cells, retry_used, spots (블랙리스트 + 포기 칸 덩어리 가운데, map 좌표)
  - 판정: 남은 활성 노드 0 · 블랙리스트 0 · 포기 칸 0 · 안 본 곳 5 m2 (retry_unseen) 이하 → all_seen, 그 밖 → gave_up
  - int4/scope_explorer_dwa.py: done 바로 앞에 /planner/explore_status (std_msgs/String JSON, LATCH) 를 한 번, 로그 `[SCOPE] 탐색 끝 이유 ...`
  - scope_ticks.csv 에 틱마다 dead_cells, blacklist_n 열 추가
  - 관제 웹: 지도 제목 옆 "탐색 완료 — 다 봄 (안 본 곳 X m²)" 초록 / "탐색 종료 — 포기 N곳, 안 본 곳 X m²" 주황, 포기한 곳은 지도에 주황 네모 점 (후보 동그라미와 구분) + 범례, 정찰로봇 기록에 한 줄
- 시험: tests/nav2_migration/test_scope_status.py (6), frontend/src/config/exploreStatus.test.ts (3). pytest 202 통과, vitest 86 통과, 웹 빌드 통과
- 화면 확인: 짧은 주행 (`python3 int4/run.py --log ~/ares_logs/day_1217/web_onemap/run --people P1 --time-limit 600 --no-auto-browser`, 약 2분) 중에 /planner/explore_status 에 시험 메시지 두 개 (gave_up 3곳 · all_seen) 를 직접 보내 관제 웹 캡처: e46_gave_up.jpg, e46_all_seen.jpg (로그 폴더 ~/ares_logs/day_1217/E46_explore_status)
- 커밋 32d1ea9d 다음 커밋 (feature/dwa-lowcost)

## 한계
- 실제 주행에서 탐색기가 끝까지 가서 status() 를 보낸 것은 아직 확인 안 함 (단위 시험과 웹 표시만). 다음 전체 주행에서 로그 `[SCOPE] 탐색 끝 이유` 를 볼 것.
- 판정 "포기 칸 0" 은 다시 하기 (retry) 뒤의 포기 칸만 센다 (retry 가 블랙리스트 · 포기 칸을 지우므로).
- 빠른 포기 문제 (낮은 이득 노드가 틱 2번에 포기됨) 는 고치지 않음.

![포기 포함 끝 표시](e46_gave_up.jpg)
