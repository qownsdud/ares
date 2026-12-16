# int4 에서 바꾼 웹 (frontend)

원본 (main 의 frontend) 과 다른 점만 적는다.

## 2026-12-13 지도 칸에 SLAM 지도 보기
- 지도 칸 오른쪽 아래에 [매퍼 지도 | SLAM 지도] 버튼. 기본은 매퍼 지도 (`/map`), SLAM 지도는 `/slam/map`.
- 주소에 `?map=slam` 을 붙이면 SLAM 지도로 시작한다.
- 보기만 바뀐다. 로봇이 쓰는 지도와 탐색은 그대로다. 단, SLAM 지도를 보는 동안 [목표 지정] 의 벽 검사도 SLAM 지도로 한다.
- 고른 지도 하나만 구독한다. SLAM 지도는 자주 오므로 첫 장만 이벤트 목록에 남긴다.
- SLAM 지도는 `--slam shadow` 로 켰을 때만 나온다.
- 바꾼 파일: `src/config/mapSource.ts` (새 파일, 시험 포함), `src/config/rosNames.ts`, `src/ros/store.ts`, `src/ros/rosClient.ts`, `src/components/MapCanvas.tsx`, `src/App.tsx`.
- 다시 빌드: `cd frontend && npm run build` (`dist` 는 커밋하지 않는다).

## 2026-12-14 새로 출동하면 지난 이동 경로를 지움
- 새 임무가 시작되거나 시뮬레이션이 다시 켜지면 두 로봇의 '지나온 길' 과 계획 경로를 지운다.
- 정지했다 다시 출동하거나, 지원 때문에 쉬었다 탐색을 잇는 것은 같은 임무라 그대로 둔다. 요구조자 목록도 그대로 (그건 [초기화]).
- 바꾼 파일: `src/ros/trail.ts` (시험 포함), `src/ros/store.ts`, `src/ros/rosClient.ts`.
