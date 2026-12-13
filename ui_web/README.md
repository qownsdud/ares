# ARES 관제 웹 UI (ui_web)

Vite + React + TypeScript로 만든 관제 화면입니다.
`roslib`으로 rosbridge(WebSocket)에 연결해 지도, 로봇 2대, 경로, 요구조자, 임무 상태를 보여 줍니다.
colcon 빌드 대상이 아니며 `COLCON_IGNORE` 파일이 들어 있습니다.

## 준비

- **Node.js 20 이상 (권장: 20 LTS 또는 22 LTS)**
  ```bash
  curl -o- https://raw.githubusercontent.com/nvm-sh/nvm/v0.40.3/install.sh | bash
  # 새 터미널에서
  nvm install 20 && nvm use 20
  node -v
  ```
- **rosbridge**: `sudo apt install ros-jazzy-rosbridge-suite`

## 실행

```bash
# 터미널 1 (레포 루트): rosbridge(9090) + 가짜 데이터
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 launch ares_ui ui_demo.launch.py
# 또는: 실제 경로 계획 + 가짜 Go2 (레포 루트 README "웹 데모 실행")
# ros2 launch ares_planning web_nav_demo.launch.py

# 터미널 2
cd ui_web
npm install        # 처음 한 번
npm run dev        # http://localhost:5173
```

| 명령 | 내용 |
|---|---|
| `npm run dev` | 개발 서버 (같은 네트워크에서 보려면 `npm run dev -- --host`) |
| `npm run test` | 단위 테스트 (vitest) |
| `npm run build` | 타입 검사 + `dist/` 정적 파일 생성 |
| `npm run preview` | 빌드 결과 미리보기 |

### rosbridge 주소 바꾸기

기본값은 `ws://localhost:9090`이고, 아래 순서로 정해집니다.

1. **URL 파라미터:** `http://localhost:5173/?ws=ws://10.10.0.5:9090`
2. **화면 설정:** 상단 바의 rosbridge 표시(⚙)를 눌러 주소를 입력하고 "연결"을 누릅니다. 입력한 값은 브라우저에 저장됩니다.
3. **기본값:** `ws://localhost:9090`

연결이 끊기면 1 → 2 → 4 → 5초 간격으로 계속 자동 재연결합니다.

## 통신

모든 토픽·서비스 이름과 설정값은 **`src/config/rosNames.ts` 한 파일**에 있습니다.

### 구독

| 토픽 | 타입 | rosbridge 옵션 | 용도 |
|---|---|---|---|
| `/map` | nav_msgs/OccupancyGrid | `compression: "cbor"` | 지도 (크기가 커서 CBOR) |
| `/robot1/odom`, `/robot2/odom` | nav_msgs/Odometry | `throttle_rate: 50`, `queue_length: 1` | 위치·방향·속도 (**map 좌표**로 가정). 지나온 길(옅은 실선)도 odom으로 그림 |
| `/robot1/plan`, `/robot2/plan` | nav_msgs/Path | | 계획 경로 (점선) |
| `/robot1/plan_status` | std_msgs/String | | 지도 오른쪽 위 상태 배지 (PLANNING · NO_PATH · FOLLOWING · ARRIVED · FAILED). NO_PATH·FAILED는 빨간색 |
| `/robot1/goal_pose` | geometry_msgs/PoseStamped | `qos: volatile + best_effort` | 현재 목표 마커 (웹·RViz·CLI 어디서 보냈든). QoS를 정하지 않으면 rosbridge가 이 웹의 goal_pose 발행자(항상 TRANSIENT_LOCAL)를 보고 TRANSIENT_LOCAL로 구독해 RViz·CLI(VOLATILE) 목표를 못 받습니다 |
| `/victims` | geometry_msgs/PoseArray | | 요구조자 (map 좌표) |
| `/mission/state` | std_msgs/String | | 임무 상태 |

### 발행

| 토픽 | 타입 | 내용 |
|---|---|---|
| `/robot1/goal_pose` | geometry_msgs/PoseStamped | 지도에서 지정한 1호기 목표. `frame_id: "map"`, stamp는 최근 odom 시각(없으면 0) |

지도 오른쪽 아래 **목표 지정** 버튼(또는 `G` 키)을 켠 뒤 지도를 클릭하면 그 지점이 목표가 됩니다.
누른 채 끌면 끈 방향이 목표 방향이고, 그냥 클릭하면 0°(+x)입니다.
한 번 지정하면 버튼이 자동으로 꺼지고, `Esc`로 취소할 수 있습니다.

| 조작 | 동작 |
|---|---|
| 휠 | 마우스 위치 기준 확대/축소 |
| 왼쪽 드래그 | 지도 이동 (목표 지정 모드에서는 목표 방향) |
| 오른쪽·가운데 드래그 | 어느 모드에서나 지도 이동 |
| 더블클릭 / 전체 보기 | 지도 전체 보기 |

마우스 위치의 map 좌표가 왼쪽 아래에 표시되고, 벽·미지 영역 위면 그 표시가 함께 뜹니다.

**발행하지 않는 경우** (지도 위 빨간 경고 + 로그, 목표 지정 모드는 그대로 유지):
- 목표 칸이 벽(값 > 50), 미지(-1), 지도 밖
- 지도를 아직 받지 못함, rosbridge 연결 안 됨

끄는 동안 목표 마커가 빨간색이면 그 자리는 놓아도 발행되지 않습니다.
발행하면 지도에 목표 마커(방향 화살표)가 남고 로그에 `목표 지정 (x, y, θ)`가 찍힙니다.
planner가 NO_PATH를 내면 상태 배지와 목표 마커가 빨간색이 됩니다.
`ui_mock` 데모에서는 1호기가 목표까지 직선으로 움직입니다 (벽 무시, 경로 계획 없음).
`web_nav_demo`에서는 A\* 경로를 따라 가짜 Go2가 움직입니다.

### 서비스 호출

| 서비스 | 타입 | 버튼 |
|---|---|---|
| `/mission/start` | std_srvs/Trigger | 출동 |
| `/mission/stop` | std_srvs/Trigger | 정지 |

화면이 멈추는 일은 없고, 결과는 모두 이벤트 로그에 남습니다.

- **rosbridge가 끊겨 있을 때:** `요청 실패: rosbridge 연결 안 됨`
- **서버가 없거나 오류일 때:** `호출 실패: …`
- **5초 안에 응답이 없을 때:** `응답 없음 (5초 초과)`

## 임무 상태 값

`src/config/missionStates.ts`에 있으며 `src/ares_ui/ares_ui/mission_states.py`와 같은 값입니다.

| 값 | 표시 이름 | 단계 |
|---|---|---|
| `IDLE` | 대기 | - |
| `DISPATCH_R1` | 1호기 출동 | 1 이동 |
| `SEARCHING` | 탐색 중 | 1 이동 |
| `VICTIM_FOUND` | 요구조자 발견 | 2 탐지 |
| `DISPATCH_R2` | 2호기 출동 | 3 2호기 지원 |
| `DELIVERING` | 물자 전달 중 | 3 2호기 지원 |
| `RETURNING` | 복귀 중 | 4 마무리 |
| `DONE` | 임무 완료 | 4 마무리 |
| `ERROR` | 오류 | - |

## 구조

```text
src/
├── config/
│   ├── rosNames.ts         # 토픽·서비스 이름, 타임아웃 등 상수 (여기만 고치면 됨)
│   ├── missionStates.ts    # 임무 상태 (mission_states.py 와 동일)
│   ├── planStatus.ts       # /robot1/plan_status 값 (ares_planning/plan_status.py 와 동일)
│   └── wsUrl.ts            # rosbridge 주소 결정 (?ws= → 저장값 → 기본값)
├── map/
│   ├── mapGeometry.ts      # ★ map 좌표 ↔ 그리드 셀 ↔ 캔버스 픽셀 변환, 목표 셀 검사 (Critical Point)
│   ├── mapGeometry.test.ts # 변환 단위 테스트
│   └── mapRenderer.ts      # 캔버스 그리기 (지도, 경로, 로봇, 요구조자, 축척, 방위)
├── ros/
│   ├── rosClient.ts        # rosbridge 연결·자동 재연결·구독·서비스 호출
│   ├── store.ts            # 최신 데이터 저장소 (콜백은 저장만, 화면은 10 Hz 갱신)
│   ├── victimTracker.ts    # PoseArray 에 번호 붙이기 (1 m 이내는 같은 사람)
│   ├── trail.ts            # odom 으로 지나온 길 기록
│   └── time.ts
├── components/             # MapCanvas, 상단 바, 임무 카드, 로봇 카드, 요구조자 표, 로그
├── theme.ts / styles.css   # 어두운 관제 테마 (1920x1080 기준, 노트북·좁은 화면 대응)
└── App.tsx
```

### 좌표 변환 규약 (`mapGeometry.ts`)

모든 변환은 `worldToGrid` / `gridToWorld` 한 쌍을 거칩니다.

1. `origin`을 빼서 지도 기준 상대 위치를 구합니다.
2. `origin`의 yaw만큼 역회전합니다.
3. `resolution`으로 나눠 셀 단위로 바꿉니다. 여기까지가 `worldToGrid`입니다.
   셀 중심은 `world_x = origin.x + (col + 0.5)·res`, `world_y = origin.y + (row + 0.5)·res`입니다 (`cellToWorld`, yaw 0일 때).
   row는 OccupancyGrid 기준으로, row 0이 맨 아래입니다.
4. 캔버스에서는 **y축을 반전**합니다. 그리드 row 0이 이미지 맨 아래 줄입니다 (`occupancyToRgba`도 줄 순서를 뒤집습니다).
5. 화면 확대(scale)와 이동(offset)을 적용합니다.

지도 이미지는 `/map`을 받을 때 한 번만 만들어 캐시합니다 (같은 크기·origin·`map_load_time`이면 다시 만들지 않음).

로봇의 방향 화살표도 map 좌표에서 1 m 앞 점을 같은 함수로 변환해 그립니다.
그래서 y축 반전과 origin yaw가 화살표에도 자동으로 반영됩니다.

## 참고

- `.npmrc`의 `legacy-peer-deps=true`는 npm 10.5 이하에서 vitest 4의 peer dependency를 해석하다 생기는 버그를 피하기 위한 설정입니다.
- 오프라인 현장 PC에서도 쓸 수 있도록 웹 폰트를 받지 않고 시스템 폰트를 씁니다. Ubuntu에서 한글이 어색하면 `sudo apt install fonts-noto-cjk`를 설치하세요.
