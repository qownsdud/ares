/**
 * ROS 토픽·서비스 이름과 통신 설정을 한곳에 모은 상수 파일.
 * 실제 로봇/mission_fsm 에 맞춰 이름을 바꿀 때는 이 파일만 고치면 된다.
 */

export const DEFAULT_WS_URL = 'ws://localhost:9090'

export const TOPICS = {
  thermalPair: { name: "/robot1/camera/thermal/pair/compressed", type: "sensor_msgs/msg/CompressedImage" },
  map: { name: '/map', type: 'nav_msgs/msg/OccupancyGrid' },
  /** integration --slam shadow 일 때만 나온다 (slam_toolbox 지도, 좌표는 map 과 같다) */
  slamMap: { name: '/slam/map', type: 'nav_msgs/msg/OccupancyGrid' },
  /** 공식 병원 지도 (map_server, hospital_demo). 웹 [공식 병원] 탭 */
  hospitalMap: { name: '/hospital/map', type: 'nav_msgs/msg/OccupancyGrid' },
  robot1Odom: { name: '/robot1/odom', type: 'nav_msgs/msg/Odometry' },
  robot2Odom: { name: '/robot2/odom', type: 'nav_msgs/msg/Odometry' },
  robot1Plan: { name: '/robot1/plan', type: 'nav_msgs/msg/Path' },
  robot2Plan: { name: '/robot2/plan', type: 'nav_msgs/msg/Path' },
  /** PLANNING / NO_PATH / FOLLOWING / ARRIVED / FAILED (config/planStatus.ts) */
  robot1PlanStatus: { name: '/robot1/plan_status', type: 'std_msgs/msg/String' },
  robot2PlanStatus: { name: '/robot2/plan_status', type: 'std_msgs/msg/String' },
  victims: { name: '/victims', type: 'geometry_msgs/msg/PoseArray' },
  missionState: { name: '/mission/state', type: 'std_msgs/msg/String' },
  /** JSON {"robot1": {"task": "EXPLORING", "paused": false}, "robot2": {..., "queue": 0}} */
  robotStatus: { name: '/mission/robot_status', type: 'std_msgs/msg/String' },
  /** JSON {"robot": "robot1" | "robot2" | "", "kind": "ok" ..., "text": "..."} — mission_fsm 이벤트 */
  missionEvents: { name: '/mission/events', type: 'std_msgs/msg/String' },
  /** JSON {"ready": bool, "items": [{"name", "ok"}], "last_error": string | null} — 출동 조건 (1 Hz) */
  missionReadiness: { name: '/mission/readiness', type: 'std_msgs/msg/String' },
  /** JSON [{id, x, y, confidence, path_distance, status: PENDING|SUPPORT|CANCELLED|AUTO_*|EXPIRED|DIRECT,
   *  auto_in_s?, auto_action?, decision?, result?, reported?}] — 후보 · 판단 결과 (mission_fsm) */
  missionCandidates: { name: '/mission/candidates', type: 'std_msgs/msg/String' },
  /** ③ AI → UI: 스냅샷 · map 좌표 · 신뢰도. 화면은 스냅샷만 여기서 꺼내 쓴다 (판단 상태는 위 JSON) */
  victimCandidate: { name: '/victim/candidate', type: 'ares_interfaces/msg/VictimCandidate' },
  /** 웹에서 발행 (지도에서 목표 지정) */
  robot1Goal: { name: '/robot1/goal_pose', type: 'geometry_msgs/msg/PoseStamped' },
  /** JSON {reason: all_seen | gave_up, left_m2, area_m2, blacklist_n, dead_m2, retry_used, spots: [[x, y]]} — SCOPE 탐색 끝 이유 (E46, LATCH) */
  exploreStatus: { name: '/planner/explore_status', type: 'std_msgs/msg/String' },
} as const

export const SERVICES = {
  /** ① 시작·초기화·180 s (인터페이스 표: /start_mission) */
  start: { name: '/start_mission', type: 'std_srvs/srv/Trigger', label: '출동' },
  stop: { name: '/mission/stop', type: 'std_srvs/srv/Trigger', label: '정지' },
  /** 테스트용: 임무를 IDLE 로, 로봇을 시작 위치로 되돌린다 */
  reset: { name: '/mission/reset', type: 'std_srvs/srv/Trigger', label: '초기화' },
  /** 로봇별 출동·정지. 정찰로봇 출동은 임무 전이면 임무 시작, 정지했던 로봇은 하던 일을 이어서 한다 */
  robot1Start: { name: '/mission/robot1/start', type: 'std_srvs/srv/Trigger', label: '정찰로봇 출동' },
  robot1Stop: { name: '/mission/robot1/stop', type: 'std_srvs/srv/Trigger', label: '정찰로봇 정지' },
  robot2Start: { name: '/mission/robot2/start', type: 'std_srvs/srv/Trigger', label: '보급로봇 출동' },
  robot2Stop: { name: '/mission/robot2/stop', type: 'std_srvs/srv/Trigger', label: '보급로봇 정지' },
} as const

export type ServiceKind = keyof typeof SERVICES

/** ④ UI → 관제: 후보 판단. decision 0 지원(보급로봇 출동) · 1 취소 */
export const CONFIRM_VICTIM = { name: '/confirm_victim', type: 'ares_interfaces/srv/ConfirmVictim' } as const
/** ⑨ 관제 → UI: 최종 보고. 웹이 서버가 되어 기록하고 ok=true 로 답하면 ⑩ 탐색 재개 */
export const REPORT_VICTIM = { name: '/report_victim', type: 'ares_interfaces/srv/ReportVictim' } as const
export const DECISIONS = [
  { code: 0, key: 'SUPPORT', label: '지원' },
  { code: 1, key: 'CANCEL', label: '취소' },
] as const

/** /map 은 크기가 커서 CBOR 로 받는다 (int8[] 이 Int8Array 로 온다). */
export const MAP_COMPRESSION = 'cbor'
/** odom 은 rosbridge 에서 50 ms 간격(20 Hz)으로 줄여서 받는다. 지나온 길은 odom 으로 그린다. */
export const ODOM_THROTTLE_MS = 50
/** odom 이 이 시간 넘게 없으면 "연결 끊김". */
export const ODOM_TIMEOUT_MS = 1000
/** 서비스 응답 대기 시간. 넘으면 로그에 "응답 없음". */
export const SERVICE_TIMEOUT_MS = 5000
/** rosbridge 자동 재연결 간격 (지수 증가, 최대값). */
export const RECONNECT_MIN_MS = 1000
export const RECONNECT_MAX_MS = 5000
/** 같은 요구조자로 볼 거리 [m]. PoseArray 에는 ID 가 없어서 거리로 매칭한다. */
export const VICTIM_MATCH_DIST_M = 1.0
/** 목표 지정 메시지의 frame_id. */
export const GOAL_FRAME_ID = 'map'
/** 이 거리 [px] 보다 짧게 끌면 그냥 클릭으로 보고 방향은 0°. */
export const GOAL_MIN_DRAG_PX = 8
/** 벽·미지 칸 목표 경고를 지도 위에 보여 주는 시간. */
export const GOAL_WARNING_MS = 4000
