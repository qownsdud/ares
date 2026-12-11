/**
 * ROS 토픽·서비스 이름과 통신 설정을 한곳에 모은 상수 파일.
 * 실제 로봇/mission_fsm 에 맞춰 이름을 바꿀 때는 이 파일만 고치면 된다.
 */

export const DEFAULT_WS_URL = 'ws://localhost:9090'

export const TOPICS = {
  map: { name: '/map', type: 'nav_msgs/msg/OccupancyGrid' },
  robot1Odom: { name: '/robot1/odom', type: 'nav_msgs/msg/Odometry' },
  robot2Odom: { name: '/robot2/odom', type: 'nav_msgs/msg/Odometry' },
  robot1Plan: { name: '/robot1/plan', type: 'nav_msgs/msg/Path' },
  robot2Plan: { name: '/robot2/plan', type: 'nav_msgs/msg/Path' },
  /** PLANNING / NO_PATH / FOLLOWING / ARRIVED / FAILED (config/planStatus.ts) */
  robot1PlanStatus: { name: '/robot1/plan_status', type: 'std_msgs/msg/String' },
  robot2PlanStatus: { name: '/robot2/plan_status', type: 'std_msgs/msg/String' },
  victims: { name: '/victims', type: 'geometry_msgs/msg/PoseArray' },
  missionState: { name: '/mission/state', type: 'std_msgs/msg/String' },
  /** 웹에서 발행 (지도에서 목표 지정) */
  robot1Goal: { name: '/robot1/goal_pose', type: 'geometry_msgs/msg/PoseStamped' },
  robot2Goal: { name: '/robot2/goal_pose', type: 'geometry_msgs/msg/PoseStamped' },
} as const

/** 로봇 번호 → 목표 · 경로 상태 토픽 (지도에서 1호기 · 2호기를 골라 목표 지정) */
export const GOAL_TOPICS = { 1: TOPICS.robot1Goal, 2: TOPICS.robot2Goal } as const
export const PLAN_STATUS_TOPICS = { 1: TOPICS.robot1PlanStatus, 2: TOPICS.robot2PlanStatus } as const

export const SERVICES = {
  start: { name: '/mission/start', type: 'std_srvs/srv/Trigger', label: '출동' },
  stop: { name: '/mission/stop', type: 'std_srvs/srv/Trigger', label: '정지' },
} as const

export type ServiceKind = keyof typeof SERVICES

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
