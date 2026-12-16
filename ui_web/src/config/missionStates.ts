/**
 * 임무 상태 상수. src/ares_mission/ares_mission/mission_states.py 와 같은 값이어야 한다.
 */

export const MISSION_STATES = [
  'IDLE',
  'INITIALIZING',
  'DISPATCH_R1',
  'SEARCHING',
  'VICTIM_FOUND',
  'DISPATCH_R2',
  'DELIVERING',
  'RETURNING',
  'DONE',
  'ERROR',
] as const

export type MissionState = (typeof MISSION_STATES)[number]

export const STATE_LABELS: Record<MissionState, string> = {
  IDLE: '대기',
  INITIALIZING: '출동 준비',
  DISPATCH_R1: '정찰로봇 출동',
  SEARCHING: '탐색 중',
  VICTIM_FOUND: '요구조자 발견',
  DISPATCH_R2: '보급로봇 출동',
  DELIVERING: '물자 전달 중',
  RETURNING: '복귀 중',
  DONE: '임무 완료',
  ERROR: '오류',
}

export const PHASE_LABELS: Record<number, string> = {
  1: '이동',
  2: '탐지',
  3: '보급로봇 지원',
  4: '마무리',
}

/** 상태 → 단계 번호. IDLE / INITIALIZING / ERROR 는 단계가 없다. */
export const STATE_PHASES: Partial<Record<MissionState, number>> = {
  DISPATCH_R1: 1,
  SEARCHING: 1,
  VICTIM_FOUND: 2,
  DISPATCH_R2: 3,
  DELIVERING: 3,
  RETURNING: 4,
  DONE: 4,
}

export function isMissionState(s: string | null | undefined): s is MissionState {
  return s != null && (MISSION_STATES as readonly string[]).includes(s)
}

export function stateLabel(s: string | null | undefined): string {
  if (s == null) return '수신 없음'
  return isMissionState(s) ? STATE_LABELS[s] : s
}

export function phaseOf(s: string | null | undefined): number | null {
  return isMissionState(s) ? (STATE_PHASES[s] ?? null) : null
}
