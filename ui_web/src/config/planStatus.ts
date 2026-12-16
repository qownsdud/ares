/**
 * /robot1/plan_status (std_msgs/String) 값. ares_planning/plan_status.py 와 같은 값.
 * path_planner 가 PLANNING / NO_PATH 를 내고, path_follower 의 follow_status 를 중계해
 * FOLLOWING / ARRIVED / FAILED 를 낸다.
 */
export type PlanTone = 'active' | 'ok' | 'err' | 'neutral'

export const PLAN_STATUS: Record<string, { label: string; tone: PlanTone }> = {
  PLANNING: { label: '경로 계획 중', tone: 'active' },
  NO_PATH: { label: '경로 없음', tone: 'err' },
  FOLLOWING: { label: '이동 중', tone: 'active' },
  ARRIVED: { label: '도착', tone: 'ok' },
  FAILED: { label: '이동 실패', tone: 'err' },
}

export function planStatusView(s: string | null): { label: string; tone: PlanTone } {
  if (s == null) return { label: '목표 대기', tone: 'neutral' }
  return PLAN_STATUS[s] ?? { label: s, tone: 'neutral' }
}
