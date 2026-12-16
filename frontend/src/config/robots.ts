/** 로봇 이름과 화면에 보여 줄 실시간 상태 (지도 아이콘 · 로봇 칸 · 지도 위 상태 칸이 같이 쓴다). */

export const ROBOT_NAMES = { 1: '정찰로봇', 2: '보급로봇' } as const

export type StatusTone = 'active' | 'ok' | 'warn' | 'err' | 'neutral'

/** mission_fsm 의 로봇 할 일 (/mission/robot_status 의 task) → 글자 */
export const TASK_TEXT: Record<string, string> = {
  EXPLORING: '탐색 중', RETURNING: '복귀 중', HOME: '기지 대기', IDLE: '대기',
  DISPATCHING: '지원 출동 중', DELIVERING: '물자 전달 중',
  RETURN_FAILED: '기지 복귀 실패',
}

export interface RobotTaskLike {
  task: string
  paused: boolean
  queue?: number
  held?: boolean
  yielding?: boolean
}

/**
 * 로봇 하나의 한 줄 상태. 먼저 걸리는 것 하나만 보여 준다:
 * 연결 끊김 → 충돌 감지 · 대기 → 정지됨 → 후보 확인 대기 → 할 일 (경로 없음 · 이동 실패면 그걸 덧붙임).
 */
export function robotStatusText(
  id: 1 | 2, t: RobotTaskLike | null, online: boolean, planStatus: string | null = null,
): { text: string; tone: StatusTone } {
  if (!online) return { text: '연결 끊김', tone: 'err' }
  if (t == null) return { text: '임무 정보 없음', tone: 'neutral' }
  if (t.yielding) return { text: '충돌 감지 · 대기', tone: 'warn' }
  if (t.paused) return { text: '정지됨', tone: 'warn' }
  if (t.held) return { text: '후보 확인 대기', tone: 'warn' }
  if (t.task === 'RETURN_FAILED') return { text: TASK_TEXT.RETURN_FAILED, tone: 'err' }
  let text = id === 2 && t.task === 'RETURNING' && t.queue ? '물자 받으러 복귀' : (TASK_TEXT[t.task] ?? t.task)
  const moving = ['EXPLORING', 'RETURNING', 'DISPATCHING'].includes(t.task)
  if (moving && planStatus === 'NO_PATH') return { text: `${text} · 경로 없음`, tone: 'err' }
  if (moving && planStatus === 'FAILED') return { text: `${text} · 이동 실패`, tone: 'err' }
  if (id === 2 && t.queue && t.task !== 'RETURNING') text += ` · 대기 ${t.queue}명`
  const tone: StatusTone = t.task === 'DELIVERING' ? 'ok'
    : moving ? 'active' : 'neutral'
  return { text, tone }
}
