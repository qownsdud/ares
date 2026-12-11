import type { Point } from '../map/mapGeometry'

/** 지나온 길 기록 간격 [m] */
export const TRAIL_MIN_STEP_M = 0.05
/** 이보다 크게 한 번에 움직이면 순간이동(시뮬레이션 재시작 등)으로 보고 새로 시작 [m] */
export const TRAIL_JUMP_M = 2.0
/** 최대 점 개수 (넘으면 오래된 것부터 버린다) */
export const TRAIL_MAX_POINTS = 20000

/**
 * odom 위치를 지나온 길에 더한다 (trail 을 직접 바꾼다). 바뀌었으면 true.
 * odom 만 있으면 되므로 Nav2 · 실제 로봇 브리지에서도 그대로 쓸 수 있다.
 */
export function appendTrail(trail: Point[], p: Point, minStep = TRAIL_MIN_STEP_M,
  jump = TRAIL_JUMP_M, maxPoints = TRAIL_MAX_POINTS): boolean {
  if (!Number.isFinite(p.x) || !Number.isFinite(p.y)) return false
  const last = trail[trail.length - 1]
  if (last) {
    const d = Math.hypot(p.x - last.x, p.y - last.y)
    if (d < minStep) return false
    if (d > jump) trail.length = 0
  }
  trail.push({ x: p.x, y: p.y })
  if (trail.length > maxPoints) trail.splice(0, trail.length - maxPoints)
  return true
}
