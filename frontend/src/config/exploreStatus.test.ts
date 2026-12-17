import { describe, expect, it } from 'vitest'
import { exploreStatusText, parseExploreStatus } from './exploreStatus'

describe('탐색 끝 이유 (/planner/explore_status)', () => {
  it('다 봄은 초록', () => {
    const s = parseExploreStatus('{"reason": "all_seen", "left_m2": 3.24, "area_m2": 880, "blacklist_n": 0, "dead_m2": 0, "retry_used": false, "spots": []}')
    expect(s).not.toBeNull()
    expect(exploreStatusText(s!)).toEqual({ tone: 'ok', text: '탐색 완료 — 다 봄 (안 본 곳 3.2 m²)' })
  })
  it('포기 포함 끝은 주황, 포기한 곳 수와 좌표', () => {
    const s = parseExploreStatus('{"reason": "gave_up", "left_m2": 8.8, "area_m2": 880, "blacklist_n": 2, "dead_m2": 0.5, "retry_used": true, "spots": [[-12.0, 2.7], [1.5, -3], ["x", 1]]}')!
    expect(s.spots).toEqual([{ x: -12, y: 2.7 }, { x: 1.5, y: -3 }])
    expect(s.retryUsed).toBe(true)
    expect(exploreStatusText(s)).toEqual({ tone: 'warn', text: '탐색 종료 — 포기 2곳, 안 본 곳 8.8 m²' })
  })
  it('형식이 다르면 null', () => {
    expect(parseExploreStatus('not json')).toBeNull()
    expect(parseExploreStatus('{"reason": "done"}')).toBeNull()
  })
})
