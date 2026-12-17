/**
 * 탐색 끝 이유 (E46): /planner/explore_status (std_msgs/String, JSON, LATCH). SCOPE 탐색기가 done 과 함께 한 번 보낸다.
 * reason: all_seen = 다 봄 (남은 활성 노드 0 · 블랙리스트 0 · 포기 칸 0 · 안 본 곳 5 m2 이하), gave_up = 포기 포함 끝
 */
export interface ExploreStatus {
  reason: 'all_seen' | 'gave_up'
  leftM2: number
  areaM2: number
  blacklistN: number
  deadM2: number
  retryUsed: boolean
  /** 포기한 곳 (map 좌표): 블랙리스트 + 포기 칸 덩어리 가운데 */
  spots: { x: number; y: number }[]
}

export function parseExploreStatus(text: string): ExploreStatus | null {
  try {
    const j = JSON.parse(text) as Record<string, unknown>
    if (j.reason !== 'all_seen' && j.reason !== 'gave_up') return null
    const n = (v: unknown) => (typeof v === 'number' && Number.isFinite(v) ? v : 0)
    const spots = Array.isArray(j.spots)
      ? j.spots.filter((p): p is number[] => Array.isArray(p) && p.length >= 2 && p.every((q) => typeof q === 'number' && Number.isFinite(q)))
        .map((p) => ({ x: p[0], y: p[1] }))
      : []
    return { reason: j.reason, leftM2: n(j.left_m2), areaM2: n(j.area_m2), blacklistN: n(j.blacklist_n), deadM2: n(j.dead_m2), retryUsed: !!j.retry_used, spots }
  } catch {
    return null
  }
}

/** 관제 웹 표시: 다 봄은 초록 (ok), 포기 포함 끝은 주황 (warn) */
export function exploreStatusText(s: ExploreStatus): { tone: 'ok' | 'warn'; text: string } {
  const left = s.leftM2.toFixed(1)
  return s.reason === 'all_seen'
    ? { tone: 'ok', text: `탐색 완료 — 다 봄 (안 본 곳 ${left} m²)` }
    : { tone: 'warn', text: `탐색 종료 — 포기 ${s.spots.length}곳, 안 본 곳 ${left} m²` }
}
