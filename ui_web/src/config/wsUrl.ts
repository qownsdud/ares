import { DEFAULT_WS_URL } from './rosNames'

export const WS_STORAGE_KEY = 'ares.wsUrl'

export function isValidWsUrl(s: string | null | undefined): s is string {
  if (!s) return false
  try {
    const u = new URL(s.trim())
    return (u.protocol === 'ws:' || u.protocol === 'wss:') && u.hostname !== ''
  } catch {
    return false
  }
}

/**
 * rosbridge 주소 결정 순서: URL 파라미터 ?ws= → 화면에서 저장한 값 → 기본값.
 */
export function resolveWsUrl(search: string, stored: string | null): string {
  const fromQuery = new URLSearchParams(search).get('ws')
  if (isValidWsUrl(fromQuery)) return fromQuery.trim()
  if (isValidWsUrl(stored)) return stored.trim()
  return DEFAULT_WS_URL
}
