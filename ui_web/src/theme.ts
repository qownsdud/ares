import type { MapPalette } from './map/mapGeometry'

/** 캔버스에서 쓰는 색 (styles.css 의 CSS 변수와 같은 값). 색은 의미가 있을 때만 쓴다. */
export const COLORS = {
  bg: '#0d1117',
  surface: '#151b23',
  surface2: '#1c2430',
  line: '#262f3b',
  text: '#e6edf3',
  text2: '#9aa7b6',
  text3: '#5f6b7a',
  accent: '#4c9aff',
  ok: '#3fb68b',
  warn: '#e5a23a',
  err: '#f0616d',
  robot1: '#4c9aff',
  robot2: '#f2a33a',
  victim: '#f0616d',
  offline: '#5f6b7a',
} as const

export const ROBOT_COLORS = { 1: COLORS.robot1, 2: COLORS.robot2 } as const

/** 어두운 바닥 + 차분한 슬레이트색 벽 */
export const MAP_PALETTE: MapPalette = {
  free: [24, 31, 41],
  occupied: [104, 120, 140],
  unknown: [13, 17, 23],
}
