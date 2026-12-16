import type { MapPalette } from './map/mapGeometry'

/** 캔버스에서 쓰는 색 (styles.css 의 CSS 변수와 같은 값). 색은 의미가 있을 때만 쓴다. */
export const COLORS = {
  bg: '#f1f5f9',
  surface: '#edf1f5',
  surface2: '#f8fafc',
  line: '#cbd5e1',
  text: '#0f172a',
  text2: '#334155',
  text3: '#475569',
  accent: '#1d4ed8',
  ok: '#15803d',
  warn: '#b45309',
  err: '#b91c1c',
  robot1: '#2563eb',
  robot2: '#0f766e',
  victim: '#b91c1c',
  offline: '#64748b',
} as const

export const ROBOT_COLORS = { 1: COLORS.robot1, 2: COLORS.robot2 } as const

/** 공식 hospital-map.png와 동일: 통행 흰색, 벽 검정, 미탐색 중성 회색. */
export const MAP_PALETTE: MapPalette = {
  free: [255, 255, 255],
  occupied: [0, 0, 0],
  unknown: [127, 127, 127],
}
