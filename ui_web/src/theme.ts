import type { MapPalette } from './map/mapGeometry'

/** 캔버스에서 쓰는 색 (CSS 변수와 같은 값). */
export const COLORS = {
  bg: '#0b1016',
  panel: '#121a23',
  panel2: '#18222d',
  border: '#223142',
  text: '#e6edf3',
  muted: '#8b9bb0',
  dim: '#526175',
  accent: '#38bdf8',
  ok: '#3ddc97',
  warn: '#ffb020',
  err: '#ff5c6c',
  robot1: '#3b9eff',
  robot2: '#ff9f43',
  victim: '#ff4d5e',
  offline: '#5b6b80',
} as const

export const ROBOT_COLORS = { 1: COLORS.robot1, 2: COLORS.robot2 } as const

/** 어두운 바닥 + 밝은 벽 */
export const MAP_PALETTE: MapPalette = {
  free: [26, 37, 49],
  occupied: [216, 228, 240],
  unknown: [15, 21, 28],
}
