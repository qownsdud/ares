import type { AresStore, RobotId, RobotState } from '../ros/store'
import { ROBOT_NAMES, robotStatusText, type StatusTone } from '../config/robots'
import { COLORS, ROBOT_COLORS } from '../theme'
import {
  cellProblemAt, DEFAULT_MAP_INFO, worldBounds, worldToCanvas, type GoalPose, type MapInfo, type Point, type View,
} from './mapGeometry'

const FONT = "-apple-system, BlinkMacSystemFont, 'Pretendard', 'Noto Sans KR', 'Noto Sans CJK KR', 'Apple SD Gothic Neo', 'Segoe UI', sans-serif"

export interface RenderInput {
  store: AresStore
  view: View
  width: number
  height: number
  timeMs: number
  /** 목표 지정 중 (누른 채 끄는 동안) 미리보기 */
  draftGoal?: GoalPose | null
  /** store.map 이 없을 때 대신 그릴 바탕 지도 (공식 병원 정적 이미지). 로봇 · 경로는 이 좌표로 그린다 */
  fallback?: { image: CanvasImageSource; info: MapInfo } | null
}

/** 지도 캔버스 한 장면을 그린다. 좌표 변환은 모두 worldToCanvas 를 거친다. */
export function renderMap(ctx: CanvasRenderingContext2D, input: RenderInput): void {
  const { store, view, width, height } = input
  const map = store.map
  const base = map ?? input.fallback ?? null
  const info = base?.info ?? DEFAULT_MAP_INFO
  const w2c = (x: number, y: number) => worldToCanvas(x, y, info, view)

  ctx.fillStyle = COLORS.surface
  ctx.fillRect(0, 0, width, height)

  const imgW = info.width * view.scale
  const imgH = info.height * view.scale
  if (base) {
    ctx.imageSmoothingEnabled = view.scale < 1
    ctx.drawImage(base.image, view.offsetX, view.offsetY, imgW, imgH)
  } else {
    drawGrid(ctx, info, view)
  }

  for (const id of [1, 2] as RobotId[]) {
    const t = store.robots[id].trail
    if (t.length >= 2) drawTrail(ctx, t, w2c, ROBOT_COLORS[id])
  }
  for (const id of [1, 2] as RobotId[]) {
    const r = store.robots[id]
    if (r.plan.length >= 2) drawPlan(ctx, r.plan, w2c, ROBOT_COLORS[id])
  }
  // 탐색 끝 이유 (E46): 포기한 곳은 주황 네모 점
  if (store.exploreStatus?.reason === 'gave_up') {
    for (const p of store.exploreStatus.spots) {
      const c = w2c(p.x, p.y)
      ctx.beginPath(); ctx.rect(c.x - 4.5, c.y - 4.5, 9, 9); ctx.fillStyle = COLORS.warn; ctx.fill()   // 네모: 후보 (동그라미) 와 구분
      ctx.lineWidth = 1.5; ctx.strokeStyle = '#ffffff'; ctx.stroke()
    }
  }
  const pulse = (input.timeMs % 2000) / 2000
  for (const v of store.victims) drawVictim(ctx, w2c(v.x, v.y), v.id, pulse, COLORS.victim)
  // ③ 후보: 판단 대기는 주황 깜빡임, 지원 빨강, 취소 · 판단 전 종료는 회색 (깜빡임 없음)
  for (const c of store.candidates) {
    const st = c.status
    const off = st.endsWith('CANCELLED') || st === 'EXPIRED'
    const color = st === 'PENDING' ? COLORS.warn : off ? COLORS.text3 : COLORS.victim
    const live = !off
    const label = c.victim_no != null ? c.victim_no : (st === 'PENDING' ? '?' : '×')
    drawVictim(ctx, w2c(c.x, c.y), label, live ? pulse : null, color)
  }
  if (store.goal) {
    drawGoal(ctx, store.goal, info, view, false, store.planStatus === 'NO_PATH' ? COLORS.err : COLORS.robot1)
  }
  if (input.draftGoal) {
    // 끄는 동안: 벽·미지·지도 밖이면 빨간색 (놓아도 발행하지 않음)
    const g = input.draftGoal
    const bad = !map || cellProblemAt(g.x, g.y, map.info, map.data) != null
    drawGoal(ctx, g, info, view, true, bad ? COLORS.err : COLORS.robot1)
  }
  for (const id of [1, 2] as RobotId[]) {
    const r = store.robots[id]
    if (!r.hasPose) continue
    const st = robotStatusText(id, store.robotTask[id], r.online, id === 1 ? store.planStatus : store.planStatus2)
    drawRobot(ctx, id, r, info, view, st)
  }

  drawScaleBar(ctx, info, view, height)
  // 지도 origin 이 회전된 경우에만 북쪽(+y) 표시
  if (Math.abs(info.originYaw) > 1e-3) drawNorth(ctx, info, view, width)
}

function worldPolyline(ctx: CanvasRenderingContext2D, pts: Point[], w2c: (x: number, y: number) => Point, minStepSq = 0): Point {
  const first = w2c(pts[0].x, pts[0].y)
  ctx.beginPath()
  ctx.moveTo(first.x, first.y)
  let lx = first.x
  let ly = first.y
  let last = first
  for (let i = 1; i < pts.length; i++) {
    const p = w2c(pts[i].x, pts[i].y)
    last = p
    if (minStepSq > 0 && i < pts.length - 1) {
      const dx = p.x - lx
      const dy = p.y - ly
      if (dx * dx + dy * dy < minStepSq) continue
    }
    ctx.lineTo(p.x, p.y)
    lx = p.x
    ly = p.y
  }
  if (last.x !== lx || last.y !== ly) ctx.lineTo(last.x, last.y)
  return last
}

function drawGrid(ctx: CanvasRenderingContext2D, info: MapInfo, view: View) {
  const b = worldBounds(info)
  const pxPerM = view.scale / info.resolution
  const step = pxPerM >= 6 ? 1 : 5
  ctx.lineWidth = 1
  const line = (a: Point, c: Point, color: string) => {
    ctx.strokeStyle = color
    ctx.beginPath()
    ctx.moveTo(Math.round(a.x) + 0.5, Math.round(a.y) + 0.5)
    ctx.lineTo(Math.round(c.x) + 0.5, Math.round(c.y) + 0.5)
    ctx.stroke()
  }
  const color = (i: number) => (i === 0 ? '#94a3b8' : i % 5 === 0 ? '#cbd5e1' : '#e2e8f0')
  for (let i = Math.ceil(b.xmin); i <= Math.floor(b.xmax); i++) {
    if (i % step === 0) line(worldToCanvas(i, b.ymin, info, view), worldToCanvas(i, b.ymax, info, view), color(i))
  }
  for (let j = Math.ceil(b.ymin); j <= Math.floor(b.ymax); j++) {
    if (j % step === 0) line(worldToCanvas(b.xmin, j, info, view), worldToCanvas(b.xmax, j, info, view), color(j))
  }
}

function drawTrail(ctx: CanvasRenderingContext2D, pts: Point[], w2c: (x: number, y: number) => Point, color: string) {
  ctx.lineCap = 'round'
  ctx.lineJoin = 'round'
  ctx.setLineDash([])
  worldPolyline(ctx, pts, w2c, 2.25) // 1.5 px 미만 중복 세그먼트 생략 (20,000점 궤적 성능 보호)
  ctx.globalAlpha = 0.35 // 지나온 길은 옅게 (계획 경로보다 눈에 덜 띄게)
  ctx.strokeStyle = color
  ctx.lineWidth = 3
  ctx.stroke()
  ctx.globalAlpha = 1
}

function drawPlan(ctx: CanvasRenderingContext2D, pts: Point[], w2c: (x: number, y: number) => Point, color: string) {
  ctx.lineCap = 'round'
  ctx.setLineDash([4, 5])
  const g = worldPolyline(ctx, pts, w2c, 1.0)
  ctx.globalAlpha = 0.9
  ctx.strokeStyle = color
  ctx.lineWidth = 1.75
  ctx.stroke()
  ctx.setLineDash([])
  ctx.beginPath()
  ctx.arc(g.x, g.y, 4.5, 0, Math.PI * 2)
  ctx.fillStyle = COLORS.surface
  ctx.fill()
  ctx.lineWidth = 1.75
  ctx.stroke()
  ctx.globalAlpha = 1
}

/** 목표 마커: 동심원 + 방향 화살표. 방향은 로봇과 같이 1 m 앞 점을 변환해 구한다. */
function drawGoal(ctx: CanvasRenderingContext2D, g: GoalPose, info: MapInfo, view: View, draft: boolean,
  color: string) {
  const c = worldToCanvas(g.x, g.y, info, view)
  const tip = worldToCanvas(g.x + Math.cos(g.yaw), g.y + Math.sin(g.yaw), info, view)
  const n = Math.hypot(tip.x - c.x, tip.y - c.y) || 1
  const dx = (tip.x - c.x) / n
  const dy = (tip.y - c.y) / n
  ctx.globalAlpha = draft ? 0.7 : 1
  ctx.setLineDash(draft ? [3, 3] : [])

  ctx.beginPath()
  ctx.arc(c.x, c.y, 11, 0, Math.PI * 2)
  ctx.globalAlpha = draft ? 0.12 : 0.16
  ctx.fillStyle = color
  ctx.fill()
  ctx.globalAlpha = draft ? 0.7 : 1
  ctx.strokeStyle = color
  ctx.lineWidth = 1.75
  ctx.stroke()
  ctx.setLineDash([])

  // 방향 화살표: 중심에서 28 px
  const L = 28
  const ex = c.x + dx * L
  const ey = c.y + dy * L
  ctx.beginPath()
  ctx.moveTo(c.x, c.y)
  ctx.lineTo(ex - dx * 6, ey - dy * 6)
  ctx.lineWidth = 2
  ctx.stroke()
  ctx.beginPath()
  ctx.moveTo(ex, ey)
  ctx.lineTo(ex - dx * 8 - dy * 5, ey - dy * 8 + dx * 5)
  ctx.lineTo(ex - dx * 8 + dy * 5, ey - dy * 8 - dx * 5)
  ctx.closePath()
  ctx.fillStyle = color
  ctx.fill()

  ctx.beginPath()
  ctx.arc(c.x, c.y, 3, 0, Math.PI * 2)
  ctx.fill()
  ctx.globalAlpha = 1
}

const TONE_COLORS: Record<StatusTone, string> = {
  active: COLORS.text, ok: COLORS.ok, warn: COLORS.warn, err: COLORS.err, neutral: COLORS.text2,
}

function drawRobot(
  ctx: CanvasRenderingContext2D, id: RobotId, r: RobotState, info: MapInfo, view: View,
  st: { text: string; tone: StatusTone },
) {
  const c = worldToCanvas(r.x, r.y, info, view)
  // 방향: map 좌표에서 1 m 앞 점을 변환해 구한다 (y 반전·origin yaw 자동 반영)
  const tip = worldToCanvas(r.x + Math.cos(r.yaw), r.y + Math.sin(r.yaw), info, view)
  let dx = tip.x - c.x
  let dy = tip.y - c.y
  const n = Math.hypot(dx, dy)
  if (n > 1e-9) {
    dx /= n
    dy /= n
  } else {
    dx = 1
    dy = 0
  }
  const px = -dy
  const py = dx
  const L = 20
  const color = r.online ? ROBOT_COLORS[id] : COLORS.offline

  ctx.beginPath()
  ctx.arc(c.x, c.y, 15, 0, Math.PI * 2)
  ctx.globalAlpha = 0.16
  ctx.fillStyle = color
  ctx.fill()
  ctx.globalAlpha = 1

  ctx.beginPath()
  ctx.moveTo(c.x + dx * 0.6 * L, c.y + dy * 0.6 * L)
  ctx.lineTo(c.x - dx * 0.4 * L + px * 0.38 * L, c.y - dy * 0.4 * L + py * 0.38 * L)
  ctx.lineTo(c.x - dx * 0.15 * L, c.y - dy * 0.15 * L)
  ctx.lineTo(c.x - dx * 0.4 * L - px * 0.38 * L, c.y - dy * 0.4 * L - py * 0.38 * L)
  ctx.closePath()
  ctx.fillStyle = color
  ctx.fill()
  ctx.lineJoin = 'round'
  ctx.strokeStyle = COLORS.bg
  ctx.lineWidth = 1.5
  ctx.stroke()

  // 이름표 "정찰로봇 · 탐색 중": 정찰로봇은 위, 보급로봇은 아래 (붙어 있어도 안 겹치게)
  const name = ROBOT_NAMES[id]
  const sep = '  ·  '
  ctx.textBaseline = 'middle'
  ctx.textAlign = 'left'
  ctx.font = `700 11px ${FONT}`
  const nw = ctx.measureText(name).width
  ctx.font = `600 11px ${FONT}`
  const sw = ctx.measureText(sep).width
  const stw = ctx.measureText(st.text).width
  const tw = nw + sw + stw + 14
  const ty = id === 1 ? c.y - 25 : c.y + 25
  const x0 = c.x - tw / 2
  ctx.beginPath()
  ctx.roundRect(x0, ty - 10, tw, 20, 6)
  ctx.fillStyle = 'rgba(255,255,255,0.96)'
  ctx.fill()
  if (st.tone === 'warn' || st.tone === 'err') {
    ctx.strokeStyle = TONE_COLORS[st.tone]
    ctx.lineWidth = 1
    ctx.stroke()
  }
  let x = x0 + 7
  ctx.font = `700 11px ${FONT}`
  ctx.fillStyle = color
  ctx.fillText(name, x, ty + 0.5)
  x += nw
  ctx.font = `600 11px ${FONT}`
  ctx.fillStyle = COLORS.text3
  ctx.fillText(sep, x, ty + 0.5)
  x += sw
  ctx.fillStyle = TONE_COLORS[st.tone]
  ctx.fillText(st.text, x, ty + 0.5)
}

/** pulse 가 null 이면 퍼지는 원 없이 그린다 (취소된 후보) */
function drawVictim(ctx: CanvasRenderingContext2D, c: Point, label: number | string, pulse: number | null, color: string) {
  if (pulse != null) {
    ctx.beginPath()
    ctx.arc(c.x, c.y, 9 + 14 * pulse, 0, Math.PI * 2)
    ctx.strokeStyle = color
    ctx.globalAlpha = 0.6 * (1 - pulse)
    ctx.lineWidth = 1.5
    ctx.stroke()
    ctx.globalAlpha = 1
  }
  ctx.beginPath()
  ctx.arc(c.x, c.y, 9, 0, Math.PI * 2)
  ctx.fillStyle = color
  ctx.fill()
  ctx.strokeStyle = COLORS.bg
  ctx.lineWidth = 1.5
  ctx.stroke()
  ctx.fillStyle = '#ffffff'
  ctx.font = `700 11px ${FONT}`
  ctx.textAlign = 'center'
  ctx.textBaseline = 'middle'
  ctx.fillText(String(label), c.x, c.y + 0.5)
}

function drawScaleBar(ctx: CanvasRenderingContext2D, info: MapInfo, view: View, height: number) {
  const pxPerM = view.scale / info.resolution
  let m = 1
  for (const cand of [0.5, 1, 2, 5, 10, 20, 50, 100]) {
    m = cand
    if (cand * pxPerM >= 60) break
  }
  const len = m * pxPerM
  const x0 = 16
  const y0 = height - 60 // keep the scale above the map legend and zoom controls
  ctx.strokeStyle = COLORS.text2
  ctx.lineWidth = 1.5
  ctx.beginPath()
  ctx.moveTo(x0, y0 - 4)
  ctx.lineTo(x0, y0)
  ctx.lineTo(x0 + len, y0)
  ctx.lineTo(x0 + len, y0 - 4)
  ctx.stroke()
  ctx.fillStyle = COLORS.text2
  ctx.font = `500 11px ${FONT}`
  ctx.textAlign = 'left'
  ctx.textBaseline = 'bottom'
  ctx.fillText(`${m} m`, x0 + len + 6, y0 + 1)
}

function drawNorth(ctx: CanvasRenderingContext2D, info: MapInfo, view: View, width: number) {
  const a = worldToCanvas(0, 0, info, view)
  const b = worldToCanvas(0, 1, info, view)
  const n = Math.hypot(b.x - a.x, b.y - a.y) || 1
  const dx = (b.x - a.x) / n
  const dy = (b.y - a.y) / n
  const cx = width - 24
  const cy = 64 // 오른쪽 위 경로 상태 배지 아래
  ctx.beginPath()
  ctx.moveTo(cx + dx * 10, cy + dy * 10)
  ctx.lineTo(cx - dy * 4, cy + dx * 4)
  ctx.lineTo(cx + dy * 4, cy - dx * 4)
  ctx.closePath()
  ctx.fillStyle = COLORS.text2
  ctx.fill()
}
