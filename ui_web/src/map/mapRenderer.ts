import type { AresStore, RobotId, RobotState } from '../ros/store'
import type { Victim } from '../ros/victimTracker'
import { COLORS, ROBOT_COLORS } from '../theme'
import { DEFAULT_MAP_INFO, worldBounds, worldToCanvas, type MapInfo, type Point, type View } from './mapGeometry'

const FONT = "'Pretendard', 'Noto Sans KR', 'Noto Sans CJK KR', 'Apple SD Gothic Neo', 'Malgun Gothic', sans-serif"
const MONO = "'JetBrains Mono', 'D2Coding', 'DejaVu Sans Mono', Menlo, Consolas, monospace"

export interface RenderInput {
  store: AresStore
  view: View
  width: number
  height: number
  cursor: Point | null
  timeMs: number
}

/** 지도 캔버스 한 장면을 그린다. 좌표 변환은 모두 worldToCanvas 를 거친다. */
export function renderMap(ctx: CanvasRenderingContext2D, input: RenderInput): void {
  const { store, view, width, height } = input
  const map = store.map
  const info = map?.info ?? DEFAULT_MAP_INFO
  const w2c = (x: number, y: number) => worldToCanvas(x, y, info, view)

  ctx.fillStyle = COLORS.bg
  ctx.fillRect(0, 0, width, height)

  const imgW = info.width * view.scale
  const imgH = info.height * view.scale
  if (map) {
    ctx.imageSmoothingEnabled = view.scale < 1
    ctx.drawImage(map.image, view.offsetX, view.offsetY, imgW, imgH)
  } else {
    ctx.fillStyle = COLORS.panel
    ctx.fillRect(view.offsetX, view.offsetY, imgW, imgH)
    drawGrid(ctx, info, view)
  }

  const r1 = store.robots[1]
  if (r1.trail.length >= 2) drawTrail(ctx, r1.trail.map((p) => w2c(p.x, p.y)), COLORS.robot1)
  for (const id of [1, 2] as RobotId[]) {
    const r = store.robots[id]
    if (r.plan.length >= 2) drawPlan(ctx, r.plan.map((p) => w2c(p.x, p.y)), ROBOT_COLORS[id])
  }
  const pulse = (input.timeMs % 1600) / 1600
  for (const v of store.victims) drawVictim(ctx, w2c(v.x, v.y), v, pulse)
  for (const id of [1, 2] as RobotId[]) {
    const r = store.robots[id]
    if (r.hasPose) drawRobot(ctx, id, r, info, view)
  }

  drawScaleBar(ctx, info, view, height)
  drawNorth(ctx, info, view, width, height)
  if (input.cursor) drawCursor(ctx, input.cursor)
  if (!map) drawBanner(ctx, width, '지도(/map) 수신 대기 중 · 1 m 격자')
}

function roundRect(ctx: CanvasRenderingContext2D, x: number, y: number, w: number, h: number,
  r: number, fill: string, stroke?: string) {
  ctx.beginPath()
  ctx.roundRect(x, y, w, h, r)
  ctx.fillStyle = fill
  ctx.fill()
  if (stroke) {
    ctx.strokeStyle = stroke
    ctx.lineWidth = 1
    ctx.stroke()
  }
}

function polyline(ctx: CanvasRenderingContext2D, pts: Point[]) {
  ctx.beginPath()
  ctx.moveTo(pts[0].x, pts[0].y)
  for (let i = 1; i < pts.length; i++) ctx.lineTo(pts[i].x, pts[i].y)
}

function drawGrid(ctx: CanvasRenderingContext2D, info: MapInfo, view: View) {
  const b = worldBounds(info)
  const pxPerM = view.scale / info.resolution
  const step = pxPerM >= 6 ? 1 : 5
  const line = (a: Point, c: Point, color: string, w: number) => {
    ctx.strokeStyle = color
    ctx.lineWidth = w
    ctx.beginPath()
    ctx.moveTo(a.x, a.y)
    ctx.lineTo(c.x, c.y)
    ctx.stroke()
  }
  const color = (i: number) => (i === 0 ? '#35506b' : i % 5 === 0 ? '#263646' : '#1b2733')
  for (let i = Math.ceil(b.xmin); i <= Math.floor(b.xmax); i++) {
    if (i % step) continue
    line(worldToCanvas(i, b.ymin, info, view), worldToCanvas(i, b.ymax, info, view), color(i), i === 0 ? 1.5 : 1)
  }
  for (let j = Math.ceil(b.ymin); j <= Math.floor(b.ymax); j++) {
    if (j % step) continue
    line(worldToCanvas(b.xmin, j, info, view), worldToCanvas(b.xmax, j, info, view), color(j), j === 0 ? 1.5 : 1)
  }
}

function drawTrail(ctx: CanvasRenderingContext2D, pts: Point[], color: string) {
  ctx.lineCap = 'round'
  ctx.lineJoin = 'round'
  ctx.setLineDash([])
  polyline(ctx, pts)
  ctx.strokeStyle = color + '33'
  ctx.lineWidth = 9
  ctx.stroke()
  ctx.strokeStyle = color
  ctx.lineWidth = 2.6
  ctx.stroke()
}

function drawPlan(ctx: CanvasRenderingContext2D, pts: Point[], color: string) {
  ctx.lineCap = 'round'
  ctx.setLineDash([6, 5])
  polyline(ctx, pts)
  ctx.strokeStyle = color
  ctx.lineWidth = 2
  ctx.stroke()
  ctx.setLineDash([])
  const g = pts[pts.length - 1]
  ctx.beginPath()
  ctx.arc(g.x, g.y, 6, 0, Math.PI * 2)
  ctx.stroke()
  ctx.beginPath()
  ctx.arc(g.x, g.y, 2.2, 0, Math.PI * 2)
  ctx.fillStyle = color
  ctx.fill()
}

function drawRobot(ctx: CanvasRenderingContext2D, id: RobotId, r: RobotState, info: MapInfo, view: View) {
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
  const L = 24
  const color = r.online ? ROBOT_COLORS[id] : COLORS.offline

  ctx.beginPath()
  ctx.arc(c.x, c.y, L * 0.85, 0, Math.PI * 2)
  ctx.fillStyle = color + '33'
  ctx.fill()
  ctx.strokeStyle = color + '77'
  ctx.lineWidth = 1.2
  ctx.stroke()

  ctx.beginPath()
  ctx.moveTo(c.x + dx * 0.62 * L, c.y + dy * 0.62 * L)
  ctx.lineTo(c.x - dx * 0.4 * L + px * 0.4 * L, c.y - dy * 0.4 * L + py * 0.4 * L)
  ctx.lineTo(c.x - dx * 0.12 * L, c.y - dy * 0.12 * L)
  ctx.lineTo(c.x - dx * 0.4 * L - px * 0.4 * L, c.y - dy * 0.4 * L - py * 0.4 * L)
  ctx.closePath()
  ctx.fillStyle = color
  ctx.fill()
  ctx.strokeStyle = COLORS.bg
  ctx.lineWidth = 1.6
  ctx.stroke()

  const text = r.online ? `${id}호기` : `${id}호기 · 끊김`
  ctx.font = `700 11px ${FONT}`
  const tw = ctx.measureText(text).width + 14
  const th = 18
  // 두 로봇이 붙어 있어도 겹치지 않게 1호기는 위, 2호기는 아래에 이름표
  const ty = id === 1 ? c.y - L - th + 2 : c.y + L - 2
  roundRect(ctx, c.x - tw / 2, ty, tw, th, th / 2, 'rgba(11,16,22,0.86)', color)
  ctx.fillStyle = color
  ctx.textAlign = 'center'
  ctx.textBaseline = 'middle'
  ctx.fillText(text, c.x, ty + th / 2 + 0.5)
}

function drawVictim(ctx: CanvasRenderingContext2D, c: Point, v: Victim, pulse: number) {
  ctx.beginPath()
  ctx.arc(c.x, c.y, 10 + 18 * pulse, 0, Math.PI * 2)
  ctx.strokeStyle = `rgba(255,77,94,${(0.8 * (1 - pulse)).toFixed(3)})`
  ctx.lineWidth = 2
  ctx.stroke()
  ctx.beginPath()
  ctx.arc(c.x, c.y, 15, 0, Math.PI * 2)
  ctx.fillStyle = 'rgba(255,77,94,0.24)'
  ctx.fill()
  ctx.beginPath()
  ctx.arc(c.x, c.y, 10, 0, Math.PI * 2)
  ctx.fillStyle = COLORS.victim
  ctx.fill()
  ctx.strokeStyle = '#ffffff'
  ctx.lineWidth = 2
  ctx.stroke()
  ctx.fillStyle = '#ffffff'
  ctx.font = `800 11px ${FONT}`
  ctx.textAlign = 'center'
  ctx.textBaseline = 'middle'
  ctx.fillText(String(v.id), c.x, c.y + 0.5)
}

function drawScaleBar(ctx: CanvasRenderingContext2D, info: MapInfo, view: View, height: number) {
  const pxPerM = view.scale / info.resolution
  let m = 1
  for (const cand of [0.5, 1, 2, 5, 10, 20, 50, 100]) {
    m = cand
    if (cand * pxPerM >= 70) break
  }
  const len = m * pxPerM
  const x0 = 18
  const y0 = height - 18
  roundRect(ctx, x0 - 8, y0 - 24, len + 16, 32, 6, 'rgba(11,16,22,0.8)', COLORS.border)
  ctx.strokeStyle = COLORS.text
  ctx.lineWidth = 2
  ctx.beginPath()
  ctx.moveTo(x0, y0 - 5)
  ctx.lineTo(x0, y0)
  ctx.lineTo(x0 + len, y0)
  ctx.lineTo(x0 + len, y0 - 5)
  ctx.stroke()
  ctx.fillStyle = COLORS.text
  ctx.font = `700 11px ${FONT}`
  ctx.textAlign = 'center'
  ctx.textBaseline = 'middle'
  ctx.fillText(`${m} m`, x0 + len / 2, y0 - 13)
}

/** map +y(북) 방향 표시. origin yaw 가 있으면 함께 돈다. */
function drawNorth(ctx: CanvasRenderingContext2D, info: MapInfo, view: View, width: number,
  height: number) {
  const a = worldToCanvas(0, 0, info, view)
  const b = worldToCanvas(0, 1, info, view)
  const n = Math.hypot(b.x - a.x, b.y - a.y) || 1
  const dx = (b.x - a.x) / n
  const dy = (b.y - a.y) / n
  const cx = width - 32
  const cy = height - 48
  ctx.beginPath()
  ctx.arc(cx, cy, 18, 0, Math.PI * 2)
  ctx.fillStyle = 'rgba(11,16,22,0.8)'
  ctx.fill()
  ctx.strokeStyle = COLORS.border
  ctx.lineWidth = 1
  ctx.stroke()
  const tri = (sx: number, sy: number, color: string) => {
    ctx.beginPath()
    ctx.moveTo(cx + sx * 11, cy + sy * 11)
    ctx.lineTo(cx - dy * 5, cy + dx * 5)
    ctx.lineTo(cx + dy * 5, cy - dx * 5)
    ctx.closePath()
    ctx.fillStyle = color
    ctx.fill()
  }
  tri(dx, dy, COLORS.err)
  tri(-dx, -dy, COLORS.muted)
  ctx.fillStyle = COLORS.text
  ctx.font = `700 10px ${FONT}`
  ctx.textAlign = 'center'
  ctx.textBaseline = 'top'
  ctx.fillText('N (+y)', cx, cy + 21)
}

function drawCursor(ctx: CanvasRenderingContext2D, p: Point) {
  const text = `x ${p.x.toFixed(2).padStart(7)}   y ${p.y.toFixed(2).padStart(7)}  m`
  ctx.font = `12px ${MONO}`
  const w = ctx.measureText(text).width + 18
  roundRect(ctx, 12, 12, w, 26, 6, 'rgba(11,16,22,0.85)', COLORS.border)
  ctx.fillStyle = COLORS.text
  ctx.textAlign = 'left'
  ctx.textBaseline = 'middle'
  ctx.fillText(text, 21, 25.5)
}

function drawBanner(ctx: CanvasRenderingContext2D, width: number, text: string) {
  ctx.font = `700 13px ${FONT}`
  const w = ctx.measureText(text).width + 32
  roundRect(ctx, (width - w) / 2, 18, w, 30, 15, 'rgba(11,16,22,0.88)', COLORS.accent)
  ctx.fillStyle = COLORS.accent
  ctx.textAlign = 'center'
  ctx.textBaseline = 'middle'
  ctx.fillText(text, width / 2, 33.5)
}
