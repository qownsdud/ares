/**
 * map 좌표 ↔ 캔버스 픽셀 변환 (Critical Point: 좌표 정렬).
 *
 * 규약 (src/ares_ui/ares_ui/map_geometry.py 와 같음)
 * - map 좌표: REP-103, x 오른쪽(동), y 위쪽(북), 단위 m.
 * - OccupancyGrid: data[row * width + col]. 셀 (0,0) 의 모서리가 info.origin 이고
 *   row 는 origin 의 +y 방향으로 증가한다. origin 은 yaw 회전을 가질 수 있다.
 * - 지도 이미지: 좌상단이 (0,0), u 오른쪽, v 아래쪽. 그리드 row 0 이 이미지 맨 아래 줄 (y 축 반전).
 * - 캔버스: 지도 이미지를 offset 위치에 scale 배(셀 1개 = scale CSS px)로 그린다.
 */

export interface Point {
  x: number
  y: number
}

export interface MapInfo {
  originX: number
  originY: number
  originYaw: number
  resolution: number
  width: number
  height: number
}

/** 화면 상태: 셀 1개가 scale CSS px, 지도 이미지 좌상단이 (offsetX, offsetY). */
export interface View {
  scale: number
  offsetX: number
  offsetY: number
}

/** /map 을 아직 받지 못했을 때 격자를 그릴 기본 영역 (50 m x 30 m). */
export const DEFAULT_MAP_INFO: MapInfo = {
  originX: -25,
  originY: -15,
  originYaw: 0,
  resolution: 0.05,
  width: 1000,
  height: 600,
}

/**
 * map 좌표 (x, y) [m] → 캔버스 픽셀 [CSS px].
 * 1) origin 기준 상대 위치 2) origin yaw 만큼 역회전 3) resolution 으로 셀 단위
 * 4) y 축 반전 5) view 의 scale/offset 적용.
 */
export function worldToCanvas(x: number, y: number, map: MapInfo, view: View): Point {
  if (!(map.resolution > 0)) throw new RangeError('resolution must be positive')
  const dx = x - map.originX
  const dy = y - map.originY
  const c = Math.cos(map.originYaw)
  const s = Math.sin(map.originYaw)
  const gx = (c * dx + s * dy) / map.resolution
  const gy = (-s * dx + c * dy) / map.resolution
  return {
    x: view.offsetX + gx * view.scale,
    y: view.offsetY + (map.height - gy) * view.scale,
  }
}

/** 캔버스 픽셀 → map 좌표. worldToCanvas 의 역변환. */
export function canvasToWorld(px: number, py: number, map: MapInfo, view: View): Point {
  if (!(map.resolution > 0)) throw new RangeError('resolution must be positive')
  const gx = ((px - view.offsetX) / view.scale) * map.resolution
  const gy = (map.height - (py - view.offsetY) / view.scale) * map.resolution
  const c = Math.cos(map.originYaw)
  const s = Math.sin(map.originYaw)
  return { x: map.originX + c * gx - s * gy, y: map.originY + s * gx + c * gy }
}

/** 지도 전체가 캔버스(w x h)에 들어오도록 가운데 맞춤. */
export function fitView(map: MapInfo, w: number, h: number, margin = 16): View {
  const availW = Math.max(w - 2 * margin, 10)
  const availH = Math.max(h - 2 * margin, 10)
  const scale = Math.min(availW / map.width, availH / map.height)
  return {
    scale,
    offsetX: (w - map.width * scale) / 2,
    offsetY: (h - map.height * scale) / 2,
  }
}

/** 캔버스 점 (cx, cy) 를 고정한 채 확대/축소. */
export function zoomAt(view: View, factor: number, cx: number, cy: number,
  minScale = 0.02, maxScale = 200): View {
  const scale = Math.min(Math.max(view.scale * factor, minScale), maxScale)
  const f = scale / view.scale
  return {
    scale,
    offsetX: cx - (cx - view.offsetX) * f,
    offsetY: cy - (cy - view.offsetY) * f,
  }
}

/** 지도 네 모서리의 map 좌표 범위. */
export function worldBounds(map: MapInfo) {
  const unit: View = { scale: 1, offsetX: 0, offsetY: 0 }
  const corners = [
    canvasToWorld(0, 0, map, unit),
    canvasToWorld(map.width, 0, map, unit),
    canvasToWorld(0, map.height, map, unit),
    canvasToWorld(map.width, map.height, map, unit),
  ]
  const xs = corners.map((p) => p.x)
  const ys = corners.map((p) => p.y)
  return { xmin: Math.min(...xs), ymin: Math.min(...ys), xmax: Math.max(...xs), ymax: Math.max(...ys) }
}

export function yawFromQuaternion(q: { x: number; y: number; z: number; w: number }): number {
  return Math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
}

/** 목표 자세: map 좌표 [m] 와 방향 yaw [rad] (+x 기준, 반시계 +). */
export interface GoalPose {
  x: number
  y: number
  yaw: number
}

/**
 * 지도 위 누른 점(start)과 뗀 점(end) [캔버스 px] → 목표 자세.
 * 위치는 누른 점, 방향은 누른 점 → 뗀 점. 둘 다 canvasToWorld(worldToCanvas 의 역변환)로
 * map 좌표로 바꾼 뒤 계산하므로 y 반전·origin yaw·확대/이동이 모두 반영된다.
 * 드래그가 minDragPx 보다 짧으면(그냥 클릭) 방향은 defaultYaw.
 */
export function goalFromDrag(start: Point, end: Point, map: MapInfo, view: View,
  minDragPx = 8, defaultYaw = 0): GoalPose {
  const p = canvasToWorld(start.x, start.y, map, view)
  if (Math.hypot(end.x - start.x, end.y - start.y) < minDragPx) return { x: p.x, y: p.y, yaw: defaultYaw }
  const q = canvasToWorld(end.x, end.y, map, view)
  return { x: p.x, y: p.y, yaw: Math.atan2(q.y - p.y, q.x - p.x) }
}

/** yaw [rad] → z 축 회전 쿼터니언. */
export function quaternionFromYaw(yaw: number): { x: number; y: number; z: number; w: number } {
  return { x: 0, y: 0, z: Math.sin(yaw / 2), w: Math.cos(yaw / 2) }
}

export type Rgb = readonly [number, number, number]

export interface MapPalette {
  free: Rgb
  occupied: Rgb
  unknown: Rgb
}

/**
 * OccupancyGrid.data → RGBA 바이트 (이미지 위쪽 줄부터).
 * 그리드 row 0 이 이미지 맨 아래 줄이 되도록 줄 순서를 뒤집는다.
 * 0 = free, 100 = occupied, 그 사이는 보간, -1 (또는 범위 밖) = unknown.
 */
export function occupancyToRgba(data: ArrayLike<number>, width: number, height: number,
  palette: MapPalette): Uint8ClampedArray<ArrayBuffer> {
  if (data.length !== width * height) {
    throw new RangeError(`data length ${data.length} != width*height ${width * height}`)
  }
  const lut = new Uint8ClampedArray(256 * 3)
  for (let u = 0; u < 256; u++) {
    const v = u >= 128 ? u - 256 : u // int8 로 해석
    for (let i = 0; i < 3; i++) {
      lut[u * 3 + i] = v < 0 || v > 100
        ? palette.unknown[i]
        : Math.round(palette.free[i] + ((palette.occupied[i] - palette.free[i]) * v) / 100)
    }
  }
  const out = new Uint8ClampedArray(width * height * 4)
  for (let row = 0; row < height; row++) {
    const imgRow = height - 1 - row
    for (let col = 0; col < width; col++) {
      const u = data[row * width + col] & 0xff
      const o = (imgRow * width + col) * 4
      out[o] = lut[u * 3]
      out[o + 1] = lut[u * 3 + 1]
      out[o + 2] = lut[u * 3 + 2]
      out[o + 3] = 255
    }
  }
  return out
}
