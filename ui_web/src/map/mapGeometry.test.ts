import { describe, expect, it } from 'vitest'
import {
  canvasToWorld, cellProblemAt, cellToWorld, fitView, goalFromDrag, occupancyToRgba, quaternionFromYaw,
  toInt8, worldBounds, worldToCanvas, worldToCell, yawFromQuaternion, zoomAt,
  type MapInfo, type MapPalette, type View,
} from './mapGeometry'

const ID: View = { scale: 1, offsetX: 0, offsetY: 0 }
const map = (o: Partial<MapInfo> = {}): MapInfo => ({
  originX: 0, originY: 0, originYaw: 0, resolution: 1, width: 10, height: 10, ...o,
})
// 40 x 20 m, 0.05 m/칸, origin (-20, -10) -> 800 x 400 셀 (ui_mock 지도)
const HOSPITAL = map({ originX: -20, originY: -10, resolution: 0.05, width: 800, height: 400 })

function close(p: { x: number; y: number }, x: number, y: number, digits = 9) {
  expect(p.x).toBeCloseTo(x, digits)
  expect(p.y).toBeCloseTo(y, digits)
}

describe('worldToCanvas (Critical Point: 좌표 정렬)', () => {
  it('origin 은 이미지 좌하단 모서리', () => {
    close(worldToCanvas(0, 0, map(), ID), 0, 10)
  })

  it('y 축은 반전된다 (map 에서 위로 = 캔버스에서 위로)', () => {
    const low = worldToCanvas(0, 1, map(), ID)
    const high = worldToCanvas(0, 5, map(), ID)
    expect(high.y).toBeLessThan(low.y)
    expect(low.y).toBeCloseTo(9)
    expect(high.y).toBeCloseTo(5)
  })

  it('x 축은 반전되지 않는다', () => {
    expect(worldToCanvas(1, 0, map(), ID).x).toBeCloseTo(1)
    expect(worldToCanvas(5, 0, map(), ID).x).toBeCloseTo(5)
  })

  it('origin 오프셋과 resolution', () => {
    close(worldToCanvas(-20, -10, HOSPITAL, ID), 0, 400) // 좌하단
    close(worldToCanvas(20, 10, HOSPITAL, ID), 800, 0) // 우상단
    close(worldToCanvas(-20, 10, HOSPITAL, ID), 0, 0) // 좌상단
    close(worldToCanvas(0, 0, HOSPITAL, ID), 400, 200) // 가운데
    close(worldToCanvas(1, 1, HOSPITAL, ID), 420, 180) // 1 m = 20 셀
  })

  it('셀 (0,0) 중심은 이미지 맨 아래 줄 픽셀 중심', () => {
    close(worldToCanvas(-20 + 0.025, -10 + 0.025, HOSPITAL, ID), 0.5, 399.5)
  })

  it('view 의 scale 과 offset 을 적용한다', () => {
    const view: View = { scale: 2, offsetX: 30, offsetY: 40 }
    close(worldToCanvas(0, 0, HOSPITAL, view), 30 + 400 * 2, 40 + 200 * 2)
    close(worldToCanvas(-20, 10, HOSPITAL, view), 30, 40)
  })

  it('origin yaw 90도: 그리드 +col = map +y, 그리드 +row = map -x', () => {
    const m = map({ originYaw: Math.PI / 2 })
    close(worldToCanvas(0, 3, m, ID), 3, 10)
    close(worldToCanvas(-2, 0, m, ID), 0, 8)
  })

  it('resolution 이 0 이하면 오류', () => {
    expect(() => worldToCanvas(0, 0, map({ resolution: 0 }), ID)).toThrow(RangeError)
  })

  const yaws = [0, 0.3, Math.PI / 2, -2, Math.PI]
  const points: [number, number][] = [[0, 0], [3.2, -1.7], [-25, 14.5]]
  const view: View = { scale: 1.7, offsetX: -12.5, offsetY: 33 }
  for (const yaw of yaws) {
    for (const [x, y] of points) {
      it(`왕복 변환 yaw=${yaw.toFixed(2)} (${x}, ${y})`, () => {
        const m = map({ originX: -5, originY: 2.5, resolution: 0.05, height: 321, originYaw: yaw })
        const c = worldToCanvas(x, y, m, view)
        close(canvasToWorld(c.x, c.y, m, view), x, y)
      })
    }
  }
})

describe('view 보조 함수', () => {
  it('worldBounds', () => {
    const b = worldBounds(HOSPITAL)
    expect(b.xmin).toBeCloseTo(-20)
    expect(b.ymin).toBeCloseTo(-10)
    expect(b.xmax).toBeCloseTo(20)
    expect(b.ymax).toBeCloseTo(10)
  })

  it('fitView 는 지도를 가운데에 맞춘다', () => {
    const v = fitView(HOSPITAL, 1000, 600, 0)
    expect(v.scale).toBeCloseTo(1.25) // 1000/800 = 1.25, 600/400 = 1.5 -> 1.25
    close(worldToCanvas(0, 0, HOSPITAL, v), 500, 300)
  })

  it('zoomAt 은 기준점 아래 map 좌표를 유지한다', () => {
    const v0: View = { scale: 1, offsetX: 10, offsetY: 20 }
    const before = canvasToWorld(300, 150, HOSPITAL, v0)
    const v1 = zoomAt(v0, 2.5, 300, 150)
    expect(v1.scale).toBeCloseTo(2.5)
    close(canvasToWorld(300, 150, HOSPITAL, v1), before.x, before.y)
  })

  it('쿼터니언 → yaw', () => {
    for (const yaw of [0, 0.7, -1.5, 3.1]) {
      const q = { x: 0, y: 0, z: Math.sin(yaw / 2), w: Math.cos(yaw / 2) }
      expect(yawFromQuaternion(q)).toBeCloseTo(yaw)
    }
  })
})

describe('occupancyToRgba', () => {
  const P: MapPalette = { free: [255, 255, 255], occupied: [0, 0, 0], unknown: [9, 9, 9] }

  it('줄 순서를 뒤집고 값을 색으로 바꾼다', () => {
    // row 0 (아래) = [free, occupied], row 1 (위) = [unknown, 50]
    const img = occupancyToRgba([0, 100, -1, 50], 2, 2, P)
    const px = (u: number, v: number) => Array.from(img.slice((v * 2 + u) * 4, (v * 2 + u) * 4 + 4))
    expect(px(0, 1)).toEqual([255, 255, 255, 255])
    expect(px(1, 1)).toEqual([0, 0, 0, 255])
    expect(px(0, 0)).toEqual([9, 9, 9, 255])
    expect(px(1, 0)).toEqual([128, 128, 128, 255])
  })

  it('Int8Array (CBOR 로 받은 data) 도 처리한다', () => {
    const img = occupancyToRgba(new Int8Array([-1, 100]), 2, 1, P)
    expect(Array.from(img.slice(0, 3))).toEqual([9, 9, 9])
    expect(Array.from(img.slice(4, 7))).toEqual([0, 0, 0])
  })

  it('셀의 캔버스 위치와 이미지 픽셀 위치가 일치한다', () => {
    const m = map({ originX: -1, originY: -1, resolution: 0.5, width: 4, height: 4 })
    const data = new Array(16).fill(0)
    const col = Math.floor((0.6 - m.originX) / m.resolution)
    const row = Math.floor((-0.7 - m.originY) / m.resolution)
    data[row * 4 + col] = 100
    const img = occupancyToRgba(data, 4, 4, P)
    const c = worldToCanvas(0.6, -0.7, m, ID)
    expect(img[(Math.floor(c.y) * 4 + Math.floor(c.x)) * 4]).toBe(0)
  })

  it('길이가 맞지 않으면 오류', () => {
    expect(() => occupancyToRgba([0, 0, 0], 2, 2, P)).toThrow(RangeError)
  })
})

describe('goalFromDrag (목표 지정: 캔버스 → map 역변환)', () => {
  const V: View = { scale: 1.7, offsetX: 33, offsetY: -12 } // 확대·이동된 화면
  const deg = (r: number) => (r * 180) / Math.PI

  it('클릭한 픽셀이 worldToCanvas 로 그 점에 그려지는 map 좌표가 된다', () => {
    for (const [x, y] of [[0, 0], [11.5, -6.2], [-18, -0.8], [19.9, 9.9]]) {
      const c = worldToCanvas(x, y, HOSPITAL, V)
      const g = goalFromDrag(c, c, HOSPITAL, V)
      close(g, x, y, 9)
    }
  })

  it('짧게 클릭하면 방향은 기본값(0°), 기본값 지정 가능', () => {
    const c = worldToCanvas(1, 2, HOSPITAL, V)
    expect(goalFromDrag(c, { x: c.x + 3, y: c.y - 3 }, HOSPITAL, V).yaw).toBe(0)
    expect(goalFromDrag(c, c, HOSPITAL, V, 8, 1.25).yaw).toBe(1.25)
  })

  it('화면 오른쪽 = 0°, 위 = 90°, 왼쪽 = 180°, 아래 = -90° (y 반전 반영)', () => {
    const c = worldToCanvas(0, 0, HOSPITAL, V)
    expect(deg(goalFromDrag(c, { x: c.x + 50, y: c.y }, HOSPITAL, V).yaw)).toBeCloseTo(0)
    expect(deg(goalFromDrag(c, { x: c.x, y: c.y - 50 }, HOSPITAL, V).yaw)).toBeCloseTo(90)
    expect(Math.abs(deg(goalFromDrag(c, { x: c.x - 50, y: c.y }, HOSPITAL, V).yaw))).toBeCloseTo(180)
    expect(deg(goalFromDrag(c, { x: c.x, y: c.y + 50 }, HOSPITAL, V).yaw)).toBeCloseTo(-90)
  })

  it('끌어 놓은 방향이 map 좌표의 방향과 같다 (임의 각도, origin yaw 포함)', () => {
    for (const originYaw of [0, 0.4, Math.PI / 2, -2.2]) {
      const m = { ...HOSPITAL, originYaw }
      for (const yaw of [-2.5, -1, 0.3, 1.2, 3]) {
        const [x, y] = [2.5, -1.5]
        const a = worldToCanvas(x, y, m, V)
        const b = worldToCanvas(x + 3 * Math.cos(yaw), y + 3 * Math.sin(yaw), m, V)
        const g = goalFromDrag(a, b, m, V)
        close(g, x, y, 9)
        expect(Math.atan2(Math.sin(g.yaw - yaw), Math.cos(g.yaw - yaw))).toBeCloseTo(0, 9)
      }
    }
  })

  it('quaternionFromYaw ↔ yawFromQuaternion 왕복', () => {
    for (const yaw of [-3, -1.57, 0, 0.5, 2, 3.1]) {
      const q = quaternionFromYaw(yaw)
      expect(q.x).toBe(0)
      expect(q.y).toBe(0)
      expect(Math.hypot(q.z, q.w)).toBeCloseTo(1, 12)
      expect(yawFromQuaternion(q)).toBeCloseTo(yaw, 9)
    }
  })
})

// 실제 병원 지도 (hospital_fire_disaster.yaml): 1540 x 880 셀, 0.05 m/칸
const FIRE = map({ originX: -46.575, originY: -4.175, resolution: 0.05, width: 1540, height: 880 })

describe('셀 ↔ map 좌표 (OccupancyGrid row 0 = 맨 아래)', () => {
  it('셀 중심 공식: x = ox + (col+0.5)·res, y = oy + (row+0.5)·res', () => {
    close(cellToWorld(0, 0, FIRE), -46.575 + 0.025, -4.175 + 0.025)
    close(cellToWorld(10, 20, FIRE), -46.575 + 20.5 * 0.05, -4.175 + 10.5 * 0.05)
  })

  it('worldToCell 은 cellToWorld 의 역 (모든 모서리 셀)', () => {
    for (const [r, c] of [[0, 0], [0, 1539], [879, 0], [879, 1539], [123, 456]]) {
      const p = cellToWorld(r, c, FIRE)
      expect(worldToCell(p.x, p.y, FIRE)).toEqual({ row: r, col: c })
    }
  })

  it('지도 밖은 null', () => {
    expect(worldToCell(-46.6, 0, FIRE)).toBeNull()
    expect(worldToCell(0, -4.2, FIRE)).toBeNull()
    expect(worldToCell(100, 3, FIRE)).toBeNull()
  })

  it('ares_planning grid_map 과 같은 셀 (이미지 row = H-1-row)', () => {
    // grid_map.world_to_cell(-12.5, 12.4) == (548, 681) (이미지 순서, 실제 지도로 확인한 값)
    expect(worldToCell(-12.5, 12.4, FIRE)).toEqual({ row: 879 - 548, col: 681 })
    expect(worldToCell(-4.8, 4.0, FIRE)).toEqual({ row: 879 - 716, col: 835 })
  })

  it('캔버스 변환과 같은 셀을 가리킨다 (row 0 이 캔버스 맨 아래 줄)', () => {
    const v: View = { scale: 2, offsetX: 5, offsetY: 7 }
    const p = cellToWorld(0, 3, FIRE)
    const c = worldToCanvas(p.x, p.y, FIRE, v)
    expect(c.x).toBeCloseTo(5 + 3.5 * 2, 9)
    expect(c.y).toBeCloseTo(7 + (880 - 0.5) * 2, 9)
  })

  it('origin yaw 가 있어도 왕복', () => {
    const m = map({ originX: 1, originY: -2, originYaw: 0.7, resolution: 0.1, width: 50, height: 30 })
    const p = cellToWorld(12, 34, m)
    expect(worldToCell(p.x, p.y, m)).toEqual({ row: 12, col: 34 })
  })
})

describe('cellProblemAt (목표 검사)', () => {
  // 3 x 2 지도, res 1, origin (0,0). row 0 (아래): [0, 100, -1], row 1 (위): [50, 51, 0]
  const m = map({ width: 3, height: 2 })
  const data = Int8Array.from([0, 100, -1, 50, 51, 0])

  it('빈칸 / 경계값 50 은 통과', () => {
    expect(cellProblemAt(0.5, 0.5, m, data)).toBeNull()
    expect(cellProblemAt(0.5, 1.5, m, data)).toBeNull()
  })

  it('벽 (> 50), 미지 (-1), 지도 밖', () => {
    expect(cellProblemAt(1.5, 0.5, m, data)).toBe('occupied')
    expect(cellProblemAt(1.5, 1.5, m, data)).toBe('occupied')
    expect(cellProblemAt(2.5, 0.5, m, data)).toBe('unknown')
    expect(cellProblemAt(3.5, 0.5, m, data)).toBe('outside')
    expect(cellProblemAt(0.5, -0.1, m, data)).toBe('outside')
  })

  it('Uint8 로 와도 -1 을 미지로 본다', () => {
    expect(cellProblemAt(2.5, 0.5, m, Uint8Array.from(data))).toBe('unknown')
    expect(toInt8(255)).toBe(-1)
    expect(toInt8(100)).toBe(100)
    expect(toInt8(-1)).toBe(-1)
  })
})
