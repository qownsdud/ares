import { describe, expect, it } from 'vitest'
import { sameOccupancyData } from './mapUpdates'
import { occupancyToRgba } from './mapGeometry'
import { MAP_PALETTE } from '../theme'

describe('mapper content updates', () => {
  it('detects newly explored floor and walls even when map dimensions do not change', () => {
    expect(sameOccupancyData([-1, -1, 0], [0, -1, 0])).toBe(false)
    expect(sameOccupancyData([0, -1, 0], [0, 100, 0])).toBe(false)
  })
  it('reuses identical grids and accepts signed or unsigned int8 representations', () => {
    expect(sameOccupancyData([-1, 0, 100], new Uint8Array([255, 0, 100]))).toBe(true)
    expect(sameOccupancyData([0], [0, 100])).toBe(false)
  })
})

describe('official hospital and live mapper palette', () => {
  it('uses the exact floor, wall and unknown colors in hospital-map.png', () => {
    const rgba = occupancyToRgba([0, 100, -1], 3, 1, MAP_PALETTE)
    expect(Array.from(rgba)).toEqual([255, 255, 255, 255, 0, 0, 0, 255, 127, 127, 127, 255])
  })
  it('replaces unknown gray with white or black as cells become explored', () => {
    const before = occupancyToRgba([-1, -1], 2, 1, MAP_PALETTE)
    const after = occupancyToRgba([0, 100], 2, 1, MAP_PALETTE)
    expect(Array.from(before)).toEqual([127, 127, 127, 255, 127, 127, 127, 255])
    expect(Array.from(after)).toEqual([255, 255, 255, 255, 0, 0, 0, 255])
  })
})
