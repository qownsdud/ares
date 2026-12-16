import { describe, expect, it } from 'vitest'
import { resolveMapSource } from './mapSource'

describe('지도 고르기 (?map=)', () => {
  it('기본은 매퍼 지도', () => {
    expect(resolveMapSource('')).toBe('mapper')
    expect(resolveMapSource('?map=이상한값')).toBe('mapper')
  })
  it('?map=official · ?view=official 이면 공식 병원', () => {
    expect(resolveMapSource('?map=official')).toBe('official')
    expect(resolveMapSource('?view=official')).toBe('official')
    expect(resolveMapSource('?ws=ws://a:9090&map=official')).toBe('official')
  })
  it('?map=slam 이면 SLAM 지도 (다른 파라미터와 함께 써도)', () => {
    expect(resolveMapSource('?map=slam')).toBe('slam')
    expect(resolveMapSource('?ws=ws://a:9090&map=slam')).toBe('slam')
  })
})
