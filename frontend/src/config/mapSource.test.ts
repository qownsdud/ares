import { describe, expect, it } from 'vitest'
import { MAP_SOURCE_LABEL, MAP_SOURCE_SELECT, resolveMapSource } from './mapSource'

describe('지도 고르기 (?map=), 고르기를 켰을 때', () => {
  it('기본은 매퍼 지도', () => {
    expect(resolveMapSource('', true)).toBe('mapper')
    expect(resolveMapSource('?map=이상한값', true)).toBe('mapper')
  })
  it('?map=official · ?view=official 이면 공식 병원', () => {
    expect(resolveMapSource('?map=official', true)).toBe('official')
    expect(resolveMapSource('?view=official', true)).toBe('official')
    expect(resolveMapSource('?ws=ws://a:9090&map=official', true)).toBe('official')
  })
  it('?map=slam 이면 SLAM 지도 (다른 파라미터와 함께 써도)', () => {
    expect(resolveMapSource('?map=slam', true)).toBe('slam')
    expect(resolveMapSource('?ws=ws://a:9090&map=slam', true)).toBe('slam')
  })
})

describe('지도 하나만 (시연 기본)', () => {
  it('고르기는 기본 꺼짐, 이름은 "지도"', () => {
    expect(MAP_SOURCE_SELECT).toBe(false)
    expect(MAP_SOURCE_LABEL.mapper).toBe('지도')
  })
  it('꺼져 있으면 ?map= 을 줘도 매퍼 지도', () => {
    expect(resolveMapSource('?map=slam', false)).toBe('mapper')
    expect(resolveMapSource('?view=official', false)).toBe('mapper')
    expect(resolveMapSource('')).toBe('mapper')
  })
})
