import { describe, expect, it } from 'vitest'
import { planStatusView } from '../config/planStatus'
import { appendTrail, clockRestarted, isNewMission } from './trail'

describe('appendTrail', () => {
  it('간격보다 가까운 점은 건너뛴다', () => {
    const t = [{ x: 0, y: 0 }]
    expect(appendTrail(t, { x: 0.01, y: 0 }, 0.05)).toBe(false)
    expect(appendTrail(t, { x: 0.06, y: 0 }, 0.05)).toBe(true)
    expect(t).toHaveLength(2)
  })

  it('순간이동하면 새로 시작', () => {
    const t = [{ x: 0, y: 0 }, { x: 0.1, y: 0 }]
    appendTrail(t, { x: 10, y: 0 }, 0.05, 2)
    expect(t).toEqual([{ x: 10, y: 0 }])
  })

  it('최대 개수를 넘으면 오래된 점부터 버린다', () => {
    const t: { x: number; y: number }[] = []
    for (let i = 0; i < 10; i++) appendTrail(t, { x: i * 0.1, y: 0 }, 0.05, 2, 5)
    expect(t).toHaveLength(5)
    expect(t[0].x).toBeCloseTo(0.5)
  })

  it('NaN 은 무시', () => {
    const t: { x: number; y: number }[] = []
    expect(appendTrail(t, { x: NaN, y: 0 })).toBe(false)
    expect(t).toHaveLength(0)
  })
})

describe('planStatusView', () => {
  it('NO_PATH · FAILED 는 빨간색(err)', () => {
    expect(planStatusView('NO_PATH').tone).toBe('err')
    expect(planStatusView('FAILED').tone).toBe('err')
    expect(planStatusView('ARRIVED').tone).toBe('ok')
    expect(planStatusView(null).label).toBe('목표 대기')
    expect(planStatusView('WEIRD').label).toBe('WEIRD')
  })
})

describe('지난 길 지우기', () => {
  it('새 임무에서만 지운다', () => {
    expect(isNewMission('DONE', 'INITIALIZING')).toBe(true)
    expect(isNewMission('IDLE', 'DISPATCH_R1')).toBe(true)
    expect(isNewMission('INITIALIZING', 'DISPATCH_R1')).toBe(false)
    expect(isNewMission('VICTIM_FOUND', 'SEARCHING')).toBe(false)
    expect(isNewMission(null, 'DISPATCH_R1')).toBe(false) // 임무 도중에 웹을 연 것
  })
  it('시뮬레이션 시각이 뒤로 가면 다시 켜진 것', () => {
    expect(clockRestarted(300, 5)).toBe(true)
    expect(clockRestarted(300, 299.5)).toBe(false)
    expect(clockRestarted(null, 5)).toBe(false)
  })
})
