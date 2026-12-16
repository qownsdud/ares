import { describe, expect, it } from 'vitest'
import { isMissionState, MISSION_STATES, phaseOf, PHASE_LABELS, STATE_LABELS, STATE_PHASES, stateLabel } from './config/missionStates'
import { DEFAULT_WS_URL } from './config/rosNames'
import { isValidWsUrl, resolveWsUrl } from './config/wsUrl'
import { VictimTracker } from './ros/victimTracker'
import { formatStamp } from './ros/time'

describe('missionStates (mission_states.py 와 동일)', () => {
  it('10개 상태와 이름', () => {
    expect(MISSION_STATES).toEqual(['IDLE', 'INITIALIZING', 'DISPATCH_R1', 'SEARCHING', 'VICTIM_FOUND',
      'DISPATCH_R2', 'DELIVERING', 'RETURNING', 'DONE', 'ERROR'])
    expect(Object.keys(STATE_LABELS).sort()).toEqual([...MISSION_STATES].sort())
  })

  it('단계', () => {
    expect(phaseOf('DISPATCH_R1')).toBe(1)
    expect(phaseOf('SEARCHING')).toBe(1)
    expect(phaseOf('VICTIM_FOUND')).toBe(2)
    expect(phaseOf('DISPATCH_R2')).toBe(3)
    expect(phaseOf('DELIVERING')).toBe(3)
    expect(phaseOf('RETURNING')).toBe(4)
    expect(phaseOf('DONE')).toBe(4)
    expect(phaseOf('IDLE')).toBeNull()
    expect(phaseOf('ERROR')).toBeNull()
    expect(new Set(Object.values(STATE_PHASES))).toEqual(new Set([1, 2, 3, 4]))
    expect(Object.keys(PHASE_LABELS)).toHaveLength(4)
  })

  it('모르는 값', () => {
    expect(isMissionState('FOO')).toBe(false)
    expect(stateLabel('FOO')).toBe('FOO')
    expect(stateLabel(null)).toBe('수신 없음')
    expect(phaseOf('FOO')).toBeNull()
  })
})

describe('rosbridge 주소', () => {
  it('URL 파라미터가 우선', () => {
    expect(resolveWsUrl('?ws=ws://10.10.0.5:9090', 'ws://saved:9090')).toBe('ws://10.10.0.5:9090')
  })
  it('잘못된 파라미터는 무시하고 저장값 → 기본값', () => {
    expect(resolveWsUrl('?ws=http://x', 'ws://saved:9090')).toBe('ws://saved:9090')
    expect(resolveWsUrl('', null)).toBe(DEFAULT_WS_URL)
    expect(resolveWsUrl('?ws=', 'garbage')).toBe(DEFAULT_WS_URL)
  })
  it('형식 검사', () => {
    expect(isValidWsUrl('wss://robot.local:9090')).toBe(true)
    expect(isValidWsUrl('localhost:9090')).toBe(false)
  })
})

describe('VictimTracker', () => {
  it('번호를 붙이고 가까운 위치는 같은 사람으로 본다', () => {
    const tr = new VictimTracker(1.0)
    expect(tr.update([{ x: 1, y: 1 }], 't1').map((v) => v.id)).toEqual([1])
    expect(tr.update([{ x: 1.2, y: 1.1 }], 't2')).toEqual([])
    expect(tr.victims[0]).toMatchObject({ x: 1.2, foundAt: 't1' })
    expect(tr.update([{ x: 1.2, y: 1.1 }, { x: 5, y: 5 }], 't3').map((v) => v.id)).toEqual([2])
    expect(tr.update([], 't4')).toEqual([])
    expect(tr.victims).toHaveLength(2)
  })
})

describe('시각 표시', () => {
  it('작은 값은 경과 초 (sim time)', () => {
    expect(formatStamp(123.45)).toBe('123.5 s')
  })
  it('epoch 값은 시:분:초', () => {
    expect(formatStamp(new Date(2026, 0, 1, 9, 5, 7).getTime() / 1000)).toBe('09:05:07')
  })
})
