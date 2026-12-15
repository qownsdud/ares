import { describe, expect, it } from 'vitest'
import type { LogEntry } from './store'
import { selectLogEntries } from './logView'

const logs: LogEntry[] = [
  { id: 4, robot: 2, kind: 'error', text: '지원 경로 실패', wall: '12:00:04', sim: null },
  { id: 3, robot: 1, kind: 'warn', text: '정찰 대기', wall: '12:00:03', sim: null },
  { id: 2, robot: 0, kind: 'info', text: '임무 시작', wall: '12:00:02', sim: null },
  { id: 1, robot: 2, kind: 'ok', text: '지원 연결', wall: '12:00:01', sim: null },
]

describe('independent dashboard log streams', () => {
  it('only places mission and system events in the control log', () => {
    expect(selectLogEntries(logs, 0, 'all').map((entry) => entry.id)).toEqual([2])
  })
  it('separates scout and support entries without reordering', () => {
    expect(selectLogEntries(logs, 1, 'all').map((entry) => entry.id)).toEqual([3])
    expect(selectLogEntries(logs, 2, 'all').map((entry) => entry.id)).toEqual([4, 1])
  })
  it('applies issue filters within each stream, not across all robots', () => {
    expect(selectLogEntries(logs, 0, 'issues')).toEqual([])
    expect(selectLogEntries(logs, 2, 'issues').map((entry) => entry.id)).toEqual([4])
  })
  it('supports an unscoped view and empty streams', () => {
    expect(selectLogEntries(logs, undefined, 'all')).toEqual(logs)
    expect(selectLogEntries([], 1, 'all')).toEqual([])
  })
  it('returns the accumulated stream rather than a two- or three-entry page', () => {
    const accumulated = Array.from({ length: 40 }, (_, index) => ({ ...logs[0], id: 40 - index }))
    expect(selectLogEntries(accumulated, 2, 'all')).toHaveLength(40)
    expect(selectLogEntries(accumulated, 2, 'all')[0].id).toBe(40)
    expect(selectLogEntries(accumulated, 2, 'all')[39].id).toBe(1)
  })
})
