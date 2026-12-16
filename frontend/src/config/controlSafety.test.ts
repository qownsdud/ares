import { describe, expect, it } from 'vitest'
import { canSendControl, canSetRobotGoal, pageItems } from './controlSafety'

describe('live control UI guards', () => {
  it('prevents real goals on official/SLAM maps, missing maps, and disconnected sessions', () => {
    expect(canSetRobotGoal('connected', 'mapper', true, false)).toBe(true)
    expect(canSetRobotGoal('connected', 'mapper', true, true)).toBe(false)
    expect(canSetRobotGoal('connected', 'slam', true, false)).toBe(false)
    expect(canSetRobotGoal('connected', 'mapper', false, false)).toBe(false)
    expect(canSetRobotGoal('disconnected', 'mapper', true, false)).toBe(false)
  })
  it('only enables connected, non-pending actions', () => {
    expect(canSendControl('connected')).toBe(true)
    expect(canSendControl('connected', true)).toBe(false)
    for (const status of ['connecting', 'reconnecting', 'disconnected'] as const) expect(canSendControl(status)).toBe(false)
  })
})
describe('dashboard pagination', () => {
  it('keeps all entries reachable without a scroll container', () => {
    const items = [1, 2, 3, 4, 5]
    expect(pageItems(items, 0, 2)).toEqual({ items: [1, 2], page: 0, pages: 3 })
    expect(pageItems(items, 2, 2).items).toEqual([5])
  })
  it('clamps the page after the list shrinks and handles empty lists', () => {
    expect(pageItems([1], 5, 2)).toEqual({ items: [1], page: 0, pages: 1 })
    expect(pageItems([], 4, 3)).toEqual({ items: [], page: 0, pages: 1 })
    expect(pageItems([1, 2], -1, 0).items).toEqual([1])
  })
})
