import { describe, expect, it } from 'vitest'
import { TOPICS } from '../config/rosNames'
import { yawFromQuaternion } from '../map/mapGeometry'
import { formatGoal, makePoseStamped, yawDeg } from './goalPose'

describe('목표 PoseStamped', () => {
  it('토픽 이름·타입', () => {
    expect(TOPICS.robot1Goal).toEqual({ name: '/robot1/goal_pose', type: 'geometry_msgs/msg/PoseStamped' })
  })

  it('frame_id "map", 위치, 방향 쿼터니언', () => {
    const m = makePoseStamped({ x: 11.5, y: -6.2, yaw: Math.PI / 2 })
    expect(m.header.frame_id).toBe('map')
    expect(m.header.stamp).toEqual({ sec: 0, nanosec: 0 })
    expect(m.pose.position).toEqual({ x: 11.5, y: -6.2, z: 0 })
    expect(m.pose.orientation.z).toBeCloseTo(Math.SQRT1_2)
    expect(m.pose.orientation.w).toBeCloseTo(Math.SQRT1_2)
    expect(yawFromQuaternion(m.pose.orientation)).toBeCloseTo(Math.PI / 2)
  })

  it('stamp: 시뮬레이션 시각이 있으면 sec/nanosec 로 나눈다', () => {
    expect(makePoseStamped({ x: 0, y: 0, yaw: 0 }, 123.25).header.stamp).toEqual({ sec: 123, nanosec: 250000000 })
    expect(makePoseStamped({ x: 0, y: 0, yaw: 0 }, null).header.stamp).toEqual({ sec: 0, nanosec: 0 })
  })

  it('로그 표기 "(x, y, θ)"', () => {
    expect(formatGoal({ x: 11.5, y: -6.2, yaw: Math.PI / 2 })).toBe('(11.50, -6.20, 90°)')
    expect(formatGoal({ x: -0.001, y: 0, yaw: -Math.PI })).toBe('(0.00, 0.00, 180°)')
    expect(yawDeg(3 * Math.PI / 2)).toBeCloseTo(-90)
  })
})

describe('로봇별 목표 · 경로 상태 토픽 (2호기도 지도에서 목표 지정)', () => {
  it('GOAL_TOPICS · PLAN_STATUS_TOPICS', async () => {
    const { GOAL_TOPICS, PLAN_STATUS_TOPICS } = await import('../config/rosNames')
    expect(GOAL_TOPICS[1].name).toBe('/robot1/goal_pose')
    expect(GOAL_TOPICS[2]).toEqual({ name: '/robot2/goal_pose', type: 'geometry_msgs/msg/PoseStamped' })
    expect(PLAN_STATUS_TOPICS[2]).toEqual({ name: '/robot2/plan_status', type: 'std_msgs/msg/String' })
  })

  it('store: goals · planStatuses 는 로봇별, goal · planStatus 는 1호기 (예전 이름)', async () => {
    const { AresStore } = await import('./store')
    const s = new AresStore()
    s.goals[2] = { x: -10, y: 4, yaw: 0 }
    expect(s.goal).toBeNull()
    s.goal = { x: 1, y: 2, yaw: 0 }
    expect(s.goals[1]).toEqual({ x: 1, y: 2, yaw: 0 })
    expect(s.goals[2]).toEqual({ x: -10, y: 4, yaw: 0 })
    s.planStatuses[2] = 'FOLLOWING'
    expect(s.planStatus).toBeNull()
    s.planStatus = 'ARRIVED'
    expect(s.planStatuses).toEqual({ 1: 'ARRIVED', 2: 'FOLLOWING' })
  })
})
