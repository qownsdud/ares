import { GOAL_FRAME_ID } from '../config/rosNames'
import { quaternionFromYaw, type GoalPose } from '../map/mapGeometry'

export interface PoseStampedMsg {
  header: { stamp: { sec: number; nanosec: number }; frame_id: string }
  pose: {
    position: { x: number; y: number; z: number }
    orientation: { x: number; y: number; z: number; w: number }
  }
}

/** -180° < θ ≤ 180° 범위의 도 단위 각도. */
export function yawDeg(yaw: number): number {
  const d = (Math.atan2(Math.sin(yaw), Math.cos(yaw)) * 180) / Math.PI
  if (Math.abs(d) < 0.05) return 0
  return d <= -179.95 ? 180 : d
}

/**
 * 목표 자세 → geometry_msgs/PoseStamped.
 * stampSec 이 없으면 0 (TF 에서 "가장 최근 값" 의미)으로 둔다.
 */
export function makePoseStamped(goal: GoalPose, stampSec: number | null = null): PoseStampedMsg {
  const t = stampSec != null && stampSec > 0 ? stampSec : 0
  const sec = Math.floor(t)
  return {
    header: { stamp: { sec, nanosec: Math.round((t - sec) * 1e9) % 1e9 }, frame_id: GOAL_FRAME_ID },
    pose: { position: { x: goal.x, y: goal.y, z: 0 }, orientation: quaternionFromYaw(goal.yaw) },
  }
}

/** 로그·화면 표시용: "(1.23, -4.56, 90°)" */
export function formatGoal(goal: GoalPose): string {
  const n = (v: number) => (Math.abs(v) < 0.005 ? 0 : v).toFixed(2)
  return `(${n(goal.x)}, ${n(goal.y)}, ${yawDeg(goal.yaw).toFixed(0)}°)`
}
