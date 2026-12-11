import { useEffect, useState } from 'react'
import { ODOM_TIMEOUT_MS, VICTIM_MATCH_DIST_M } from '../config/rosNames'
import type { GoalPose, MapInfo, Point } from '../map/mapGeometry'
import { clockText, formatStamp } from './time'
import { VictimTracker } from './victimTracker'

export type ConnStatus = 'connecting' | 'connected' | 'disconnected' | 'reconnecting'
export type LogKind = 'state' | 'victim' | 'ok' | 'warn' | 'error' | 'info'
export type RobotId = 1 | 2
export const ROBOT_IDS: readonly RobotId[] = [1, 2]

export interface RobotState {
  x: number
  y: number
  yaw: number
  speed: number
  hasPose: boolean
  /** performance.now() 기준 마지막 odom 수신 시각 */
  lastRxMs: number | null
  online: boolean
  everOnline: boolean
  plan: Point[]
  trail: Point[]
}

export interface LogEntry {
  id: number
  wall: string
  sim: string | null
  kind: LogKind
  text: string
}

export interface MapData {
  info: MapInfo
  /** 지도 이미지 (셀 1개 = 1 픽셀). 받을 때 한 번만 만든다. */
  image: CanvasImageSource
  /** OccupancyGrid.data 원본 (row 0 = 맨 아래). 목표 셀 검사용 */
  data: ArrayLike<number>
  seq: number
}

const newRobot = (): RobotState => ({
  x: 0, y: 0, yaw: 0, speed: 0, hasPose: false, lastRxMs: null,
  online: false, everOnline: false, plan: [], trail: [],
})

const MAX_LOG = 500

/**
 * 화면이 읽는 최신 데이터. rosbridge 콜백은 여기에 값만 저장하고,
 * React 는 useStore 로 최대 10 Hz, 지도 캔버스는 requestAnimationFrame 으로 읽는다.
 */
export class AresStore {
  conn = { status: 'connecting' as ConnStatus, url: '', attempt: 0 }
  map: MapData | null = null
  robots: Record<RobotId, RobotState> = { 1: newRobot(), 2: newRobot() }
  readonly tracker = new VictimTracker(VICTIM_MATCH_DIST_M)
  missionState: string | null = null
  /** 가장 최근에 받은 메시지 header.stamp [s] */
  simTimeSec: number | null = null
  log: LogEntry[] = []
  pending: Record<string, boolean> = {}
  /** 로봇별 현재 목표 (지도 마커). 웹 · CLI · RViz 누가 보냈든 /robotN/goal_pose 를 받아 둔다 */
  goals: Record<RobotId, GoalPose | null> = { 1: null, 2: null }
  /** /robotN/plan_status 마지막 값 */
  planStatuses: Record<RobotId, string | null> = { 1: null, 2: null }
  /** 지도 위 경고 (벽·미지 칸 클릭 등). atMs = performance.now() */
  goalWarning: { text: string; atMs: number } | null = null

  private listeners = new Set<() => void>()
  private logSeq = 0

  subscribe(fn: () => void): () => void {
    this.listeners.add(fn)
    return () => this.listeners.delete(fn)
  }

  notify(): void {
    for (const fn of this.listeners) fn()
  }

  /** 1호기 목표 (예전 이름, goals[1] 과 같다) */
  get goal(): GoalPose | null {
    return this.goals[1]
  }

  set goal(g: GoalPose | null) {
    this.goals[1] = g
  }

  /** 1호기 경로 상태 (예전 이름, planStatuses[1] 과 같다) */
  get planStatus(): string | null {
    return this.planStatuses[1]
  }

  set planStatus(v: string | null) {
    this.planStatuses[1] = v
  }

  get victims() {
    return this.tracker.victims
  }

  simText(): string | null {
    return this.simTimeSec == null ? null : formatStamp(this.simTimeSec)
  }

  addLog(kind: LogKind, text: string): void {
    this.log.unshift({ id: ++this.logSeq, wall: clockText(new Date()), sim: this.simText(), kind, text })
    if (this.log.length > MAX_LOG) this.log.length = MAX_LOG
    this.notify()
  }

  setConn(status: ConnStatus, url: string, attempt: number): void {
    this.conn = { status, url, attempt }
    this.notify()
  }

  setMissionState(state: string): void {
    if (state === this.missionState) return
    this.missionState = state
    this.notify()
  }

  /** odom 수신 여부를 검사해 연결 끊김/복구를 기록한다. 주기적으로 호출. */
  checkRobots(nowMs: number): void {
    for (const id of [1, 2] as RobotId[]) {
      const r = this.robots[id]
      const online = r.lastRxMs != null && nowMs - r.lastRxMs <= ODOM_TIMEOUT_MS
      if (online === r.online) continue
      r.online = online
      if (online) {
        this.addLog('ok', `${id}호기 ${r.everOnline ? '연결 복구' : '연결됨'} (odom 수신)`)
        r.everOnline = true
      } else {
        this.addLog('warn', `${id}호기 연결 끊김 (odom ${ODOM_TIMEOUT_MS / 1000}초 이상 없음)`)
      }
    }
  }
}

/** store 가 바뀌면 최대 hz 로 다시 그린다. */
export function useStore(store: AresStore, hz = 10): AresStore {
  const [, setTick] = useState(0)
  useEffect(() => {
    let dirty = true
    const unsub = store.subscribe(() => {
      dirty = true
    })
    const id = window.setInterval(() => {
      if (dirty) {
        dirty = false
        setTick((t) => t + 1)
      }
    }, 1000 / hz)
    return () => {
      unsub()
      window.clearInterval(id)
    }
  }, [store, hz])
  return store
}
