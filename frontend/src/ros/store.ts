import { resolveMapSource, type MapSource } from '../config/mapSource'
import type { ExploreStatus } from '../config/exploreStatus'
import { useEffect, useState } from 'react'
import { ROBOT_NAMES } from '../config/robots'
import { ODOM_TIMEOUT_MS, VICTIM_MATCH_DIST_M } from '../config/rosNames'
import type { GoalPose, MapInfo, Point } from '../map/mapGeometry'
import { clockText, formatStamp } from './time'
import { VictimTracker } from './victimTracker'
import { isNewMission } from './trail'

export type ConnStatus = 'connecting' | 'connected' | 'disconnected' | 'reconnecting'
export const LOG_KINDS = ['state', 'victim', 'ok', 'warn', 'error', 'info'] as const
export type LogKind = (typeof LOG_KINDS)[number]
export type RobotId = 1 | 2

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

/** /mission/readiness: 출동 조건 */
export interface Readiness {
  ready: boolean
  items: { name: string; ok: boolean }[]
  lastError: string | null
}

/** /mission/robot_status 의 로봇 하나 */
export interface RobotTask {
  task: string
  paused: boolean
  queue?: number
  /** 정찰로봇: 후보 확인 · 보고를 기다리느라 멈춤 */
  held?: boolean
  /** 다른 로봇에게 길을 양보하느라 비켜서서 멈춤 */
  yielding?: boolean
}

/** /mission/candidates 의 항목 (mission_fsm 이 판단 상태를 관리) */
export interface Candidate {
  id: number
  /** 사람이 승인(지원)한 요구조자 순번 (1, 2, 3, ...; 대기/취소는 null) */
  victim_no?: number | null
  x: number
  y: number
  confidence: number
  path_distance: number
  /** PENDING · SUPPORT · CANCELLED · AUTO_SUPPORT · AUTO_CANCELLED · EXPIRED · DIRECT */
  status: string
  auto_in_s?: number | null
  auto_action?: string
  decision?: string
  result?: string
  reported?: boolean
}

/** ⑨ /report_victim 으로 받은 최종 보고 */
export interface VictimReport {
  id: number
  x: number
  y: number
  pathDistance: number
  decision: string
  support: boolean
  supportReason: string
  receivedAt: string
}

export interface LogEntry {
  id: number
  wall: string
  sim: string | null
  kind: LogKind
  text: string
  /** 어느 로봇 일인가. 0 = 임무 공통 · 시스템 */
  robot: 0 | RobotId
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
  mapSource: MapSource = resolveMapSource(typeof window === 'undefined' ? '' : window.location.search)
  robots: Record<RobotId, RobotState> = { 1: newRobot(), 2: newRobot() }
  readonly tracker = new VictimTracker(VICTIM_MATCH_DIST_M)
  missionState: string | null = null
  /** mission_fsm 이 보낸 로봇별 할 일 · 정지 여부 (없으면 null) */
  robotTask: Record<RobotId, RobotTask | null> = { 1: null, 2: null }
  /** mission_fsm 의 출동 조건 (없으면 null: mission_fsm 이 안 떠 있음) */
  readiness: Readiness | null = null
  /** 후보 목록 (mission_fsm 기준) */
  candidates: Candidate[] = []
  /** SCOPE 탐색 끝 이유 (없으면 null: 아직 탐색 중이거나 SCOPE 가 아님) */
  exploreStatus: ExploreStatus | null = null
  /** 후보 id → 스냅샷 data URL (/victim/candidate 에서) */
  thermalPair: { src: string; received: number } | null = null
  snapshots = new Map<number, string>()
  /** 후보 id → 최종 보고 */
  reports = new Map<number, VictimReport>()
  /** 가장 최근에 받은 메시지 header.stamp [s] */
  simTimeSec: number | null = null
  log: LogEntry[] = []
  pending: Record<string, boolean> = {}
  /** 마지막으로 발행한 정찰로봇 목표 (지도 마커) */
  goal: GoalPose | null = null
  /** /robot1/plan_status 마지막 값 */
  planStatus: string | null = null
  /** /robot2/plan_status 마지막 값 */
  planStatus2: string | null = null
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

  get victims() {
    return this.tracker.victims
  }

  simText(): string | null {
    return this.simTimeSec == null ? null : formatStamp(this.simTimeSec)
  }

  addLog(kind: LogKind, text: string, robot: 0 | RobotId = 0): void {
    this.log.unshift({ id: ++this.logSeq, wall: clockText(new Date()), sim: this.simText(), kind, text, robot })
    if (this.log.length > MAX_LOG) this.log.length = MAX_LOG
    this.notify()
  }

  setConn(status: ConnStatus, url: string, attempt: number): void {
    this.conn = { status, url, attempt }
    if (status !== "connected") this.thermalPair = null
    this.notify()
  }

  /** 초기화 후 화면 정리: 요구조자 · 지나온 길 · 경로 · 목표 마커를 지운다. */
  clearMissionView(): void {
    this.tracker.clear()
    this.candidates = []
    this.exploreStatus = null
    this.snapshots.clear()
    this.reports.clear()
    for (const r of Object.values(this.robots)) {
      r.trail.length = 0
      r.plan = []
    }
    this.goal = null
    this.planStatus = null
    this.planStatus2 = null
    this.notify()
  }

  /** 지난 임무의 지나온 길 · 계획 경로만 지운다 (요구조자 목록은 그대로). */
  clearTrails(): void {
    for (const r of Object.values(this.robots)) {
      r.trail.length = 0
      r.plan = []
    }
  }

  setMissionState(state: string): void {
    if (state === this.missionState) return
    if (isNewMission(this.missionState, state)) this.clearTrails()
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
        this.addLog('ok', `${ROBOT_NAMES[id]} ${r.everOnline ? '연결 복구' : '연결됨'} (odom 수신)`, id)
        r.everOnline = true
      } else {
        this.addLog('warn', `${ROBOT_NAMES[id]} 연결 끊김 (odom ${ODOM_TIMEOUT_MS / 1000}초 이상 없음)`, id)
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
