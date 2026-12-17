import { MAP_SOURCE_LABEL, type MapSource } from '../config/mapSource'
import { exploreStatusText, parseExploreStatus } from '../config/exploreStatus'
import { Ros, Service, Topic } from 'roslib'
import { stateLabel } from '../config/missionStates'
import { planStatusView } from '../config/planStatus'
import {
  CONFIRM_VICTIM, DECISIONS, MAP_COMPRESSION, ODOM_THROTTLE_MS, RECONNECT_MAX_MS, RECONNECT_MIN_MS,
  REPORT_VICTIM, SERVICE_TIMEOUT_MS, SERVICES, TOPICS, type ServiceKind,
} from '../config/rosNames'
import { formatGoal, makePoseStamped, type PoseStampedMsg } from './goalPose'
import {
  CELL_PROBLEM_TEXT, cellProblemAt, occupancyToRgba, yawFromQuaternion, type GoalPose, type MapInfo, type Point,
} from '../map/mapGeometry'
import { MAP_PALETTE } from '../theme'
import { sameOccupancyData } from '../map/mapUpdates'
import {
  LOG_KINDS, type AresStore, type Candidate, type LogKind, type RobotId, type RobotTask,
} from './store'
import { clockText, formatStamp, stampToSec } from './time'
import { appendTrail, clockRestarted } from './trail'

// ---- 필요한 필드만 정의한 메시지 타입 ------------------------------------
interface Stamp { sec: number; nanosec: number }
interface Header { stamp: Stamp; frame_id: string }
interface Vec3 { x: number; y: number; z: number }
interface Quat { x: number; y: number; z: number; w: number }
interface Pose { position: Vec3; orientation: Quat }
interface OccupancyGridMsg {
  header: Header
  info: { resolution: number; width: number; height: number; origin: Pose; map_load_time?: Stamp }
  data: ArrayLike<number>
}
interface OdometryMsg { header: Header; pose: { pose: Pose }; twist: { twist: { linear: Vec3 } } }
interface PathMsg { header: Header; poses: { pose: Pose }[] }
interface PoseArrayMsg { header: Header; poses: Pose[] }
interface StringMsg { data: string }
interface TriggerResponse { success: boolean; message: string }
/** rosbridge 는 uint8[] 를 base64 문자열로 보낸다 */
interface VictimCandidateMsg { id: number; confidence: number; snapshot: { format: string; data: string } }
interface ConfirmRequest { id: number; decision: number }
interface ReportRequest {
  id: number; position: Vec3; path_distance: number; decision: string
  support: boolean; support_reason: string; found_at: Stamp; decided_at: Stamp
}
interface ReportResponse { ok: boolean; message: string }

/** rosbridge subscribe/advertise 요청의 qos 필드 (rosbridge_library qos_extraction 형식) */
export interface RosbridgeQos {
  reliability?: 'reliable' | 'best_effort'
  durability?: 'volatile' | 'transient_local'
  history?: 'keep_last' | 'keep_all'
  depth?: number
}

/** VOLATILE + BEST_EFFORT 구독은 어떤 발행자 QoS 와도 연결된다. */
export const GOAL_SUB_QOS: RosbridgeQos = { reliability: 'best_effort', durability: 'volatile', history: 'keep_last', depth: 5 }
/**
 * /map 은 map_server 가 한 번만 보내고 남겨 두는(TRANSIENT_LOCAL) 토픽이다.
 * QoS 를 정하지 않으면 rosbridge 는 '구독하는 순간의 발행자' 를 보고 정하는데, 웹이 launch 보다
 * 먼저 붙으면 발행자가 없어 VOLATILE 로 구독하고 → 지도를 영영 못 받는다 (다른 탭도 같은 구독을 공유).
 * 그래서 처음부터 TRANSIENT_LOCAL 로 구독해, map_server 가 나중에 떠도 남겨 둔 지도를 받게 한다.
 */
export const MAP_SUB_QOS: RosbridgeQos = { reliability: 'reliable', durability: 'transient_local', history: 'keep_last', depth: 1 }

const toPoints = (poses: { pose: Pose }[]): Point[] =>
  poses.map((p) => ({ x: p.pose.position.x, y: p.pose.position.y }))

/**
 * rosbridge 연결 관리: 자동 재연결, 토픽 구독, 서비스 호출.
 * 콜백은 store 에 값만 저장한다.
 */
export class RosClient {
  private ros: Ros | null = null
  private topics: Topic<unknown>[] = []
  private mapTopic: Topic<unknown> | null = null
  private goalTopic: Topic<PoseStampedMsg> | null = null
  private reportSrv: Service<ReportRequest, ReportResponse> | null = null
  private url = ''
  private attempt = 0
  private everConnected = false
  private dropLogged = false
  private reconnectTimer: number | null = null
  private watchTimer: number | null = null
  private mapSeq = 0
  private lastMapKey = ''
  /** 마지막으로 로그에 남긴 지도 크기 · 원점 (매퍼 · SLAM 지도는 자주 와서, 크기 · 원점이 바뀔 때만 남긴다) */
  private lastMapGeom = ''
  private readonly store: AresStore

  constructor(store: AresStore) {
    this.store = store
  }

  /** 새 주소로 연결 (기존 연결은 닫는다). */
  connect(url: string): void {
    this.url = url
    this.attempt = 0
    this.everConnected = false
    this.dropLogged = false
    this.store.addLog('info', `rosbridge 연결 시도: ${url}`)
    this.open()
    if (this.watchTimer == null) {
      this.watchTimer = window.setInterval(() => this.store.checkRobots(performance.now()), 250)
    }
  }

  dispose(): void {
    this.teardown()
    if (this.watchTimer != null) window.clearInterval(this.watchTimer)
    this.watchTimer = null
  }

  get connected(): boolean {
    return this.ros?.isConnected ?? false
  }

  // ---- 연결 -------------------------------------------------------------
  private open(): void {
    this.teardown()
    const ros = new Ros({})
    this.ros = ros
    this.store.setConn(this.attempt === 0 ? 'connecting' : 'reconnecting', this.url, this.attempt)

    ros.on('connection', () => {
      if (this.ros !== ros) return
      this.attempt = 0
      this.dropLogged = false
      this.store.setConn('connected', this.url, 0)
      this.store.addLog('ok', `rosbridge ${this.everConnected ? '재연결됨' : '연결됨'} (${this.url})`)
      this.everConnected = true
      this.subscribeAll(ros)
    })
    ros.on('close', () => {
      if (this.ros === ros) this.handleDrop()
    })
    ros.on('error', () => {
      if (this.ros === ros) this.handleDrop()
    })
    ros.connect(this.url).catch(() => {
      if (this.ros === ros) this.handleDrop()
    })
  }

  private handleDrop(): void {
    if (this.reconnectTimer != null) return
    if (!this.dropLogged) {
      this.dropLogged = true
      this.store.addLog('error', this.everConnected
        ? 'rosbridge 연결 끊김 — 자동 재연결 중'
        : `rosbridge 에 연결할 수 없음 (${this.url}) — 자동 재연결 중`)
    }
    const delay = Math.min(RECONNECT_MIN_MS * 2 ** this.attempt, RECONNECT_MAX_MS)
    this.attempt += 1
    this.store.setConn('disconnected', this.url, this.attempt)
    this.reconnectTimer = window.setTimeout(() => {
      this.reconnectTimer = null
      this.open()
    }, delay)
  }

  private teardown(): void {
    if (this.reconnectTimer != null) window.clearTimeout(this.reconnectTimer)
    this.reconnectTimer = null
    for (const t of this.topics) t.unsubscribe()
    this.topics = []
    this.goalTopic?.unadvertise()
    this.goalTopic = null
    void this.reportSrv?.unadvertise().catch(() => undefined)
    this.reportSrv = null
    const ros = this.ros
    this.ros = null
    ros?.close()
  }

  // ---- 구독 -------------------------------------------------------------
  private sub<T>(ros: Ros, def: { name: string; type: string }, cb: (m: T) => void,
    extra: { compression?: string; throttle_rate?: number; queue_length?: number } = {},
    qos?: RosbridgeQos): void {
    const topic = new Topic<T>({ ros, name: def.name, messageType: def.type, ...extra })
    if (qos) {
      // roslib 에는 qos 옵션이 없어 subscribe 요청에 직접 넣는다 (rosbridge 2.x 가 지원)
      const send = topic.callForSubscribeAndAdvertise
      topic.callForSubscribeAndAdvertise = (m) => send(m.op === 'subscribe' ? { ...m, qos } as typeof m : m)
    }
    topic.subscribe(cb)
    this.topics.push(topic as Topic<unknown>)
  }

  /** 고른 지도 하나만 구독한다 (store.mapSource) */
  private subscribeMap(ros: Ros): void {
    const source = this.store.mapSource
    const topic = source === 'slam' ? TOPICS.slamMap : source === 'official' ? TOPICS.hospitalMap : TOPICS.map
    this.sub<OccupancyGridMsg>(ros, topic, (m) => {
      if (this.store.mapSource === source) this.onMap(m) // 바꾼 뒤 늦게 온 옛 지도는 버린다
    }, { compression: MAP_COMPRESSION, throttle_rate: 1000, queue_length: 1 }, MAP_SUB_QOS)
    this.mapTopic = this.topics[this.topics.length - 1] ?? null
  }

  /** 지도 칸: 매퍼 지도 ↔ SLAM 지도 ↔ 공식 병원. 보기만 바뀌고 로봇이 쓰는 지도는 그대로다 */
  setMapSource(source: MapSource): void {
    if (source === this.store.mapSource) return
    this.store.mapSource = source
    this.store.map = null
    this.lastMapKey = ''
    this.lastMapGeom = ''
    const old = this.mapTopic
    if (old) {
      old.unsubscribe()
      this.topics = this.topics.filter((t) => t !== old)
    }
    this.mapTopic = null
    if (this.ros?.isConnected) this.subscribeMap(this.ros)
    this.store.addLog('info', `지도 보기: ${MAP_SOURCE_LABEL[source]}`)
    this.store.notify()
  }

  private subscribeAll(ros: Ros): void {
    const s = this.store
    this.goalTopic = new Topic<PoseStampedMsg>({
      ros, name: TOPICS.robot1Goal.name, messageType: TOPICS.robot1Goal.type,
    })
    this.goalTopic.advertise()
    this.subscribeMap(ros)
    this.sub<{ data: string }>(ros, TOPICS.thermalPair, (m) => {
      if (typeof m.data !== "string" || !m.data) return
      s.thermalPair = { src: "data:image/jpeg;base64," + m.data, received: performance.now() }
      s.notify()
    }, { throttle_rate: 500, queue_length: 1 })
    const odom = (id: RobotId) => (m: OdometryMsg) => {
      const r = s.robots[id]
      const p = m.pose.pose
      r.x = p.position.x
      r.y = p.position.y
      r.yaw = yawFromQuaternion(p.orientation)
      const v = m.twist.twist.linear
      r.speed = Math.hypot(v.x, v.y)
      r.hasPose = true
      r.lastRxMs = performance.now()
      const sim = stampToSec(m.header?.stamp)
      if (clockRestarted(s.simTimeSec, sim)) s.clearTrails()
      appendTrail(r.trail, r)
      s.simTimeSec = sim ?? s.simTimeSec
      s.notify()
    }
    const odomOpts = { throttle_rate: ODOM_THROTTLE_MS, queue_length: 1 }
    this.sub<OdometryMsg>(ros, TOPICS.robot1Odom, odom(1), odomOpts)
    this.sub<OdometryMsg>(ros, TOPICS.robot2Odom, odom(2), odomOpts)
    const plan = (id: RobotId) => (m: PathMsg) => {
      s.robots[id].plan = toPoints(m.poses)
      s.notify()
    }
    this.sub<PathMsg>(ros, TOPICS.robot1Plan, plan(1))
    this.sub<PathMsg>(ros, TOPICS.robot2Plan, plan(2))
    // 지나온 길은 odom 으로 직접 그린다 (/robot1/trail 같은 별도 토픽 없이 Nav2 와도 동작)
    this.sub<StringMsg>(ros, TOPICS.robot1PlanStatus, (m) => this.onPlanStatus(m.data.trim()))
    this.sub<StringMsg>(ros, TOPICS.robot2PlanStatus, (m) => {
      const next = m.data.trim()
      if (next === s.planStatus2) return
      s.planStatus2 = next
      const v = planStatusView(next)
      if (v.tone === 'err') s.addLog('error', `경로 ${v.label} (${next})`, 2)
      s.notify()
    })
    // 목표 마커는 누가 보냈든 (웹 · RViz · CLI · 임무 FSM) 현재 목표를 보여 준다.
    // QoS 를 정하지 않으면 rosbridge 는 "발행자가 모두 TRANSIENT_LOCAL 이면 TRANSIENT_LOCAL" 로
    // 구독하는데, 이 웹이 advertise 한 goal_pose 발행자(rosbridge 발행자는 항상 TRANSIENT_LOCAL)
    // 때문에 TRANSIENT_LOCAL 로 잡혀 RViz · CLI (VOLATILE) 목표를 못 받는다.
    this.sub<PoseStampedMsg>(ros, TOPICS.robot1Goal, (m) => {
      const p = m.pose
      s.goal = { x: p.position.x, y: p.position.y, yaw: yawFromQuaternion(p.orientation) }
      s.notify()
    }, {}, GOAL_SUB_QOS)
    this.sub<PoseArrayMsg>(ros, TOPICS.victims, (m) => {
      const sec = stampToSec(m.header?.stamp)
      const when = sec != null && sec > 0 ? formatStamp(sec) : (s.simText() ?? '-')
      const added = s.tracker.update(
        m.poses.map((p) => ({ x: p.position.x, y: p.position.y })), when)
      for (const v of added) {
        s.addLog('victim', `요구조자 #${v.id} 발견 (x ${v.x.toFixed(2)}, y ${v.y.toFixed(2)})`)
      }
      s.notify()
    })
    this.sub<StringMsg>(ros, TOPICS.missionEvents, (m) => {
      try {
        const e = JSON.parse(m.data) as { robot?: string; kind?: string; text?: string }
        const robot = e.robot === 'robot1' ? 1 : e.robot === 'robot2' ? 2 : 0
        const kind = (LOG_KINDS as readonly string[]).includes(e.kind ?? '') ? (e.kind as LogKind) : 'info'
        s.addLog(kind, e.text ?? m.data, robot)
      } catch {
        s.addLog('info', m.data)
      }
    }, { queue_length: 50 })
    this.sub<StringMsg>(ros, TOPICS.missionReadiness, (m) => {
      try {
        const j = JSON.parse(m.data) as { ready?: boolean; items?: { name: string; ok: boolean }[]; last_error?: string | null }
        s.readiness = { ready: !!j.ready, items: j.items ?? [], lastError: j.last_error ?? null }
        s.notify()
      } catch {
        // 형식이 다르면 무시
      }
    })
    this.sub<StringMsg>(ros, TOPICS.robotStatus, (m) => {
      try {
        const j = JSON.parse(m.data) as Record<string, RobotTask>
        s.robotTask = { 1: j.robot1 ?? null, 2: j.robot2 ?? null }
        s.notify()
      } catch {
        // 형식이 다르면 무시
      }
    })
    this.sub<StringMsg>(ros, TOPICS.exploreStatus, (m) => {
      const e = parseExploreStatus(m.data)
      if (!e) return
      s.exploreStatus = e
      const t = exploreStatusText(e)
      s.addLog(t.tone === 'ok' ? 'ok' : 'warn', t.text, 1)
      s.notify()
    })
    this.sub<StringMsg>(ros, TOPICS.missionCandidates, (m) => {
      try {
        s.candidates = JSON.parse(m.data) as Candidate[]
        s.notify()
      } catch {
        // 형식이 다르면 무시
      }
    })
    this.sub<VictimCandidateMsg>(ros, TOPICS.victimCandidate, (m) => {
      const img = m.snapshot
      if (!img?.data || s.snapshots.has(m.id)) return
      const fmt = img.format?.includes('png') ? 'png' : 'jpeg'
      s.snapshots.set(m.id, `data:image/${fmt};base64,${img.data}`)
      s.notify()
    }, { queue_length: 10 })     // 후보마다 1초에 한 번, 몇 KB: 줄이지 않는다 (throttle 은 첫 사진을 버릴 수 있다)
    this.advertiseReport(ros)
    this.sub<StringMsg>(ros, TOPICS.missionState, (m) => {
      const next = m.data.trim()
      const prev = s.missionState
      if (next === prev) return
      s.addLog('state', prev == null
        ? `임무 상태: ${stateLabel(next)} (${next})`
        : `임무 상태: ${stateLabel(prev)} → ${stateLabel(next)} (${next})`)
      s.setMissionState(next)
    })
  }

  private onPlanStatus(next: string): void {
    const s = this.store
    if (next === s.planStatus) return
    s.planStatus = next
    const v = planStatusView(next)
    s.addLog(v.tone === 'err' ? 'error' : v.tone === 'ok' ? 'ok' : 'info', `경로 ${v.label} (${next})`, 1)
  }

  private onMap(m: OccupancyGridMsg): void {
    const { width, height, resolution, origin } = m.info
    // 같은 크기/원점이어도 매퍼가 탐색한 셀은 바뀔 수 있다. 데이터까지 같을 때만 재사용한다.
    const lt = m.info.map_load_time
    // slam_toolbox 는 map_load_time 을 채우지 않으므로 받은 시각 (header) 도 본다
    const slam = this.store.mapSource === 'slam'
    const key = (slam ? `${m.header?.stamp?.sec}.${m.header?.stamp?.nanosec}:` : '') + `${width}x${height}@${resolution}:${origin.position.x},${origin.position.y}`
      + `:${yawFromQuaternion(origin.orientation)}:${lt ? `${lt.sec}.${lt.nanosec}` : ''}:${m.data.length}`
    if (this.store.map && key === this.lastMapKey && sameOccupancyData(this.store.map.data, m.data)) return
    const info: MapInfo = {
      originX: origin.position.x,
      originY: origin.position.y,
      originYaw: yawFromQuaternion(origin.orientation),
      resolution,
      width,
      height,
    }
    let rgba: Uint8ClampedArray<ArrayBuffer>
    try {
      rgba = occupancyToRgba(m.data, width, height, MAP_PALETTE)
    } catch (e) {
      this.store.addLog('error', `지도 오류: ${(e as Error).message}`)
      return
    }
    const canvas = document.createElement('canvas')
    canvas.width = width
    canvas.height = height
    canvas.getContext('2d')?.putImageData(new ImageData(rgba, width, height), 0, 0)
    this.store.map = { info, image: canvas, data: m.data, seq: ++this.mapSeq }
    const geom = `${width}x${height}@${resolution}:${origin.position.x},${origin.position.y}`
    const newGeom = geom !== this.lastMapGeom
    this.lastMapKey = key
    this.lastMapGeom = geom
    // 매퍼 · SLAM 지도는 1~2초마다 오므로 크기 · 원점이 바뀔 때만 이벤트로 남긴다
    if (newGeom) this.store.addLog('ok', `지도 수신: ${width}x${height} 칸, ${resolution} m/칸, `
      + `${(width * resolution).toFixed(1)} x ${(height * resolution).toFixed(1)} m, `
      + `origin (${info.originX.toFixed(3)}, ${info.originY.toFixed(3)})`)
    this.store.notify()
  }

  // ---- 발행 -------------------------------------------------------------
  /**
   * 정찰로봇 목표 지점 발행 (/robot1/goal_pose). 발행하지 않으면 경고를 남기고 false:
   * rosbridge 연결 없음, 지도 없음, 목표가 벽(> 50) · 미지(-1) · 지도 밖.
   */
  publishGoal(goal: GoalPose): boolean {
    const s = this.store
    const topic = this.goalTopic
    const reject = (why: string) => {
      s.goalWarning = { text: `목표 지정 안 함: ${why}`, atMs: performance.now() }
      s.addLog('warn', `목표 지정 안 함: ${why} ${formatGoal(goal)}`, 1)
      return false
    }
    if (!this.ros?.isConnected || !topic) return reject('rosbridge 연결 안 됨')
    if (!s.map) return reject('지도를 아직 받지 못함')
    const problem = cellProblemAt(goal.x, goal.y, s.map.info, s.map.data)
    if (problem) return reject(`${CELL_PROBLEM_TEXT[problem]}입니다`)
    s.goalWarning = null
    topic.publish(makePoseStamped(goal, s.simTimeSec))
    s.goal = goal
    s.addLog('state', `목표 지정 ${formatGoal(goal)} → ${TOPICS.robot1Goal.name}`, 1)
    return true
  }

  // ---- 서비스 -----------------------------------------------------------
  /** ⑨ 관제의 최종 보고를 받아 기록하고 ok 로 답한다 → 관제가 ⑩ 탐색 재개 */
  private advertiseReport(ros: Ros): void {
    const s = this.store
    const srv = new Service<ReportRequest, ReportResponse>({ ros, name: REPORT_VICTIM.name, serviceType: REPORT_VICTIM.type })
    this.reportSrv = srv
    srv.advertise((req, res) => {
      s.reports.set(req.id, {
        id: req.id, x: req.position.x, y: req.position.y, pathDistance: req.path_distance,
        decision: req.decision, support: req.support, supportReason: req.support_reason,
        receivedAt: s.simText() ?? clockText(new Date()),
      })
      s.addLog(req.support ? 'victim' : 'info', `보고 수신: 후보 ${req.id} — ${req.support_reason}`)
      res.ok = true
      res.message = 'UI 기록 완료'
      return true
    }).catch((e: unknown) => s.addLog('error', `${REPORT_VICTIM.name} 등록 실패: ${String(e)}`))
  }

  /** ④ 후보 판단 보내기 (0 지원 · 1 취소) */
  confirmVictim(id: number, decision: number): void {
    const s = this.store
    const label = DECISIONS.find((d) => d.code === decision)?.label ?? String(decision)
    const key = `confirm-${id}`
    const ros = this.ros
    if (!ros || !ros.isConnected) {
      s.addLog('warn', `후보 ${id} ${label} 실패: rosbridge 연결 안 됨`)
      return
    }
    if (s.pending[key]) return
    s.pending[key] = true
    s.notify()
    const done = (kind: 'ok' | 'warn' | 'error', text: string) => {
      s.pending[key] = false
      s.addLog(kind, text)
    }
    new Service<ConfirmRequest, TriggerResponse>({ ros, name: CONFIRM_VICTIM.name, serviceType: CONFIRM_VICTIM.type })
      .callService({ id, decision },
        (res) => done(res.success ? 'ok' : 'warn', `후보 ${id} ${label}: ${res.message || (res.success ? '완료' : '거부')}`),
        (err) => done('error', `후보 ${id} ${label} 호출 실패: ${err || '서버 없음'}`),
        SERVICE_TIMEOUT_MS / 1000)
  }

  callTrigger(kind: ServiceKind): void {
    const def = SERVICES[kind]
    const s = this.store
    const robot = kind.startsWith('robot1') ? 1 : kind.startsWith('robot2') ? 2 : 0
    const ros = this.ros
    if (!ros || !ros.isConnected) {
      s.addLog('warn', `${def.label} 요청 실패: rosbridge 연결 안 됨`, robot)
      return
    }
    if (s.pending[kind]) return
    s.pending[kind] = true
    s.addLog('info', `${def.label} 요청 보냄 (${def.name})`, robot)
    let finished = false
    const finish = (kindOfLog: 'ok' | 'warn' | 'error', text: string) => {
      if (finished) return
      finished = true
      window.clearTimeout(timer)
      s.pending[kind] = false
      s.addLog(kindOfLog, text, robot)
    }
    const timer = window.setTimeout(
      () => finish('warn', `${def.label} 응답 없음 (${SERVICE_TIMEOUT_MS / 1000}초 초과)`),
      SERVICE_TIMEOUT_MS)
    const srv = new Service<Record<string, never>, TriggerResponse>({
      ros, name: def.name, serviceType: def.type,
    })
    srv.callService(
      {},
      (res) => {
        if (res.success && kind === 'reset') s.clearMissionView()
        finish(res.success ? 'ok' : 'warn',
          `${def.label} 응답: ${res.success ? '성공' : '거부'} — ${res.message || '(메시지 없음)'}`)
      },
      (err) => finish('error', `${def.label} 호출 실패: ${err || '서버 없음'}`),
      SERVICE_TIMEOUT_MS / 1000,
    )
  }
}
