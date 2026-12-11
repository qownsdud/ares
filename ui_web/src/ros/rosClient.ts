import { Ros, Service, Topic } from 'roslib'
import { stateLabel } from '../config/missionStates'
import { planStatusView } from '../config/planStatus'
import {
  GOAL_TOPICS, MAP_COMPRESSION, ODOM_THROTTLE_MS, PLAN_STATUS_TOPICS, RECONNECT_MAX_MS, RECONNECT_MIN_MS,
  SERVICE_TIMEOUT_MS, SERVICES, TOPICS, type ServiceKind,
} from '../config/rosNames'
import { formatGoal, makePoseStamped, type PoseStampedMsg } from './goalPose'
import {
  CELL_PROBLEM_TEXT, cellProblemAt, occupancyToRgba, yawFromQuaternion, type GoalPose, type MapInfo, type Point,
} from '../map/mapGeometry'
import { MAP_PALETTE } from '../theme'
import { ROBOT_IDS, type AresStore, type RobotId } from './store'
import { formatStamp, stampToSec } from './time'
import { appendTrail } from './trail'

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

/** rosbridge subscribe/advertise 요청의 qos 필드 (rosbridge_library qos_extraction 형식) */
export interface RosbridgeQos {
  reliability?: 'reliable' | 'best_effort'
  durability?: 'volatile' | 'transient_local'
  history?: 'keep_last' | 'keep_all'
  depth?: number
}

/** VOLATILE + BEST_EFFORT 구독은 어떤 발행자 QoS 와도 연결된다. */
export const GOAL_SUB_QOS: RosbridgeQos = { reliability: 'best_effort', durability: 'volatile', history: 'keep_last', depth: 5 }

const toPoints = (poses: { pose: Pose }[]): Point[] =>
  poses.map((p) => ({ x: p.pose.position.x, y: p.pose.position.y }))

/**
 * rosbridge 연결 관리: 자동 재연결, 토픽 구독, 서비스 호출.
 * 콜백은 store 에 값만 저장한다.
 */
export class RosClient {
  private ros: Ros | null = null
  private topics: Topic<unknown>[] = []
  private goalTopics: Partial<Record<RobotId, Topic<PoseStampedMsg>>> = {}
  private url = ''
  private attempt = 0
  private everConnected = false
  private dropLogged = false
  private reconnectTimer: number | null = null
  private watchTimer: number | null = null
  private mapSeq = 0
  private lastMapKey = ''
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
    for (const t of Object.values(this.goalTopics)) t?.unadvertise()
    this.goalTopics = {}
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

  private subscribeAll(ros: Ros): void {
    const s = this.store
    for (const id of ROBOT_IDS) {
      const t = new Topic<PoseStampedMsg>({ ros, name: GOAL_TOPICS[id].name, messageType: GOAL_TOPICS[id].type })
      t.advertise()
      this.goalTopics[id] = t
    }
    this.sub<OccupancyGridMsg>(ros, TOPICS.map, (m) => this.onMap(m), { compression: MAP_COMPRESSION })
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
      appendTrail(r.trail, r)
      s.simTimeSec = stampToSec(m.header?.stamp) ?? s.simTimeSec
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
    for (const id of ROBOT_IDS) {
      this.sub<StringMsg>(ros, PLAN_STATUS_TOPICS[id], (m) => this.onPlanStatus(id, m.data.trim()))
    }
    // 목표 마커는 누가 보냈든 (웹 · RViz · CLI · 임무 FSM) 현재 목표를 보여 준다.
    // QoS 를 정하지 않으면 rosbridge 는 "발행자가 모두 TRANSIENT_LOCAL 이면 TRANSIENT_LOCAL" 로
    // 구독하는데, 이 웹이 advertise 한 goal_pose 발행자(rosbridge 발행자는 항상 TRANSIENT_LOCAL)
    // 때문에 TRANSIENT_LOCAL 로 잡혀 RViz · CLI (VOLATILE) 목표를 못 받는다.
    for (const id of ROBOT_IDS) {
      this.sub<PoseStampedMsg>(ros, GOAL_TOPICS[id], (m) => {
        const p = m.pose
        s.goals[id] = { x: p.position.x, y: p.position.y, yaw: yawFromQuaternion(p.orientation) }
        s.notify()
      }, {}, GOAL_SUB_QOS)
    }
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

  private onPlanStatus(id: RobotId, next: string): void {
    const s = this.store
    if (next === s.planStatuses[id]) return
    s.planStatuses[id] = next
    const v = planStatusView(next)
    s.addLog(v.tone === 'err' ? 'error' : v.tone === 'ok' ? 'ok' : 'info', `${id}호기 ${v.label} (${next})`)
  }

  private onMap(m: OccupancyGridMsg): void {
    const { width, height, resolution, origin } = m.info
    // 같은 지도를 다시 받으면 (ui_mock 은 5초마다 재발행, rosbridge 재연결) 이미지를 다시 만들지 않는다
    const lt = m.info.map_load_time
    const key = `${width}x${height}@${resolution}:${origin.position.x},${origin.position.y}`
      + `:${lt ? `${lt.sec}.${lt.nanosec}` : ''}:${m.data.length}`
    if (this.store.map && key === this.lastMapKey) return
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
    this.lastMapKey = key
    this.store.addLog('ok', `지도 수신: ${width}x${height} 칸, ${resolution} m/칸, `
      + `${(width * resolution).toFixed(1)} x ${(height * resolution).toFixed(1)} m, `
      + `origin (${info.originX.toFixed(3)}, ${info.originY.toFixed(3)})`)
    this.store.notify()
  }

  // ---- 발행 -------------------------------------------------------------
  /**
   * 로봇 id 의 목표 지점 발행 (/robotN/goal_pose, 기본 1호기). 발행하지 않으면 경고를 남기고 false:
   * rosbridge 연결 없음, 지도 없음, 목표가 벽(> 50) · 미지(-1) · 지도 밖.
   */
  publishGoal(goal: GoalPose, id: RobotId = 1): boolean {
    const s = this.store
    const topic = this.goalTopics[id]
    const reject = (why: string) => {
      s.goalWarning = { text: `${id}호기 목표 지정 안 함: ${why}`, atMs: performance.now() }
      s.addLog('warn', `${id}호기 목표 지정 안 함: ${why} ${formatGoal(goal)}`)
      return false
    }
    if (!this.ros?.isConnected || !topic) return reject('rosbridge 연결 안 됨')
    if (!s.map) return reject('지도를 아직 받지 못함')
    const problem = cellProblemAt(goal.x, goal.y, s.map.info, s.map.data)
    if (problem) return reject(`${CELL_PROBLEM_TEXT[problem]}입니다`)
    s.goalWarning = null
    topic.publish(makePoseStamped(goal, s.simTimeSec))
    s.goals[id] = goal
    s.addLog('state', `${id}호기 목표 지정 ${formatGoal(goal)} → ${GOAL_TOPICS[id].name}`)
    return true
  }

  // ---- 서비스 -----------------------------------------------------------
  callTrigger(kind: ServiceKind): void {
    const def = SERVICES[kind]
    const s = this.store
    const ros = this.ros
    if (!ros || !ros.isConnected) {
      s.addLog('warn', `${def.label} 요청 실패: rosbridge 연결 안 됨`)
      return
    }
    if (s.pending[kind]) return
    s.pending[kind] = true
    s.addLog('info', `${def.label} 요청 보냄 (${def.name})`)
    let finished = false
    const finish = (kindOfLog: 'ok' | 'warn' | 'error', text: string) => {
      if (finished) return
      finished = true
      window.clearTimeout(timer)
      s.pending[kind] = false
      s.addLog(kindOfLog, text)
    }
    const timer = window.setTimeout(
      () => finish('warn', `${def.label} 응답 없음 (${SERVICE_TIMEOUT_MS / 1000}초 초과)`),
      SERVICE_TIMEOUT_MS)
    const srv = new Service<Record<string, never>, TriggerResponse>({
      ros, name: def.name, serviceType: def.type,
    })
    srv.callService(
      {},
      (res) => finish(res.success ? 'ok' : 'warn',
        `${def.label} 응답: ${res.success ? '성공' : '거부'} — ${res.message || '(메시지 없음)'}`),
      (err) => finish('error', `${def.label} 호출 실패: ${err || '서버 없음'}`),
      SERVICE_TIMEOUT_MS / 1000,
    )
  }
}
