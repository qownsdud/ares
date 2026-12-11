import { Ros, Service, Topic } from 'roslib'
import { stateLabel } from '../config/missionStates'
import {
  MAP_COMPRESSION, ODOM_THROTTLE_MS, RECONNECT_MAX_MS, RECONNECT_MIN_MS, SERVICE_TIMEOUT_MS,
  SERVICES, TOPICS, type ServiceKind,
} from '../config/rosNames'
import { formatGoal, makePoseStamped, type PoseStampedMsg } from './goalPose'
import { occupancyToRgba, yawFromQuaternion, type GoalPose, type MapInfo, type Point } from '../map/mapGeometry'
import { MAP_PALETTE } from '../theme'
import type { AresStore, RobotId } from './store'
import { formatStamp, stampToSec } from './time'

// ---- 필요한 필드만 정의한 메시지 타입 ------------------------------------
interface Stamp { sec: number; nanosec: number }
interface Header { stamp: Stamp; frame_id: string }
interface Vec3 { x: number; y: number; z: number }
interface Quat { x: number; y: number; z: number; w: number }
interface Pose { position: Vec3; orientation: Quat }
interface OccupancyGridMsg {
  header: Header
  info: { resolution: number; width: number; height: number; origin: Pose }
  data: ArrayLike<number>
}
interface OdometryMsg { header: Header; pose: { pose: Pose }; twist: { twist: { linear: Vec3 } } }
interface PathMsg { header: Header; poses: { pose: Pose }[] }
interface PoseArrayMsg { header: Header; poses: Pose[] }
interface StringMsg { data: string }
interface TriggerResponse { success: boolean; message: string }

const toPoints = (poses: { pose: Pose }[]): Point[] =>
  poses.map((p) => ({ x: p.pose.position.x, y: p.pose.position.y }))

/**
 * rosbridge 연결 관리: 자동 재연결, 토픽 구독, 서비스 호출.
 * 콜백은 store 에 값만 저장한다.
 */
export class RosClient {
  private ros: Ros | null = null
  private topics: Topic<unknown>[] = []
  private goalTopic: Topic<PoseStampedMsg> | null = null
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
    this.goalTopic?.unadvertise()
    this.goalTopic = null
    const ros = this.ros
    this.ros = null
    ros?.close()
  }

  // ---- 구독 -------------------------------------------------------------
  private sub<T>(ros: Ros, def: { name: string; type: string }, cb: (m: T) => void,
    extra: { compression?: string; throttle_rate?: number; queue_length?: number } = {}): void {
    const topic = new Topic<T>({ ros, name: def.name, messageType: def.type, ...extra })
    topic.subscribe(cb)
    this.topics.push(topic as Topic<unknown>)
  }

  private subscribeAll(ros: Ros): void {
    const s = this.store
    this.goalTopic = new Topic<PoseStampedMsg>({
      ros, name: TOPICS.robot1Goal.name, messageType: TOPICS.robot1Goal.type,
    })
    this.goalTopic.advertise()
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
    this.sub<PathMsg>(ros, TOPICS.robot1Trail, (m) => {
      s.robots[1].trail = toPoints(m.poses)
      s.notify()
    })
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

  private onMap(m: OccupancyGridMsg): void {
    const { width, height, resolution, origin } = m.info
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
    this.store.map = { info, image: canvas, seq: ++this.mapSeq }
    // 같은 지도를 다시 받으면 (ui_mock 은 5초마다 재발행) 로그를 남기지 않는다
    const key = `${width}x${height}@${resolution}:${info.originX},${info.originY}`
    if (key !== this.lastMapKey) {
      this.lastMapKey = key
      this.store.addLog('ok', `지도 수신: ${width}x${height} 칸, ${resolution} m/칸, `
        + `${(width * resolution).toFixed(1)} x ${(height * resolution).toFixed(1)} m, `
        + `origin (${info.originX}, ${info.originY})`)
    }
    this.store.notify()
  }

  // ---- 발행 -------------------------------------------------------------
  /** 1호기 목표 지점 발행 (/robot1/goal_pose). 연결이 없으면 로그만 남기고 false. */
  publishGoal(goal: GoalPose): boolean {
    const s = this.store
    const topic = this.goalTopic
    if (!this.ros?.isConnected || !topic) {
      s.addLog('warn', `목표 지정 실패: rosbridge 연결 안 됨 ${formatGoal(goal)}`)
      return false
    }
    topic.publish(makePoseStamped(goal, s.simTimeSec))
    s.goal = goal
    s.addLog('state', `목표 지정 ${formatGoal(goal)} → ${TOPICS.robot1Goal.name}`)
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
