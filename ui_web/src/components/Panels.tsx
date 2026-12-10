import { useEffect, useState } from 'react'
import { isMissionState, phaseOf, PHASE_LABELS, stateLabel } from '../config/missionStates'
import { SERVICES, type ServiceKind } from '../config/rosNames'
import { isValidWsUrl } from '../config/wsUrl'
import type { AresStore, ConnStatus, RobotId } from '../ros/store'
import { clockText } from '../ros/time'
import { COLORS, ROBOT_COLORS } from '../theme'

const CONN_TEXT: Record<ConnStatus, string> = {
  connecting: '연결 중',
  connected: '연결됨',
  disconnected: '끊김',
  reconnecting: '재연결 중',
}

// ---------------------------------------------------------------------------
export function TopBar({ store, onConnect }: { store: AresStore; onConnect: (url: string) => void }) {
  const [now, setNow] = useState(() => new Date())
  const [open, setOpen] = useState(false)
  const [draft, setDraft] = useState(store.conn.url)
  useEffect(() => {
    const id = window.setInterval(() => setNow(new Date()), 1000)
    return () => window.clearInterval(id)
  }, [])
  const { status, url, attempt } = store.conn
  const valid = isValidWsUrl(draft)

  return (
    <header className="topbar">
      <div className="brand">
        <span className="logo">ARES</span>
        <span className="subtitle">재난 현장 다중 로봇 구조 관제</span>
      </div>
      <div className="topbar-right">
        <div className="chips">
          {([1, 2] as RobotId[]).map((id) => (
            <span key={id} className="chip">
              <i className={`dot ${store.robots[id].online ? 'on' : ''}`} />{id}호기
            </span>
          ))}
          <span className="chip">
            <i className={`dot ${store.map ? 'on' : ''}`} />지도
          </span>
        </div>
        <div className="conn-wrap">
          <button className={`conn conn-${status}`} onClick={() => { setDraft(url); setOpen((o) => !o) }}
            title="rosbridge 주소 설정">
            <i className="dot" />
            <span className="conn-label">rosbridge {CONN_TEXT[status]}
              {status !== 'connected' && attempt > 0 ? ` · ${attempt}회` : ''}</span>
            <span className="conn-url">{url}</span>
            <span className="gear">⚙</span>
          </button>
          {open && (
            <form className="conn-pop" onSubmit={(e) => {
              e.preventDefault()
              if (!valid) return
              onConnect(draft.trim())
              setOpen(false)
            }}>
              <label htmlFor="ws-url">rosbridge 주소</label>
              <input id="ws-url" value={draft} spellCheck={false} autoFocus
                onChange={(e) => setDraft(e.target.value)} placeholder="ws://10.10.0.5:9090" />
              {!valid && <div className="pop-err">ws:// 또는 wss:// 로 시작하는 주소를 입력하세요</div>}
              <div className="pop-row">
                <span className="pop-note">URL 에 <code>?ws=ws://IP:9090</code> 을 붙여도 됩니다</span>
                <button type="submit" className="tool primary" disabled={!valid}>연결</button>
              </div>
            </form>
          )}
        </div>
        <div className="clock">
          <div><span className="clock-cap">시뮬레이션</span>{store.simText() ?? '--'}</div>
          <div><span className="clock-cap">현재</span>{clockText(now)}</div>
        </div>
      </div>
    </header>
  )
}

// ---------------------------------------------------------------------------
const STATE_COLOR: Record<string, string> = {
  IDLE: COLORS.muted,
  DONE: COLORS.ok,
  ERROR: COLORS.err,
  VICTIM_FOUND: COLORS.err,
  DISPATCH_R2: COLORS.robot2,
  DELIVERING: COLORS.warn,
}

export function MissionCard({ store, onCall, connected }: {
  store: AresStore; onCall: (k: ServiceKind) => void; connected: boolean
}) {
  const s = store.missionState
  const phase = phaseOf(s)
  const done = s === 'DONE'
  const color = s == null ? COLORS.dim : (STATE_COLOR[s] ?? COLORS.accent)
  const code = s == null
    ? '/mission/state 대기 중'
    : `${s}${isMissionState(s) ? '' : ' · 정의되지 않은 상태'}${phase ? `  ·  ${phase}/4 단계 ${PHASE_LABELS[phase]}` : ''}`

  return (
    <section className="card mission">
      <div className="card-title">임무</div>
      <div className="state" style={{ color: COLORS.text }}>
        <i className="state-dot" style={{ background: color, boxShadow: `0 0 12px ${color}` }} />
        {stateLabel(s)}
      </div>
      <div className="state-code">{code}</div>
      <ol className="stepper">
        {[1, 2, 3, 4].map((p) => {
          const st = done || (phase != null && p < phase) ? 'done' : p === phase ? 'current' : 'todo'
          return (
            <li key={p} className={`step ${st}`}>
              <span className="step-dot">{st === 'done' ? '✓' : p}</span>
              <span className="step-name">{PHASE_LABELS[p]}</span>
            </li>
          )
        })}
      </ol>
      <div className="actions">
        {(['start', 'stop'] as ServiceKind[]).map((k) => (
          <button key={k} className={`big ${k}`} onClick={() => onCall(k)}
            disabled={store.pending[k]}
            title={connected ? SERVICES[k].name : 'rosbridge 연결 안 됨'}>
            {store.pending[k] ? '요청 중…' : k === 'start' ? '▶  출동' : '■  정지'}
          </button>
        ))}
      </div>
    </section>
  )
}

// ---------------------------------------------------------------------------
function Dial({ yaw, color }: { yaw: number | null; color: string }) {
  const deg = yaw == null ? 0 : (-yaw * 180) / Math.PI
  return (
    <svg className="dial" viewBox="-25 -25 50 50" aria-hidden>
      <circle r="22" className="dial-face" />
      {Array.from({ length: 8 }, (_, k) => {
        const a = (k * Math.PI) / 4
        const r0 = k % 2 === 0 ? 16 : 19
        return <line key={k} x1={Math.cos(a) * r0} y1={Math.sin(a) * r0}
          x2={Math.cos(a) * 21} y2={Math.sin(a) * 21} className="dial-tick" />
      })}
      {yaw != null && (
        <polygon points="15,0 -5,6 -5,-6" fill={color} transform={`rotate(${deg})`} />
      )}
      <circle r="2.5" fill={COLORS.text} />
    </svg>
  )
}

const num = (v: number) => (Math.abs(v) < 0.005 ? 0 : v)

export function RobotCard({ store, id }: { store: AresStore; id: RobotId }) {
  const r = store.robots[id]
  const color = ROBOT_COLORS[id]
  const deg = (Math.atan2(Math.sin(r.yaw), Math.cos(r.yaw)) * 180) / Math.PI
  const metric = (v: string, unit: string) => r.hasPose ? <>{v}<small>{unit}</small></> : '—'
  return (
    <section className={`card robot ${r.online ? '' : 'offline'}`} style={{ borderTopColor: color }}>
      <div className="robot-head">
        <span className="robot-name" style={{ color }}>{id}호기</span>
        <span className="robot-role">{id === 1 ? '정찰 · 열화상 탐색' : '지원 · 물자 전달'}</span>
        <span className="spacer" />
        <span className={`badge ${r.online ? 'live' : ''}`}>● {r.online ? 'LIVE' : '연결 끊김'}</span>
      </div>
      <div className="robot-body">
        <Dial yaw={r.hasPose ? r.yaw : null} color={r.online ? color : COLORS.offline} />
        <dl className="metrics">
          <div><dt>X</dt><dd>{metric(num(r.x).toFixed(2), ' m')}</dd></div>
          <div><dt>Y</dt><dd>{metric(num(r.y).toFixed(2), ' m')}</dd></div>
          <div><dt>방향</dt><dd>{metric(num(deg).toFixed(0), '°')}</dd></div>
          <div><dt>속도</dt><dd>{metric(num(r.speed).toFixed(2), ' m/s')}</dd></div>
        </dl>
      </div>
    </section>
  )
}

// ---------------------------------------------------------------------------
export function VictimTable({ store }: { store: AresStore }) {
  const vs = store.victims
  return (
    <section className="card victims">
      <div className="card-head">
        <span className="card-title">요구조자</span>
        <span className={`count ${vs.length ? 'has' : ''}`}>{vs.length}명</span>
      </div>
      <div className="table-wrap">
        <table>
          <thead><tr><th>#</th><th>X (m)</th><th>Y (m)</th><th>발견 시각</th></tr></thead>
          <tbody>
            {vs.length === 0 && <tr><td colSpan={4} className="empty">아직 발견된 요구조자가 없습니다</td></tr>}
            {vs.map((v) => (
              <tr key={v.id}>
                <td><span className="vid">{v.id}</span></td>
                <td>{num(v.x).toFixed(2)}</td>
                <td>{num(v.y).toFixed(2)}</td>
                <td>{v.foundAt}</td>
              </tr>
            ))}
          </tbody>
        </table>
      </div>
    </section>
  )
}

// ---------------------------------------------------------------------------
const KIND_LABEL = { state: '상태', victim: '발견', ok: '정상', warn: '경고', error: '오류', info: '정보' }

export function EventLog({ store }: { store: AresStore }) {
  return (
    <section className="card log">
      <div className="card-head">
        <span className="card-title">이벤트 로그</span>
        <span className="log-note">최신 항목이 위 · 시각 / 시뮬레이션 시각</span>
      </div>
      <ul className="log-list">
        {store.log.map((e) => (
          <li key={e.id} className={`log-${e.kind}`}>
            <span className="log-time">{e.wall}</span>
            <span className="log-sim">{e.sim ?? '—'}</span>
            <span className="log-kind">{KIND_LABEL[e.kind]}</span>
            <span className="log-text">{e.text}</span>
          </li>
        ))}
      </ul>
    </section>
  )
}
