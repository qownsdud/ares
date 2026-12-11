import { useState } from 'react'
import { isMissionState, phaseOf, PHASE_LABELS, stateLabel } from '../config/missionStates'
import { SERVICES, type ServiceKind } from '../config/rosNames'
import { isValidWsUrl } from '../config/wsUrl'
import type { AresStore, ConnStatus, RobotId } from '../ros/store'
import { COLORS, ROBOT_COLORS } from '../theme'

const CONN_TEXT: Record<ConnStatus, string> = {
  connecting: '연결 중',
  connected: '연결됨',
  disconnected: '끊김',
  reconnecting: '재연결 중',
}

const num = (v: number) => (Math.abs(v) < 0.005 ? 0 : v)

// ---------------------------------------------------------------------------
export function TopBar({ store, onConnect }: { store: AresStore; onConnect: (url: string) => void }) {
  const [open, setOpen] = useState(false)
  const [draft, setDraft] = useState('')
  const { status, url, attempt } = store.conn
  const valid = isValidWsUrl(draft)

  return (
    <header className="topbar">
      <div className="brand">
        <span className="logo">ARES</span>
        <span className="brand-sep" />
        <span className="brand-sub">재난 구조 관제</span>
      </div>

      <div className="topbar-right">
        <div className="conn-wrap">
          <button className={`conn is-${status}`} title="rosbridge 주소 설정"
            onClick={() => { setDraft(url); setOpen((o) => !o) }}>
            <i className="conn-dot" />
            <span>rosbridge {CONN_TEXT[status]}{status !== 'connected' && attempt > 0 ? ` (${attempt})` : ''}</span>
            <span className="conn-url">{url.replace(/^wss?:\/\//, '')}</span>
          </button>
          {open && (
            <form className="popover" onSubmit={(e) => {
              e.preventDefault()
              if (!valid) return
              onConnect(draft.trim())
              setOpen(false)
            }}>
              <label htmlFor="ws-url">rosbridge 주소</label>
              <input id="ws-url" value={draft} spellCheck={false} autoFocus
                onChange={(e) => setDraft(e.target.value)} placeholder="ws://10.10.0.5:9090" />
              <p className={valid ? 'popover-note' : 'popover-err'}>
                {valid ? <>URL에 <code>?ws=ws://IP:9090</code>을 붙여도 됩니다.</> : 'ws:// 또는 wss:// 주소를 입력하세요.'}
              </p>
              <div className="popover-actions">
                <button type="button" className="btn ghost" onClick={() => setOpen(false)}>취소</button>
                <button type="submit" className="btn primary" disabled={!valid}>연결</button>
              </div>
            </form>
          )}
        </div>
        <div className="simtime" title="가장 최근 메시지의 header.stamp">
          <span className="label">시뮬레이션 시각</span>
          <span className="value">{store.simText() ?? '—'}</span>
        </div>
      </div>
    </header>
  )
}

// ---------------------------------------------------------------------------
const STATE_TONE: Record<string, string> = {
  IDLE: 'neutral',
  DONE: 'ok',
  ERROR: 'err',
  VICTIM_FOUND: 'err',
}

export function MissionPanel({ store, onCall }: { store: AresStore; onCall: (k: ServiceKind) => void }) {
  const s = store.missionState
  const phase = phaseOf(s)
  const done = s === 'DONE'
  const tone = s == null ? 'none' : (STATE_TONE[s] ?? 'active')

  return (
    <section className="panel section">
      <div className="section-head">
        <h2>임무</h2>
        <span className="code">{s == null ? '/mission/state 대기' : s}{s != null && !isMissionState(s) ? ' · 미정의' : ''}</span>
      </div>

      <div className={`state tone-${tone}`}>
        <i className="state-dot" />
        <span>{stateLabel(s)}</span>
      </div>

      <ol className="phases" aria-label="임무 단계">
        {[1, 2, 3, 4].map((p) => {
          const st = done || (phase != null && p < phase) ? 'done' : p === phase ? 'current' : 'todo'
          return (
            <li key={p} className={st}>
              <span className="bar" />
              <span className="phase-name"><b>{p}</b>{PHASE_LABELS[p]}</span>
            </li>
          )
        })}
      </ol>

      <div className="actions">
        <button className="btn primary lg" onClick={() => onCall('start')} disabled={store.pending.start}
          title={SERVICES.start.name}>
          {store.pending.start ? '요청 중…' : '출동'}
        </button>
        <button className="btn danger lg" onClick={() => onCall('stop')} disabled={store.pending.stop}
          title={SERVICES.stop.name}>
          {store.pending.stop ? '요청 중…' : '정지'}
        </button>
      </div>
    </section>
  )
}

// ---------------------------------------------------------------------------
function HeadingIcon({ yaw }: { yaw: number }) {
  // 화면은 y 가 아래로 증가하므로 회전 방향을 뒤집는다 (0° = 오른쪽, 90° = 위)
  return (
    <svg className="heading-icon" viewBox="-6 -6 12 12" aria-hidden>
      <path d="M5 0 L-3.5 3.5 L-2 0 L-3.5 -3.5 Z" transform={`rotate(${(-yaw * 180) / Math.PI})`} />
    </svg>
  )
}

function RobotRow({ store, id }: { store: AresStore; id: RobotId }) {
  const r = store.robots[id]
  const deg = (Math.atan2(Math.sin(r.yaw), Math.cos(r.yaw)) * 180) / Math.PI
  const v = (text: string, unit?: string) => (r.hasPose ? <>{text}{unit && <small>{unit}</small>}</> : '—')
  return (
    <div className={`robot ${r.online ? 'online' : 'offline'}`}>
      <div className="robot-head">
        <i className="robot-swatch" style={{ background: r.online ? ROBOT_COLORS[id] : COLORS.offline }} />
        <span className="robot-name">{id}호기</span>
        <span className="robot-role">{id === 1 ? '정찰' : '지원'}</span>
        <span className={`status ${r.online ? 'ok' : ''}`}>{r.online ? '수신 중' : '연결 끊김'}</span>
      </div>
      <dl className="metrics">
        <div><dt>X</dt><dd>{v(num(r.x).toFixed(2), 'm')}</dd></div>
        <div><dt>Y</dt><dd>{v(num(r.y).toFixed(2), 'm')}</dd></div>
        <div><dt>방향</dt><dd>{r.hasPose ? <>{num(deg).toFixed(0)}°<HeadingIcon yaw={r.yaw} /></> : '—'}</dd></div>
        <div><dt>속도</dt><dd>{v(num(r.speed).toFixed(2), 'm/s')}</dd></div>
      </dl>
    </div>
  )
}

export function RobotsPanel({ store }: { store: AresStore }) {
  return (
    <section className="panel section">
      <div className="section-head"><h2>로봇</h2></div>
      <RobotRow store={store} id={1} />
      <div className="divider" />
      <RobotRow store={store} id={2} />
    </section>
  )
}

// ---------------------------------------------------------------------------
export function VictimsPanel({ store }: { store: AresStore }) {
  const vs = store.victims
  return (
    <section className="panel section victims">
      <div className="section-head">
        <h2>요구조자</h2>
        <span className={`count ${vs.length ? 'has' : ''}`}>{vs.length}</span>
      </div>
      {vs.length === 0 ? (
        <p className="empty">발견된 요구조자가 없습니다.</p>
      ) : (
        <table className="victim-table">
          <thead><tr><th>번호</th><th>X</th><th>Y</th><th>발견 시각</th></tr></thead>
          <tbody>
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
      )}
    </section>
  )
}

// ---------------------------------------------------------------------------
export function EventLog({ store }: { store: AresStore }) {
  return (
    <section className="panel log">
      <div className="section-head">
        <h2>이벤트</h2>
        <span className="code">최신순</span>
      </div>
      <ul className="log-list">
        {store.log.map((e) => (
          <li key={e.id} className={`k-${e.kind}`}>
            <time>{e.sim ?? e.wall}</time>
            <i className="log-dot" />
            <span>{e.text}</span>
          </li>
        ))}
      </ul>
    </section>
  )
}
