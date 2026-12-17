import { useLayoutEffect, useRef, useState } from 'react'
import { isMissionState, phaseOf, PHASE_LABELS, stateLabel } from '../config/missionStates'
import { CONFIRM_VICTIM, DECISIONS, SERVICES, type ServiceKind } from '../config/rosNames'
import { ROBOT_NAMES, TASK_TEXT } from '../config/robots'
import { isValidWsUrl } from '../config/wsUrl'
import type { AresStore, ConnStatus, RobotId } from '../ros/store'
import { COLORS, ROBOT_COLORS } from '../theme'
import { canSendControl, pageItems } from '../config/controlSafety'
import { selectLogEntries } from '../ros/logView'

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
        <span className="brand-mark" aria-hidden="true">A</span><span className="logo">ARES</span>
        <span className="brand-sep" />
        <h1 className="brand-sub">병원 로봇 관제</h1>
      </div>

      <div className="topbar-right">
        <div className="conn-wrap">
          <button className={`conn is-${status}`} title="rosbridge 주소 설정" aria-expanded={open} aria-controls="connection-form"
            onClick={() => { setDraft(url); setOpen((o) => !o) }}>
            <i className="conn-dot" />
            <span>rosbridge {CONN_TEXT[status]}{status !== 'connected' && attempt > 0 ? ` (${attempt})` : ''}</span>
            <span className="conn-url">{url.replace(/^wss?:\/\//, '')}</span>
          </button>
          {open && (
            <form className="popover" id="connection-form" onKeyDown={(e) => { if (e.key === 'Escape') setOpen(false) }} onSubmit={(e) => {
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
  INITIALIZING: 'active',
  DONE: 'ok',
  ERROR: 'err',
  VICTIM_FOUND: 'err',
}

/** 출동 조건: 지도 · 로봇별 이동 서버 · 위치 · 초기화 서비스. 하나라도 ✗ 면 출동이 거절된다. */
function Readiness({ store }: { store: AresStore }) {
  const r = store.readiness
  if (r == null) return <p className="readiness muted">출동 조건: mission_fsm 응답 없음</p>
  const failed = r.items.filter((item) => !item.ok)
  const connected = store.conn.status === 'connected'
  return (
    <div className={`readiness readiness-compact ${connected && r.ready ? 'ok' : 'bad'}`}>
      <details>
        <summary><span className="readiness-head">{!connected ? '연결 끊김 · 이전 출동 조건' : r.ready ? '✓ 출동 가능' : `✗ 출동 불가 · ${failed.length}개 미충족`}</span><span className="readiness-toggle">상세</span></summary>
        <div className="readiness-details"><strong>출동 조건 상세</strong><ul>{r.items.map((it) => <li key={it.name} className={it.ok ? 'ok' : 'bad'}>{it.ok ? '✓' : '✗'} {it.name}</li>)}</ul></div>
      </details>
      {connected && !r.ready && failed.length > 0 && <p className="readiness-failed" title={failed.map((it) => it.name).join(', ')}>{failed.slice(0, 2).map((it) => it.name).join(' · ')}{failed.length > 2 ? ` 외 ${failed.length - 2}개` : ''}</p>}
    </div>
  )
}

export function MissionPanel({ store, onCall }: { store: AresStore; onCall: (k: ServiceKind) => void }) {
  const [confirmReset, setConfirmReset] = useState(false)
  const s = store.missionState
  const phase = phaseOf(s)
  const done = s === 'DONE'
  const tone = s == null ? 'none' : (STATE_TONE[s] ?? 'active')

  return (
    <section className="panel section mission-panel">
      <div className="section-head">
        <h2><span className="section-index">01</span>임무 제어</h2>
        <span className="code">{s == null ? '/mission/state 대기' : s}{s != null && !isMissionState(s) ? ' · 미정의' : ''}</span>
      </div>

      <div className={`state tone-${tone}`}>
        <i className="state-dot" />
        <span>{stateLabel(s)}</span>
      </div>
      {s === 'ERROR' && store.readiness?.lastError && (
        <p className="state-error">{store.readiness.lastError}</p>
      )}
      <Readiness store={store} />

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
        <button className="btn primary lg" onClick={() => onCall('start')} disabled={!canSendControl(store.conn.status, store.pending.start)}
          title={SERVICES.start.name}>
          {store.pending.start ? '요청 중…' : '출동'}
        </button>
        <button className="btn danger lg" onClick={() => onCall('stop')} disabled={!canSendControl(store.conn.status, store.pending.stop)}
          title={SERVICES.stop.name}>
          {store.pending.stop ? '요청 중…' : '정지'}
        </button>
        <button className="btn lg wide" onClick={() => setConfirmReset(true)} disabled={!canSendControl(store.conn.status, store.pending.reset)}
          title={`${SERVICES.reset.name} (테스트용: IDLE + 로봇 시작 위치 복귀)`}>
          {store.pending.reset ? '요청 중…' : '초기화'}
        </button>
      </div>
      {confirmReset && <div className="reset-confirm" role="group" aria-label="임무 초기화 확인"><p>임무 기록을 지우고 로봇을 시작 위치로 복귀시킵니다.</p><button className="btn danger" disabled={!canSendControl(store.conn.status, store.pending.reset)} onClick={() => { setConfirmReset(false); onCall('reset') }}>초기화 실행</button><button className="btn" onClick={() => setConfirmReset(false)}>취소</button></div>}
      {store.conn.status !== 'connected' && <p className="control-disabled-note" role="status">ROS 연결 후 제어할 수 있습니다.</p>}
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

function RobotRow({ store, id, onCall }: { store: AresStore; id: RobotId; onCall: (k: ServiceKind) => void }) {
  const r = store.robots[id]
  const t = store.robotTask[id]
  const startKey: ServiceKind = id === 1 ? 'robot1Start' : 'robot2Start'
  const stopKey: ServiceKind = id === 1 ? 'robot1Stop' : 'robot2Stop'
  const deg = (Math.atan2(Math.sin(r.yaw), Math.cos(r.yaw)) * 180) / Math.PI
  const v = (text: string, unit?: string) => (r.hasPose ? <>{text}{unit && <small>{unit}</small>}</> : '—')
  return (
    <div className={`robot ${r.online ? 'online' : 'offline'}`}>
      <div className="robot-head">
        <i className="robot-swatch" style={{ background: r.online ? ROBOT_COLORS[id] : COLORS.offline }} />
        <span className="robot-name">{ROBOT_NAMES[id]}</span>
        <span className={`status ${r.online ? 'ok' : ''}`}>{r.online ? '수신 중' : '연결 끊김'}</span>
      </div>
      <div className="robot-task">
        <span>{t ? (id === 2 && t.task === 'RETURNING' && t.queue ? '물자 받으러 기지 복귀' : (t.task === 'RETURN_FAILED' ? '기지 복귀 실패 (출동 누르면 재시도)' : TASK_TEXT[t.task] ?? t.task)) : '임무 정보 없음'}</span>
        {t?.paused && <span className="paused-badge">정지됨</span>}
        {t?.held && <span className="held-badge" title="후보 확인 · 보고가 끝나면 탐색을 이어 갑니다">후보 확인 대기</span>}
        {t?.yielding && <span className="held-badge" title="다른 로봇이 지나가면 다시 출발합니다">충돌 감지 · 대기</span>}
        {id === 2 && t?.queue ? <span className="robot-queue">대기 {t.queue}명</span> : null}
      </div>
      <dl className="metrics">
        <div><dt>X</dt><dd>{v(num(r.x).toFixed(2), 'm')}</dd></div>
        <div><dt>Y</dt><dd>{v(num(r.y).toFixed(2), 'm')}</dd></div>
        <div><dt>방향</dt><dd>{r.hasPose ? <>{num(deg).toFixed(0)}°<HeadingIcon yaw={r.yaw} /></> : '—'}</dd></div>
        <div><dt>속도</dt><dd>{v(num(r.speed).toFixed(2), 'm/s')}</dd></div>
      </dl>
      <div className="robot-actions">
        <button className="btn primary" onClick={() => onCall(startKey)} disabled={!canSendControl(store.conn.status, store.pending[startKey])}
          title={`${SERVICES[startKey].name}${id === 1 ? ' (임무 전이면 임무 시작)' : ' (대기 중인 지원 요청으로 출동)'}`}>
          {store.pending[startKey] ? '요청 중…' : t?.paused ? '재출동' : '출동'}
        </button>
        <button className="btn danger" onClick={() => onCall(stopKey)} disabled={!canSendControl(store.conn.status, store.pending[stopKey])}
          title={`${SERVICES[stopKey].name} (이 로봇만 그 자리에 정지, 임무는 계속)`}>
          {store.pending[stopKey] ? '요청 중…' : '정지'}
        </button>
      </div>
    </div>
  )
}

export function RobotsPanel({ store, onCall }: { store: AresStore; onCall: (k: ServiceKind) => void }) {
  return (
    <section className="panel section robots-panel">
      <div className="section-head"><h2><span className="section-index">03</span>로봇 상태</h2><span className="code">실시간 ODOM</span></div>
      <RobotRow store={store} id={1} onCall={onCall} />
      <div className="divider" />
      <RobotRow store={store} id={2} onCall={onCall} />
    </section>
  )
}

// ---------------------------------------------------------------------------
/** 후보 상태 → 화면 글자 · 색 */
export const CANDIDATE_STATUS: Record<string, { text: string; tone: 'wait' | 'ok' | 'alive' | 'muted' | 'err' }> = {
  PENDING: { text: '판단 대기', tone: 'wait' },
  SUPPORT: { text: '지원', tone: 'ok' },
  CANCELLED: { text: '취소', tone: 'muted' },
  AUTO_SUPPORT: { text: '자동 지원', tone: 'ok' },
  AUTO_CANCELLED: { text: '자동 취소', tone: 'muted' },
  DIRECT: { text: '바로 지원', tone: 'ok' },
  EXPIRED: { text: '판단 전 임무 종료', tone: 'err' },
}
export const candidateStatus = (s: string) => CANDIDATE_STATUS[s] ?? { text: s, tone: 'muted' as const }

/** ③④⑨ 후보 목록: 스냅샷 · 신뢰도 · 위치를 보고 관제사가 지원(보급로봇 출동) / 취소를 고른다. */
export function CandidatesPanel({ store, onDecide }: {
  store: AresStore
  onDecide: (id: number, decision: number) => void
}) {
  const [requestedPage, setPage] = useState(0)
  const cs = [...store.candidates].sort((a, b) =>
    Number(b.status === 'PENDING') - Number(a.status === 'PENDING') || b.id - a.id)
  const waiting = cs.filter((c) => c.status === 'PENDING').length
  const { items, page, pages } = pageItems(cs, requestedPage, 2)
  return (
    <section className="panel section victims candidates-panel">
      <div className="section-head">
        <h2><span className="section-index">04</span>구조 후보</h2>
        {waiting > 0 && <span className="count has" title="판단을 기다리는 후보">대기 {waiting}</span>}
        <span className="code">{cs.length}건</span>
      </div>
      {cs.length === 0 ? (
        <p className="empty">아직 후보가 없습니다.</p>
      ) : (
        <ul className="cand-list">
          {items.map((c) => {
            const st = candidateStatus(c.status)
            const snap = store.snapshots.get(c.id)
            const rep = store.reports.get(c.id)
            const busy = !!store.pending[`confirm-${c.id}`]
            return (
              <li key={c.id} className={`cand tone-${st.tone}`}>
                {snap
                  ? <img className="cand-snap" src={snap} alt={`후보 ${c.id} 스냅샷`} />
                  : <div className="cand-snap none">사진 없음</div>}
                <div className="cand-body">
                  <div className="cand-head">
                    <span className="vid">{c.victim_no != null ? c.victim_no : (c.status === 'PENDING' ? '?' : '×')}</span>
                    <span className={`cand-status tone-${st.tone}`}>{st.text}</span>
                    <span className="cand-conf" title="AI 신뢰도">{Math.round(c.confidence * 100)}%</span>
                  </div>
                  <div className="cand-meta">
                    x {num(c.x).toFixed(1)} · y {num(c.y).toFixed(1)} m
                    {c.path_distance > 0 && <> · 거리 {c.path_distance.toFixed(1)} m</>}
                  </div>
                  {c.status === 'PENDING' ? (
                    <>
                      <div className="cand-actions">
                        {DECISIONS.map((d) => (
                          <button key={d.code} className={`btn ${d.key === 'CANCEL' ? 'ghost' : 'primary'}`}
                             disabled={!canSendControl(store.conn.status, busy)} title={`${CONFIRM_VICTIM.name} decision=${d.code}`}
                            onClick={() => onDecide(c.id, d.code)}>
                            {d.label}
                          </button>
                        ))}
                      </div>
                      {c.auto_in_s != null && (
                        <div className="cand-auto">
                          {Math.ceil(c.auto_in_s)}초 뒤 {c.auto_action === 'CANCEL' ? '자동 취소' : '자동 지원'}
                        </div>
                      )}
                    </>
                  ) : (
                    <div className="cand-result">
                      {rep ? rep.supportReason : (c.result ?? '')}
                      {c.reported === false && c.status !== 'EXPIRED' && <span className="cand-wait"> · 보고 대기</span>}
                    </div>
                  )}
                </div>
              </li>
            )
          })}
        </ul>
      )}
      {pages > 1 && <div className="pagination"><button className="btn" aria-label="후보 이전 페이지" disabled={page === 0} onClick={() => setPage(page - 1)}>이전</button><span>{page + 1} / {pages}</span><button className="btn" aria-label="후보 다음 페이지" disabled={page === pages - 1} onClick={() => setPage(page + 1)}>다음</button></div>}
    </section>
  )
}

// ---------------------------------------------------------------------------
/**
 * 요구조자 후보 알림: 확인 대기 후보가 생기면 화면 위 가운데에 띄운다.
 * 여기서 바로 지원(보급로봇 출동) · 취소를 고를 수 있고, 판단이 끝나면(자동 포함) 저절로 사라진다.
 * × 로 닫으면 그 후보는 다시 띄우지 않는다 (오른쪽 후보 목록에는 남아 있음).
 */
export function CandidateAlert({ store, onDecide }: {
  store: AresStore
  onDecide: (id: number, decision: number) => void
}) {
  const [closed, setClosed] = useState<Set<number>>(() => new Set())
  const waiting = store.candidates.filter((c) => c.status === 'PENDING')
  const shown = waiting.filter((c) => !closed.has(c.id))
  if (shown.length === 0) return null
  const c = shown.reduce((a, b) => (b.id > a.id ? b : a))      // 가장 최근 후보
  const snap = store.snapshots.get(c.id)
  const busy = !!store.pending[`confirm-${c.id}`]
  const others = waiting.length - 1
  return (
    <div className="cand-alert" role="alertdialog" aria-live="assertive" aria-label={`요구조자 후보 ${c.id} 발견`}>
      <div className="cand-alert-head">
        <i className="cand-alert-dot" />
        <strong>요구조자 후보 발견</strong>
        <span className="vid cand-alert-id">?</span>
        {others > 0 && <span className="cand-alert-more">확인 대기 {others}건 더</span>}
        <button className="cand-alert-close" aria-label="알림 닫기" title="알림 닫기 (후보 목록에는 남음)"
          onClick={() => setClosed((s) => new Set(s).add(c.id))}>×</button>
      </div>
      <div className="cand-alert-body">
        {snap
          ? <img className="cand-alert-snap" src={snap} alt={`후보 ${c.id} 스냅샷`} />
          : <div className="cand-alert-snap none">사진 없음</div>}
        <div className="cand-alert-info">
          <div className="cand-alert-conf">신뢰도 <b>{Math.round(c.confidence * 100)}%</b></div>
          <div className="cand-meta">
            x {num(c.x).toFixed(1)} · y {num(c.y).toFixed(1)} m
            {c.path_distance > 0 && <> · 거리 {c.path_distance.toFixed(1)} m</>}
          </div>
          <div className="cand-meta">지원: 보급로봇 출동 · 취소: 탐색만 재개</div>
          {c.auto_in_s != null && (
            <div className="cand-auto">
              {Math.ceil(c.auto_in_s)}초 뒤 {c.auto_action === 'CANCEL' ? '자동 취소' : '자동 지원'}
            </div>
          )}
        </div>
      </div>
      <div className="cand-actions">
        {DECISIONS.map((d) => (
          <button key={d.code} className={`btn ${d.key === 'CANCEL' ? 'ghost' : 'primary'}`}
            disabled={!canSendControl(store.conn.status, busy)} title={`${CONFIRM_VICTIM.name} decision=${d.code}`}
            onClick={() => onDecide(c.id, d.code)}>
            {d.label}
          </button>
        ))}
      </div>
    </div>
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
export function EventLog({ store, robot, title = '이벤트 로그' }: { store: AresStore; robot?: 0 | RobotId; title?: string }) {
  const [filter, setFilter] = useState('all')
  const listRef = useRef<HTMLUListElement>(null)
  const followRef = useRef(true)
  const anchorRef = useRef<{ id: string; offset: number } | null>(null)
  const previousFilter = useRef(filter)
  const [following, setFollowing] = useState(true)
  const filtered = selectLogEntries(store.log, robot, filter)
  const filterId = `log-filter-${robot ?? 'all'}`

  const rememberAnchor = () => {
    const list = listRef.current
    if (!list) return
    const top = list.getBoundingClientRect().top
    const firstVisible = Array.from(list.children).find((child) => child.getBoundingClientRect().bottom > top + 1) as HTMLElement | undefined
    anchorRef.current = firstVisible?.dataset.logId ? { id: firstVisible.dataset.logId, offset: firstVisible.getBoundingClientRect().top - top } : null
  }

  useLayoutEffect(() => {
    const list = listRef.current
    if (!list) return
    if (followRef.current || previousFilter.current !== filter) {
      list.scrollTop = 0
      followRef.current = true
      setFollowing(true)
      anchorRef.current = null
    } else if (anchorRef.current) {
      const anchor = Array.from(list.children).find((child) => (child as HTMLElement).dataset.logId === anchorRef.current?.id)
      if (anchor) list.scrollTop += anchor.getBoundingClientRect().top - list.getBoundingClientRect().top - anchorRef.current.offset
      rememberAnchor()
    }
    previousFilter.current = filter
  }, [filtered[0]?.id, filtered.length, filter])

  const showLatest = () => {
    if (listRef.current) listRef.current.scrollTop = 0
    followRef.current = true
    setFollowing(true)
    rememberAnchor()
  }

  return (
    <section className={`panel log ${robot === 0 ? 'control-log' : 'robot-log'}`} aria-label={title}>
      <div className="section-head">
        <h2>{robot === 0 ? <span className="section-index">05</span> : <i className="robot-swatch" style={{ background: ROBOT_COLORS[robot ?? 1] }} />}{title}<span className="log-total">{filtered.length}</span></h2>
        <div className="log-tools"><label className={robot == null ? '' : 'visually-hidden'} htmlFor={filterId}>{title} 유형</label><select id={filterId} value={filter} onChange={(e) => setFilter(e.target.value)}><option value="all">전체</option><option value="issues">경고·오류</option>{robot == null && <><option value="1">정찰로봇</option><option value="2">보급로봇</option><option value="0">임무·시스템</option></>}</select><button aria-label={`${title} 최신 로그 따라가기`} className={`log-nav log-latest ${following ? 'is-following' : ''}`} aria-pressed={following} title={following ? '새 로그를 자동으로 따라갑니다' : '과거 기록 확인 중 · 클릭하면 최신 로그로 이동'} onClick={showLatest}>{following ? '● 실시간' : '↑ 최신'}</button></div>
      </div>
      <ul ref={listRef} className="log-list compact-log" tabIndex={0} aria-label={`${title} 로그 · 최신순 · 스크롤하여 이전 기록 확인`} onScroll={() => { const atTop = (listRef.current?.scrollTop ?? 0) <= 8; followRef.current = atTop; setFollowing(atTop); rememberAnchor() }}>{filtered.length ? filtered.map((e) => <li key={e.id} data-log-id={e.id} className={`k-${e.kind}`}><time title="시뮬레이션 시각 · 미수신 시 PC 시각">{e.sim ?? e.wall}</time><span className="log-source">{e.robot === 0 ? '시스템' : e.robot === 1 ? '정찰' : '보급'}</span><i className="log-dot" /><span className="log-message">{e.text}</span></li>) : <li className="empty">해당 이벤트가 없습니다.</li>}</ul>
    </section>
  )
}

export function Overview({ store }: { store: AresStore }) {
  const connected = store.conn.status === 'connected'
  const online = connected ? Object.values(store.robots).filter((r) => r.online).length : 0
  const pending = store.candidates.filter((c) => c.status === 'PENDING').length
  return <section className="overview" aria-label="관제 요약">
    <div className="overview-item"><span className="overview-icon" aria-hidden="true">⌘</span><div><span className="overview-label">로봇 수신 상태</span><strong>{online}<small> / 2대</small></strong></div><span className={`overview-note ${online === 2 ? 'good' : ''}`}>{connected ? 'ODOM 기준' : 'ROS 미연결'}</span></div>
    <div className="overview-item"><span className="overview-icon" aria-hidden="true">◎</span><div><span className="overview-label">현재 임무</span><strong className="overview-state">{connected ? stateLabel(store.missionState) : '연결 대기'}</strong></div></div>
    <div className="overview-item"><span className="overview-icon warning" aria-hidden="true">⚑</span><div><span className="overview-label">후보 확인 대기</span><strong>{pending}<small>건</small></strong></div><span className="overview-note">{connected ? '실시간 후보' : '마지막 수신값'}</span></div>
    <div className="overview-item"><span className="overview-icon" aria-hidden="true">⌖</span><div><span className="overview-label">ROS 지도 수신</span><strong className="overview-state">{!connected ? '연결 대기' : store.map ? '수신됨' : '수신 대기'}</strong></div><span className="overview-note">{store.mapSource === 'slam' ? '/slam/map' : '/map'}</span></div>
  </section>
}
