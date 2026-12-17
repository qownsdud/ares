import { useCallback, useEffect, useRef, useState } from 'react'
import { exploreStatusText } from '../config/exploreStatus'
import { MAP_SOURCE_LABEL, MAP_SOURCE_SELECT, OFFICIAL_MAP_IMAGE, OFFICIAL_MAP_INFO, type MapSource } from '../config/mapSource'
import { ROBOT_NAMES, robotStatusText } from '../config/robots'
import { GOAL_MIN_DRAG_PX, GOAL_WARNING_MS, TOPICS } from '../config/rosNames'
import {
  canvasToWorld, CELL_PROBLEM_TEXT, cellProblemAt, DEFAULT_MAP_INFO, fitView, goalFromDrag, zoomAt,
  type GoalPose, type Point, type View,
} from '../map/mapGeometry'
import { renderMap } from '../map/mapRenderer'
import { formatGoal } from '../ros/goalPose'
import type { AresStore } from '../ros/store'
import { canSetRobotGoal } from '../config/controlSafety'

interface Props {
  store: AresStore
  /** 목표 지정이 끝났을 때 (마우스를 뗐을 때) 호출. false 면 발행 안 함 (벽 등) → 지정 모드 유지 */
  onGoal: (goal: GoalPose) => boolean
  onMapSource: (source: MapSource) => void
}

/**
 * 지도 캔버스. 그리기는 requestAnimationFrame 에서 store 를 직접 읽는다.
 * 기본 모드: 왼쪽 드래그 = 지도 이동. "목표 지정" 모드 (버튼 또는 G 키): 클릭 = 목표 위치,
 * 누른 채 끌기 = 방향. 오른쪽·가운데 버튼 드래그는 어느 모드에서나 지도 이동. 휠 = 확대/축소.
 */
export function MapCanvas({ store, onGoal, onMapSource }: Props) {
  const wrapRef = useRef<HTMLDivElement>(null)
  const canvasRef = useRef<HTMLCanvasElement>(null)
  const view = useRef<View>({ scale: 1, offsetX: 0, offsetY: 0 })
  const autoFit = useRef(true)
  const size = useRef({ w: 0, h: 0 })
  const drag = useRef<Point | null>(null)
  /** 목표 지정 중: 누른 점과 미리보기 자세 */
  const goalStart = useRef<Point | null>(null)
  const draftGoal = useRef<GoalPose | null>(null)
  const lastMapSeq = useRef(0)
  const [cursor, setCursor] = useState<Point | null>(null)
  const [goalMode, setGoalMode] = useState(false)
  // 공식 병원: /hospital/map 을 받으면 그 지도, 못 받으면 정적 이미지를 공식 좌표로 그리고 실시간 로봇 · 경로 · 후보를 올린다
  const official = store.mapSource === 'official'
  const [officialError, setOfficialError] = useState(false)
  const [officialImage, setOfficialImage] = useState<HTMLImageElement | null>(null)
  const [, rerender] = useState(0)

  const info = () => store.map?.info ?? (official ? OFFICIAL_MAP_INFO : DEFAULT_MAP_INFO)
  const canGoal = canSetRobotGoal(store.conn.status, store.mapSource, store.map != null, official)

  useEffect(() => {
    const image = new Image()
    image.onload = () => setOfficialImage(image)
    image.onerror = () => setOfficialError(true)
    image.src = OFFICIAL_MAP_IMAGE
    return () => { image.onload = null; image.onerror = null }
  }, [])

  const fit = useCallback(() => {
    autoFit.current = true
    view.current = fitView(store.map?.info ?? (store.mapSource === 'official' ? OFFICIAL_MAP_INFO : DEFAULT_MAP_INFO),
      size.current.w, size.current.h, 6)
  }, [store])

  const zoom = (factor: number, cx = size.current.w / 2, cy = size.current.h / 2) => {
    autoFit.current = false
    view.current = zoomAt(view.current, factor, cx, cy)
  }

  const cancelGoal = useCallback(() => {
    goalStart.current = null
    draftGoal.current = null
    setGoalMode(false)
  }, [])

  useEffect(() => {
    cancelGoal()
    drag.current = null
    setCursor(null)
    autoFit.current = true
    fit()
  }, [official, store.mapSource, fit, cancelGoal])

  useEffect(() => { if (!canGoal) cancelGoal() }, [canGoal, cancelGoal])

  // 크기 변화 → 캔버스 해상도 (HiDPI) 맞춤
  useEffect(() => {
    const wrap = wrapRef.current
    const canvas = canvasRef.current
    if (!wrap || !canvas) return
    const ro = new ResizeObserver(() => {
      const w = wrap.clientWidth
      const h = wrap.clientHeight
      const dpr = window.devicePixelRatio || 1
      canvas.width = Math.max(1, Math.round(w * dpr))
      canvas.height = Math.max(1, Math.round(h * dpr))
      canvas.style.width = `${w}px`
      canvas.style.height = `${h}px`
      size.current = { w, h }
      if (autoFit.current) fit()
    })
    ro.observe(wrap)
    return () => ro.disconnect()
  }, [fit])

  // 그리기 루프 (평시 15 FPS 상한, 드래그/줌/목표 지정 시에는 즉시 반응)
  const interactionAt = useRef(0)
  const touchInteract = () => { interactionAt.current = performance.now() }
  useEffect(() => {
    let raf = 0
    let lastDraw = 0
    const loop = (t: number) => {
      const interval = t - interactionAt.current < 300 ? 16 : 66
      if (t - lastDraw >= interval) {
        lastDraw = t
        const canvas = canvasRef.current
        const ctx = canvas?.getContext('2d')
        if (canvas && ctx && size.current.w > 0) {
          const seq = store.map?.seq ?? 0
          if (seq !== lastMapSeq.current) {
            if (lastMapSeq.current === 0) autoFit.current = true // 첫 지도는 전체 보기
            lastMapSeq.current = seq
            if (autoFit.current) fit()
          }
          const dpr = canvas.width / size.current.w
          ctx.setTransform(dpr, 0, 0, dpr, 0, 0)
          renderMap(ctx, {
            store, view: view.current, width: size.current.w, height: size.current.h, timeMs: t,
            draftGoal: draftGoal.current,
            fallback: store.mapSource === 'official' && officialImage ? { image: officialImage, info: OFFICIAL_MAP_INFO } : null,
          })
        }
      }
      raf = requestAnimationFrame(loop)
    }
    raf = requestAnimationFrame(loop)
    return () => cancelAnimationFrame(raf)
  }, [store, fit, officialImage])

  // 휠 (passive: false 로 페이지 스크롤 막기). 목표 지정 모드에서도 확대/축소는 된다.
  useEffect(() => {
    const canvas = canvasRef.current
    if (!canvas) return
    const onWheel = (e: WheelEvent) => {
      e.preventDefault()
      touchInteract()
      const r = canvas.getBoundingClientRect()
      zoom(Math.pow(1.0015, -e.deltaY), e.clientX - r.left, e.clientY - r.top)
    }
    canvas.addEventListener('wheel', onWheel, { passive: false })
    return () => canvas.removeEventListener('wheel', onWheel)
  }, [])

  // Esc = 목표 지정 취소, G = 목표 지정 켜기/끄기 (입력창에 쓰는 중이면 무시)
  useEffect(() => {
    const onKey = (e: KeyboardEvent) => {
      const el = e.target as HTMLElement | null
      if (el && (el.tagName === 'INPUT' || el.tagName === 'TEXTAREA' || el.tagName === 'SELECT' || el.isContentEditable)) return
      if (e.key === 'Escape' && goalMode) cancelGoal()
      else if ((e.key === 'g' || e.key === 'G') && !e.ctrlKey && !e.metaKey && !e.altKey) {
        if (goalMode) cancelGoal()
        else if (canGoal) setGoalMode(true)
      }
    }
    window.addEventListener('keydown', onKey)
    return () => window.removeEventListener('keydown', onKey)
  }, [goalMode, canGoal, cancelGoal])

  // 경고는 GOAL_WARNING_MS 뒤에 사라진다 (그동안 다른 데이터가 없어도 다시 그리게)
  const warning = store.goalWarning
  const warningOn = warning != null && performance.now() - warning.atMs < GOAL_WARNING_MS
  useEffect(() => {
    if (!warning) return
    const id = window.setTimeout(() => rerender((n) => n + 1),
      Math.max(0, GOAL_WARNING_MS - (performance.now() - warning.atMs)) + 50)
    return () => window.clearTimeout(id)
  }, [warning])

  const cursorProblem = cursor && store.map ? cellProblemAt(cursor.x, cursor.y, store.map.info, store.map.data) : null

  const local = (e: React.PointerEvent) => {
    const r = e.currentTarget.getBoundingClientRect()
    return { x: e.clientX - r.left, y: e.clientY - r.top }
  }

  return (
    <section className="panel map-panel">
      <div className="map-heading"><h2><span className="section-index">02</span>지도 관제</h2>{store.exploreStatus && (() => { const t = exploreStatusText(store.exploreStatus); return <span className={`explore-status ${t.tone}`} role="status">{t.text}</span> })()}{MAP_SOURCE_SELECT && <div className="map-source-tabs" role="group" aria-label="지도 선택">{(['official', 'mapper', 'slam'] as const).map((id) => <button key={id} aria-pressed={store.mapSource === id} title={id === 'slam' ? '/slam/map · 조회 전용' : id === 'official' ? `${TOPICS.hospitalMap.name} · 공식 병원 지도 위 실시간 로봇 · 경로 · 후보` : '/map · 로봇이 움직이며 채워 가는 매퍼 지도'} onClick={() => onMapSource(id)}>{MAP_SOURCE_LABEL[id]}</button>)}</div>}<button className={`btn goal-toggle ${goalMode ? 'selected' : ''}`} disabled={!canGoal} aria-pressed={goalMode} title={canGoal ? '실제 정찰로봇 목표 발행 · G 키' : '목표 지정은 ROS 연결 및 매퍼 지도 수신 후에만 가능합니다'} onClick={() => goalMode ? cancelGoal() : setGoalMode(true)}>{goalMode ? '지정 취소' : '목표 지정'}</button></div>
      <div className={`map-wrap ${goalMode ? 'goal-mode' : ''}`} ref={wrapRef}>
        <canvas
          aria-label={`${MAP_SOURCE_LABEL[store.mapSource]} · 드래그 이동, 휠 확대 축소`}
          ref={canvasRef}
          onContextMenu={(e) => e.preventDefault()}
          onPointerDown={(e) => {
            if (e.button !== 0 && e.button !== 1 && e.button !== 2) return
            touchInteract()
            e.currentTarget.setPointerCapture(e.pointerId)
            const p = local(e)
            if (e.button !== 0) {
              e.preventDefault() // 가운데 버튼 자동 스크롤 막기
              drag.current = p
            } else if (goalMode && canGoal) {
              goalStart.current = p
              draftGoal.current = goalFromDrag(p, p, info(), view.current, GOAL_MIN_DRAG_PX)
            } else {
              drag.current = p
            }
          }}
          onPointerMove={(e) => {
            const p = local(e)
            if (goalStart.current) {
              touchInteract()
              draftGoal.current = goalFromDrag(goalStart.current, p, info(), view.current, GOAL_MIN_DRAG_PX)
            } else if (drag.current) {
              touchInteract()
              autoFit.current = false
              view.current = {
                ...view.current,
                offsetX: view.current.offsetX + p.x - drag.current.x,
                offsetY: view.current.offsetY + p.y - drag.current.y,
              }
              drag.current = p
            }
            setCursor(canvasToWorld(p.x, p.y, info(), view.current))
          }}
          onPointerUp={(e) => {
            drag.current = null
            if (goalStart.current) {
              const goal = goalFromDrag(goalStart.current, local(e), info(), view.current, GOAL_MIN_DRAG_PX)
              goalStart.current = null
              draftGoal.current = null
              // 발행하면 모드 종료 (실수로 여러 번 보내지 않게). 벽 등으로 거부되면 다시 고를 수 있게 유지
               if (canGoal && onGoal(goal)) cancelGoal()
            }
          }}
          onPointerCancel={() => {
            drag.current = null
            goalStart.current = null
            draftGoal.current = null
          }}
          onPointerLeave={() => setCursor(null)}
          onDoubleClick={() => {
            if (!goalMode) fit()
          }}
        />

        {official && !store.map && !officialImage && <div className="map-empty" role="status">{officialError ? '공식 지도 로드 실패 · 새로고침해 주세요' : '공식 병원 지도 불러오는 중'}</div>}
        {!official && !store.map && <div className="map-empty" role="status"><strong>{store.conn.status !== 'connected' ? 'ROS 연결 대기' : '지도 수신 대기'}</strong><span>{store.mapSource === 'slam' ? '/slam/map · SLAM 발행 노드를 확인하세요' : '/map · 매퍼 또는 map_server를 확인하세요'}</span></div>}
        {!official && store.conn.status !== 'connected' && store.map && <div className="map-offline" role="status">ROS 연결 끊김 · 마지막 수신 지도 · 제어 불가</div>}
        {warningOn && <div className="map-warning" role="alert">{warning.text}</div>}

        <div className="map-status-stack">
          {([1, 2] as const).map((id) => {
            const plan = id === 1 ? store.planStatus : store.planStatus2
            const topic = id === 1 ? TOPICS.robot1PlanStatus.name : TOPICS.robot2PlanStatus.name
            const st = robotStatusText(id, store.robotTask[id], store.robots[id].online, plan)
            return (
              <div key={id} className={`map-status tone-${st.tone}`} role="status"
                title={`${topic}: ${plan ?? '(아직 없음)'}`}>
                <i className={`state-dot r${id}`} />
                <span className="map-status-label">{ROBOT_NAMES[id]}</span>
                <b>{st.text}</b>
                {plan && <span className="code">{plan}</span>}
              </div>
            )
          })}
        </div>

        {goalMode ? (
          <div className="map-hint" role="status">
            <b>목표 지정</b> 지도를 클릭하세요 · 누른 채 끌면 방향 · 벽·미지 영역은 불가 · <kbd>Esc</kbd> 취소
          </div>
        ) : (
          <div className="map-legend">
            {official && <span className="legend-note">{store.map ? '공식 병원 지도' : '공식 병원 (정적 이미지)'} · 실시간</span>}
            {store.mapSource === 'mapper' && <span className="legend-note">매핑 중 · 회색은 아직 못 본 곳</span>}
            <span><i className="sw sw-r1" />정찰로봇</span>
            <span><i className="sw sw-r2" />보급로봇</span>
            <span><i className="sw sw-cand" />후보(판단 대기)</span>{store.exploreStatus?.reason === 'gave_up' && <span><i className="sw sw-gaveup" />탐색 포기한 곳</span>}
            <span><i className="sw sw-victim" />요구조자</span>
            <span><i className="sw sw-goal" />목표</span>
            <span><i className="sw sw-trail" />지나온 길</span>
            <span><i className="sw sw-plan" />계획 경로</span>
          </div>
        )}

        {cursor && (
          <div className="map-cursor">
            x {cursor.x.toFixed(2)}&nbsp;&nbsp;y {cursor.y.toFixed(2)}
            {cursorProblem && <span className="cell-bad">&nbsp;&nbsp;{CELL_PROBLEM_TEXT[cursorProblem]}</span>}
            {draftGoal.current && goalStart.current && <>&nbsp;&nbsp;→ 목표 {formatGoal(draftGoal.current)}</>}
          </div>
        )}

        <div className="map-controls" role="group" aria-label="지도 보기">
          <button title="확대" onClick={() => zoom(1.25)}>+</button>
          <button title="축소" onClick={() => zoom(1 / 1.25)}>−</button>
          <button className="fit" title="전체 보기 (더블클릭도 동일)" onClick={fit}>전체 보기</button>
        </div>
      </div>
    </section>
  )
}
