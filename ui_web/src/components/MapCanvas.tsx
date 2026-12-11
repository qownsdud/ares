import { useCallback, useEffect, useRef, useState } from 'react'
import { planStatusView } from '../config/planStatus'
import { GOAL_MIN_DRAG_PX, GOAL_TOPICS, GOAL_WARNING_MS, PLAN_STATUS_TOPICS } from '../config/rosNames'
import {
  canvasToWorld, CELL_PROBLEM_TEXT, cellProblemAt, DEFAULT_MAP_INFO, fitView, goalFromDrag, zoomAt,
  type GoalPose, type Point, type View,
} from '../map/mapGeometry'
import { renderMap } from '../map/mapRenderer'
import { formatGoal } from '../ros/goalPose'
import { ROBOT_IDS, type AresStore, type RobotId } from '../ros/store'

interface Props {
  store: AresStore
  /** 목표 지정이 끝났을 때 (마우스를 뗐을 때) 호출. false 면 발행 안 함 (벽 등) → 지정 모드 유지 */
  onGoal: (goal: GoalPose, robot: RobotId) => boolean
}

/**
 * 지도 캔버스. 그리기는 requestAnimationFrame 에서 store 를 직접 읽는다.
 * 기본 모드: 왼쪽 드래그 = 지도 이동. "목표 지정" 모드 (버튼 또는 G 키): 클릭 = 목표 위치,
 * 누른 채 끌기 = 방향. 오른쪽·가운데 버튼 드래그는 어느 모드에서나 지도 이동. 휠 = 확대/축소.
 * 목표를 받을 로봇은 "1호기 / 2호기" 버튼 또는 1 · 2 키로 고른다 (/robot1/goal_pose, /robot2/goal_pose).
 */
export function MapCanvas({ store, onGoal }: Props) {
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
  const [goalRobot, setGoalRobot] = useState<RobotId>(1)
  const goalRobotRef = useRef<RobotId>(1)
  goalRobotRef.current = goalRobot
  const [, rerender] = useState(0)

  const info = () => store.map?.info ?? DEFAULT_MAP_INFO

  const fit = useCallback(() => {
    autoFit.current = true
    view.current = fitView(store.map?.info ?? DEFAULT_MAP_INFO, size.current.w, size.current.h, 52)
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

  // 그리기 루프
  useEffect(() => {
    let raf = 0
    const loop = (t: number) => {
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
          draftGoal: draftGoal.current, draftRobot: goalRobotRef.current,
        })
      }
      raf = requestAnimationFrame(loop)
    }
    raf = requestAnimationFrame(loop)
    return () => cancelAnimationFrame(raf)
  }, [store, fit])

  // 휠 (passive: false 로 페이지 스크롤 막기). 목표 지정 모드에서도 확대/축소는 된다.
  useEffect(() => {
    const canvas = canvasRef.current
    if (!canvas) return
    const onWheel = (e: WheelEvent) => {
      e.preventDefault()
      const r = canvas.getBoundingClientRect()
      zoom(Math.pow(1.0015, -e.deltaY), e.clientX - r.left, e.clientY - r.top)
    }
    canvas.addEventListener('wheel', onWheel, { passive: false })
    return () => canvas.removeEventListener('wheel', onWheel)
  }, [])

  // Esc = 목표 지정 취소, G = 목표 지정 켜기/끄기, 1 · 2 = 목표 받을 로봇 (입력창에 쓰는 중이면 무시)
  useEffect(() => {
    const onKey = (e: KeyboardEvent) => {
      const el = e.target as HTMLElement | null
      if (el && (el.tagName === 'INPUT' || el.tagName === 'TEXTAREA' || el.isContentEditable)) return
      if (e.ctrlKey || e.metaKey || e.altKey) return
      if (e.key === 'Escape' && goalMode) cancelGoal()
      else if (e.key === '1' || e.key === '2') setGoalRobot(Number(e.key) as RobotId)
      else if (e.key === 'g' || e.key === 'G') {
        if (goalMode) cancelGoal()
        else setGoalMode(true)
      }
    }
    window.addEventListener('keydown', onKey)
    return () => window.removeEventListener('keydown', onKey)
  }, [goalMode, cancelGoal])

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
      <div className={`map-wrap ${goalMode ? 'goal-mode' : ''}`} ref={wrapRef}>
        <canvas
          ref={canvasRef}
          onContextMenu={(e) => e.preventDefault()}
          onPointerDown={(e) => {
            if (e.button !== 0 && e.button !== 1 && e.button !== 2) return
            e.currentTarget.setPointerCapture(e.pointerId)
            const p = local(e)
            if (e.button !== 0) {
              e.preventDefault() // 가운데 버튼 자동 스크롤 막기
              drag.current = p
            } else if (goalMode) {
              goalStart.current = p
              draftGoal.current = goalFromDrag(p, p, info(), view.current, GOAL_MIN_DRAG_PX)
            } else {
              drag.current = p
            }
          }}
          onPointerMove={(e) => {
            const p = local(e)
            if (goalStart.current) {
              draftGoal.current = goalFromDrag(goalStart.current, p, info(), view.current, GOAL_MIN_DRAG_PX)
            } else if (drag.current) {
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
              if (onGoal(goal, goalRobot)) cancelGoal()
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

        {!store.map && <div className="map-empty">지도 수신 대기 중 · 1 m 격자</div>}
        {warningOn && <div className="map-warning" role="alert">{warning.text}</div>}

        <div className="map-status-stack">
          {ROBOT_IDS.map((id) => {
            const code = store.planStatuses[id]
            const status = planStatusView(code)
            return (
              <div key={id} className={`map-status r${id} tone-${status.tone}`} role="status"
                title={`${PLAN_STATUS_TOPICS[id].name}: ${code ?? '(아직 없음)'}`}>
                <i className="state-dot" />
                <span className="map-status-label">{id}호기</span>
                <b>{status.label}</b>
                {code && <span className="code">{code}</span>}
              </div>
            )
          })}
        </div>

        {goalMode ? (
          <div className="map-hint" role="status">
            <b className={`r${goalRobot}`}>{goalRobot}호기 목표 지정</b> 지도를 클릭하세요 · 누른 채 끌면 방향 ·
            벽·미지 영역은 불가 · <kbd>1</kbd> <kbd>2</kbd> 로봇 바꾸기 · <kbd>Esc</kbd> 취소
          </div>
        ) : (
          <div className="map-legend">
            <span><i className="sw sw-r1" />1호기</span>
            <span><i className="sw sw-r2" />2호기</span>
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
          {ROBOT_IDS.map((id) => (
            <button key={id} className={`robot-pick r${id} ${goalRobot === id ? 'on' : ''}`}
              aria-pressed={goalRobot === id} title={`목표 받을 로봇: ${id}호기 (${GOAL_TOPICS[id].name}) · 단축키 ${id}`}
              onClick={() => setGoalRobot(id)}>
              {id}호기
            </button>
          ))}
          <button className={`goal r${goalRobot} ${goalMode ? 'on' : ''}`} aria-pressed={goalMode}
            title={`${goalRobot}호기 목표 지정 (${GOAL_TOPICS[goalRobot].name}) · 단축키 G`}
            onClick={() => (goalMode ? cancelGoal() : setGoalMode(true))}>
            {goalMode ? '지정 취소' : '목표 지정'}
          </button>
          <span className="sep" />
          <button title="확대" onClick={() => zoom(1.25)}>+</button>
          <button title="축소" onClick={() => zoom(1 / 1.25)}>−</button>
          <button className="fit" title="전체 보기 (더블클릭도 동일)" onClick={fit}>전체 보기</button>
        </div>
      </div>
    </section>
  )
}
