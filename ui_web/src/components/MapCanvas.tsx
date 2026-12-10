import { useCallback, useEffect, useRef, useState } from 'react'
import { GOAL_MIN_DRAG_PX, TOPICS } from '../config/rosNames'
import {
  canvasToWorld, DEFAULT_MAP_INFO, fitView, goalFromDrag, zoomAt, type GoalPose, type Point, type View,
} from '../map/mapGeometry'
import { renderMap } from '../map/mapRenderer'
import { formatGoal } from '../ros/goalPose'
import type { AresStore } from '../ros/store'

interface Props {
  store: AresStore
  /** 목표 지정이 끝났을 때 (마우스를 뗐을 때) 호출 */
  onGoal: (goal: GoalPose) => void
}

/**
 * 지도 캔버스. 그리기는 requestAnimationFrame 에서 store 를 직접 읽는다.
 * 기본 모드: 드래그 = 지도 이동. "목표 지정" 모드: 클릭 = 목표 위치, 누른 채 끌기 = 방향.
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
          draftGoal: draftGoal.current,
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

  // Esc 로 목표 지정 취소
  useEffect(() => {
    if (!goalMode) return
    const onKey = (e: KeyboardEvent) => {
      if (e.key === 'Escape') cancelGoal()
    }
    window.addEventListener('keydown', onKey)
    return () => window.removeEventListener('keydown', onKey)
  }, [goalMode, cancelGoal])

  const local = (e: React.PointerEvent) => {
    const r = e.currentTarget.getBoundingClientRect()
    return { x: e.clientX - r.left, y: e.clientY - r.top }
  }

  return (
    <section className="panel map-panel">
      <div className={`map-wrap ${goalMode ? 'goal-mode' : ''}`} ref={wrapRef}>
        <canvas
          ref={canvasRef}
          onPointerDown={(e) => {
            if (e.button !== 0) return
            e.currentTarget.setPointerCapture(e.pointerId)
            const p = local(e)
            if (goalMode) {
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
              cancelGoal() // 한 번 지정하면 모드 종료 (실수로 여러 번 보내지 않게)
              onGoal(goal)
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

        {goalMode ? (
          <div className="map-hint" role="status">
            <b>목표 지정</b> 지도를 클릭하세요 · 누른 채 끌면 방향 · <kbd>Esc</kbd> 취소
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
            {draftGoal.current && goalStart.current && <>&nbsp;&nbsp;→ 목표 {formatGoal(draftGoal.current)}</>}
          </div>
        )}

        <div className="map-controls" role="group" aria-label="지도 보기">
          <button className={`goal ${goalMode ? 'on' : ''}`} aria-pressed={goalMode}
            title={`1호기 목표 지정 (${TOPICS.robot1Goal.name})`}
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
