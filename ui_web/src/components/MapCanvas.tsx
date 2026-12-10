import { useCallback, useEffect, useRef } from 'react'
import { canvasToWorld, DEFAULT_MAP_INFO, fitView, zoomAt, type Point, type View } from '../map/mapGeometry'
import { renderMap } from '../map/mapRenderer'
import type { AresStore } from '../ros/store'
import { COLORS } from '../theme'

/** 지도 캔버스. 그리기는 requestAnimationFrame 에서 store 를 직접 읽는다. */
export function MapCanvas({ store }: { store: AresStore }) {
  const wrapRef = useRef<HTMLDivElement>(null)
  const canvasRef = useRef<HTMLCanvasElement>(null)
  const view = useRef<View>({ scale: 1, offsetX: 0, offsetY: 0 })
  const autoFit = useRef(true)
  const size = useRef({ w: 0, h: 0 })
  const cursor = useRef<Point | null>(null)
  const drag = useRef<{ x: number; y: number } | null>(null)
  const lastMapSeq = useRef(0)

  const info = () => store.map?.info ?? DEFAULT_MAP_INFO

  const fit = useCallback(() => {
    autoFit.current = true
    view.current = fitView(store.map?.info ?? DEFAULT_MAP_INFO, size.current.w, size.current.h, 44)
  }, [store])

  const zoom = (factor: number, cx = size.current.w / 2, cy = size.current.h / 2) => {
    autoFit.current = false
    view.current = zoomAt(view.current, factor, cx, cy)
  }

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
          // 첫 지도 또는 크기가 바뀐 지도는 전체 보기로 맞춘다
          if (lastMapSeq.current === 0) autoFit.current = true
          lastMapSeq.current = seq
          if (autoFit.current) fit()
        }
        const dpr = canvas.width / size.current.w
        ctx.setTransform(dpr, 0, 0, dpr, 0, 0)
        renderMap(ctx, {
          store, view: view.current, width: size.current.w, height: size.current.h,
          cursor: cursor.current, timeMs: t,
        })
      }
      raf = requestAnimationFrame(loop)
    }
    raf = requestAnimationFrame(loop)
    return () => cancelAnimationFrame(raf)
  }, [store, fit])

  // 휠 (passive: false 로 페이지 스크롤 막기)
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

  const local = (e: React.PointerEvent) => {
    const r = e.currentTarget.getBoundingClientRect()
    return { x: e.clientX - r.left, y: e.clientY - r.top }
  }

  return (
    <section className="card map-card">
      <div className="map-toolbar">
        <span className="card-title">작전 지도</span>
        <span className="legend">
          <i style={{ color: COLORS.robot1 }}>▲</i> 1호기
          <i style={{ color: COLORS.robot2 }}>▲</i> 2호기
          <i style={{ color: COLORS.victim }}>●</i> 요구조자
          <i style={{ color: COLORS.robot1 }}>━</i> 지나온 길
          <i style={{ color: COLORS.muted }}>┅</i> 계획 경로
        </span>
        <span className="spacer" />
        <button className="tool" title="축소" onClick={() => zoom(1 / 1.25)}>－</button>
        <button className="tool" title="확대" onClick={() => zoom(1.25)}>＋</button>
        <button className="tool" title="지도 전체가 보이도록 맞춤 (더블클릭도 동일)" onClick={fit}>전체 보기</button>
      </div>
      <div className="map-wrap" ref={wrapRef}>
        <canvas
          ref={canvasRef}
          onPointerDown={(e) => {
            if (e.button !== 0) return
            e.currentTarget.setPointerCapture(e.pointerId)
            drag.current = local(e)
          }}
          onPointerMove={(e) => {
            const p = local(e)
            if (drag.current) {
              autoFit.current = false
              view.current = {
                ...view.current,
                offsetX: view.current.offsetX + p.x - drag.current.x,
                offsetY: view.current.offsetY + p.y - drag.current.y,
              }
              drag.current = p
            }
            cursor.current = canvasToWorld(p.x, p.y, info(), view.current)
          }}
          onPointerUp={() => {
            drag.current = null
          }}
          onPointerLeave={() => {
            cursor.current = null
          }}
          onDoubleClick={fit}
        />
      </div>
      <div className="hint">휠 확대/축소 · 드래그 이동 · 더블클릭 전체 보기</div>
    </section>
  )
}
