import { useCallback, useEffect, useRef, useState } from 'react'
import { canvasToWorld, DEFAULT_MAP_INFO, fitView, zoomAt, type Point, type View } from '../map/mapGeometry'
import { renderMap } from '../map/mapRenderer'
import type { AresStore } from '../ros/store'

/** 지도 캔버스. 그리기는 requestAnimationFrame 에서 store 를 직접 읽는다. */
export function MapCanvas({ store }: { store: AresStore }) {
  const wrapRef = useRef<HTMLDivElement>(null)
  const canvasRef = useRef<HTMLCanvasElement>(null)
  const view = useRef<View>({ scale: 1, offsetX: 0, offsetY: 0 })
  const autoFit = useRef(true)
  const size = useRef({ w: 0, h: 0 })
  const drag = useRef<{ x: number; y: number } | null>(null)
  const lastMapSeq = useRef(0)
  const [cursor, setCursor] = useState<Point | null>(null)

  const info = () => store.map?.info ?? DEFAULT_MAP_INFO

  const fit = useCallback(() => {
    autoFit.current = true
    view.current = fitView(store.map?.info ?? DEFAULT_MAP_INFO, size.current.w, size.current.h, 52)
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
          if (lastMapSeq.current === 0) autoFit.current = true // 첫 지도는 전체 보기
          lastMapSeq.current = seq
          if (autoFit.current) fit()
        }
        const dpr = canvas.width / size.current.w
        ctx.setTransform(dpr, 0, 0, dpr, 0, 0)
        renderMap(ctx, { store, view: view.current, width: size.current.w, height: size.current.h, timeMs: t })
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
    <section className="panel map-panel">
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
            setCursor(canvasToWorld(p.x, p.y, info(), view.current))
          }}
          onPointerUp={() => {
            drag.current = null
          }}
          onPointerLeave={() => setCursor(null)}
          onDoubleClick={fit}
        />

        {!store.map && <div className="map-empty">지도 수신 대기 중 · 1 m 격자</div>}

        <div className="map-legend">
          <span><i className="sw sw-r1" />1호기</span>
          <span><i className="sw sw-r2" />2호기</span>
          <span><i className="sw sw-victim" />요구조자</span>
          <span><i className="sw sw-trail" />지나온 길</span>
          <span><i className="sw sw-plan" />계획 경로</span>
        </div>

        {cursor && (
          <div className="map-cursor">
            x {cursor.x.toFixed(2)}&nbsp;&nbsp;y {cursor.y.toFixed(2)}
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
