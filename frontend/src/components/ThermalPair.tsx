import { useEffect, useRef, useState } from 'react'

export function ThermalPair({ frame }: { frame: { src: string; received: number } }) {
  const dialog = useRef<HTMLDialogElement>(null)
  const [collapsed, setCollapsed] = useState(false)
  const [dialogOpen, setDialogOpen] = useState(false)
  const [stale, setStale] = useState(false)
  useEffect(() => {
    setStale(false)
    const id = window.setTimeout(() => setStale(true), 3500)
    return () => window.clearTimeout(id)
  }, [frame])
  const openDialog = () => {
    setDialogOpen(true)
    dialog.current?.showModal()
  }
  const closeDialog = () => {
    dialog.current?.close()
    setDialogOpen(false)
  }
  const pair = stale ? <p role="status">영상 수신 대기 중</p> :
    <img src={frame.src} alt="왼쪽 정찰로봇 전방 RGB, 오른쪽 사람과 화염의 합성 열화상" />
  return <section className={'thermal-panel panel' + (collapsed ? ' collapsed' : '')}>
    <header>
      <strong>정찰로봇 · RGB / 합성 열화상</strong>
      <button onClick={() => setCollapsed(!collapsed)}>{collapsed ? '펼치기' : '접기'}</button>
      <button onClick={openDialog}>확대</button>
    </header>
    {!collapsed && pair}
    <dialog ref={dialog} aria-label="정찰로봇 실시간 영상" onClose={() => setDialogOpen(false)}>
      <header><strong>정찰로봇 · RGB / 합성 열화상</strong>
        <button onClick={closeDialog}>닫기</button></header>
      {dialogOpen && pair}
      <p>합성 온도 · 사람 29.9–34°C · 배경 40°C · 화염 주변 2m 이내 최대 140°C · 화염 180–1,000°C</p>
    </dialog>
  </section>
}
