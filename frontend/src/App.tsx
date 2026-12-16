import { ThermalPair } from './components/ThermalPair'
import { useEffect, useMemo } from 'react'
import { MapCanvas } from './components/MapCanvas'
import { CandidateAlert, CandidatesPanel, EventLog, MissionPanel, RobotsPanel, TopBar, VictimsPanel, Overview } from './components/Panels'
import { resolveWsUrl, WS_STORAGE_KEY } from './config/wsUrl'
import { RosClient } from './ros/rosClient'
import { AresStore, useStore } from './ros/store'

export default function App() {
  const store = useMemo(() => new AresStore(), [])
  const client = useMemo(() => new RosClient(store), [store])
  useStore(store)

  useEffect(() => {
    client.connect(resolveWsUrl(window.location.search, localStorage.getItem(WS_STORAGE_KEY)))
    return () => client.dispose()
  }, [client])

  const reconnect = (url: string) => {
    localStorage.setItem(WS_STORAGE_KEY, url)
    const u = new URL(window.location.href)
    u.searchParams.set('ws', url)
    window.history.replaceState(null, '', u)
    client.connect(url)
  }

  return (
    <div className="app">
      <TopBar store={store} onConnect={reconnect} />
      <CandidateAlert store={store} onDecide={(id, d) => client.confirmVictim(id, d)} />
      <main className="main">
        <Overview store={store} />
        <aside className="mission-column" aria-label="임무 제어">
          <MissionPanel store={store} onCall={(k) => client.callTrigger(k)} />
          <EventLog store={store} robot={0} title="관제" />
          <p className="control-notice">실제 로봇 관제 · 출동/정지 버튼은 ROS 명령을 전송합니다.</p>
        </aside>
        <div className="map-column">
          <MapCanvas store={store} onGoal={(g) => client.publishGoal(g)}
            onMapSource={(m) => client.setMapSource(m)} />
          {store.thermalPair && <ThermalPair frame={store.thermalPair} />}
          <div className="robot-log-grid" aria-label="로봇별 로그">
            <EventLog store={store} robot={1} title="정찰로봇" />
            <EventLog store={store} robot={2} title="지원로봇" />
          </div>
        </div>
        <aside className="side">
          <RobotsPanel store={store} onCall={(k) => client.callTrigger(k)} />
          <CandidatesPanel store={store} onDecide={(id, d) => client.confirmVictim(id, d)} />
          {/* 예전 /victims (PoseArray) 입력이 들어올 때만 */}
          {store.victims.length > 0 && <VictimsPanel store={store} />}
        </aside>
      </main>
    </div>
  )
}
