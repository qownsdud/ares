import { useEffect, useMemo } from 'react'
import { MapCanvas } from './components/MapCanvas'
import { CandidateAlert, CandidatesPanel, EventLog, MissionPanel, RobotsPanel, TopBar, VictimsPanel } from './components/Panels'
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
        <MapCanvas store={store} onGoal={(g) => client.publishGoal(g)} />
        <aside className="side">
          <MissionPanel store={store} onCall={(k) => client.callTrigger(k)} />
          <RobotsPanel store={store} onCall={(k) => client.callTrigger(k)} />
          <CandidatesPanel store={store} onDecide={(id, d) => client.confirmVictim(id, d)} />
          {/* 예전 /victims (PoseArray) 입력이 들어올 때만 */}
          {store.victims.length > 0 && <VictimsPanel store={store} />}
        </aside>
        <EventLog store={store} />
      </main>
    </div>
  )
}
