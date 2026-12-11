import { useEffect, useMemo } from 'react'
import { MapCanvas } from './components/MapCanvas'
import { EventLog, MissionPanel, RobotsPanel, TopBar, VictimsPanel } from './components/Panels'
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
      <main className="main">
        <MapCanvas store={store} onGoal={(g, id) => client.publishGoal(g, id)} />
        <aside className="side">
          <MissionPanel store={store} onCall={(k) => client.callTrigger(k)} />
          <RobotsPanel store={store} />
          <VictimsPanel store={store} />
        </aside>
        <EventLog store={store} />
      </main>
    </div>
  )
}
