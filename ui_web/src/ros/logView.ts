import type { LogEntry, RobotId } from './store'

/** Keep system, scout and support streams separate; preserve newest-first order. */
export function selectLogEntries(entries: readonly LogEntry[], robot: 0 | RobotId | undefined, filter: string) {
  return entries.filter((entry) =>
    (robot == null || entry.robot === robot) &&
    (filter === 'all' || (filter === 'issues' ? entry.kind === 'error' || entry.kind === 'warn' : entry.robot === Number(filter))))
}
