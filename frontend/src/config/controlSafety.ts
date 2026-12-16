import type { MapSource } from './mapSource'
import type { ConnStatus } from '../ros/store'

/** UI guard only; ROS client/server validation remains the final authority. */
export function canSendControl(status: ConnStatus, pending = false): boolean {
  return status === 'connected' && !pending
}

/** Only the navigation mapper is authoritative for a real robot goal. */
export function canSetRobotGoal(status: ConnStatus, source: MapSource, hasMap: boolean, official: boolean): boolean {
  return canSendControl(status) && source === 'mapper' && hasMap && !official
}

export function pageItems<T>(items: readonly T[], requestedPage: number, size: number) {
  const pageSize = Math.max(1, Math.floor(size))
  const pages = Math.max(1, Math.ceil(items.length / pageSize))
  const page = Math.min(Math.max(0, requestedPage), pages - 1)
  return { items: items.slice(page * pageSize, (page + 1) * pageSize), page, pages }
}
