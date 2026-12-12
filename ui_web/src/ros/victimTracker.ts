import type { Point } from '../map/mapGeometry'

export interface Victim {
  id: number
  x: number
  y: number
  foundAt: string
}

/**
 * /victims (PoseArray) 로 들어오는 위치에 번호를 붙인다.
 * PoseArray 에는 ID 가 없으므로, 이미 아는 요구조자와 matchDist 이내면
 * 같은 사람으로 보고 위치만 갱신한다. 그 외에는 새 번호를 붙인다.
 */
export class VictimTracker {
  readonly victims: Victim[] = []
  private readonly matchDist: number

  constructor(matchDist: number) {
    this.matchDist = matchDist
  }

  /** 목록을 비운다 (임무 초기화). 번호는 1부터 다시 붙는다. */
  clear(): void {
    this.victims.length = 0
  }

  /** 새로 발견된 요구조자 목록을 돌려준다. */
  update(positions: Point[], foundAt: string): Victim[] {
    const added: Victim[] = []
    const used = new Set<number>()
    for (const p of positions) {
      let best: Victim | null = null
      let bestD = this.matchDist
      for (const v of this.victims) {
        if (used.has(v.id)) continue
        const d = Math.hypot(v.x - p.x, v.y - p.y)
        if (d <= bestD) {
          best = v
          bestD = d
        }
      }
      if (best === null) {
        best = { id: this.victims.length + 1, x: p.x, y: p.y, foundAt }
        this.victims.push(best)
        added.push(best)
      } else {
        best.x = p.x
        best.y = p.y
      }
      used.add(best.id)
    }
    return added
  }
}
