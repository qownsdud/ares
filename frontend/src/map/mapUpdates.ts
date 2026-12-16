/** Geometry alone cannot identify a live mapper update: newly explored cells change in place. */
export function sameOccupancyData(previous: ArrayLike<number>, next: ArrayLike<number>): boolean {
  if (previous.length !== next.length) return false
  for (let i = 0; i < next.length; i++) {
    // rosbridge may decode int8 as either signed values or unsigned bytes.
    if ((previous[i] & 0xff) !== (next[i] & 0xff)) return false
  }
  return true
}
