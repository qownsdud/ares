const pad = (n: number) => String(n).padStart(2, '0')

export function clockText(d: Date): string {
  return `${pad(d.getHours())}:${pad(d.getMinutes())}:${pad(d.getSeconds())}`
}

/**
 * ROS 시각 [s] 표시. use_sim_time 이면 시뮬레이션 시작 후 경과 초가 오고,
 * 아니면 epoch 초가 온다 → 1e8 초(약 3년) 기준으로 구분한다.
 */
export function formatStamp(sec: number): string {
  if (sec > 1e8) return clockText(new Date(sec * 1000))
  return `${sec.toFixed(1)} s`
}

export function stampToSec(stamp: { sec: number; nanosec: number } | undefined): number | null {
  if (!stamp) return null
  return stamp.sec + stamp.nanosec * 1e-9
}
