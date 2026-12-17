/**
 * 지도 칸에 보여 줄 지도.
 * mapper = 매퍼 지도 (/map, 로봇이 움직이며 LiDAR 로 채워 가는 지도)
 * slam = slam_toolbox 지도 (/slam/map)
 * official = 공식 병원 지도 (/hospital/map, 없으면 정적 이미지). 실시간 로봇 · 경로 · 후보를 그 위에 그린다
 */
export type MapSource = 'mapper' | 'slam' | 'official'

/**
 * 지도 고르기를 켤지. false (시연 기본) = 매퍼 지도 하나만 "지도" 로 보이고, 고르는 단추와 ?map= 은 쓰지 않는다.
 * true 로 바꾸면 [병원 지도 | 매퍼 지도 | SLAM 지도] 단추와 ?map=slam · ?map=official 이 그대로 돌아온다.
 */
export const MAP_SOURCE_SELECT: boolean = false

export const MAP_SOURCE_LABEL: Record<MapSource, string> = {
  mapper: MAP_SOURCE_SELECT ? '매퍼 지도' : '지도', slam: 'SLAM 지도', official: '병원 지도',
}

/** 고르기가 켜져 있을 때: ?map=slam · ?map=official (예전 ?view=official 도) 이면 그 지도로 시작, 아니면 매퍼 지도. 꺼져 있으면 늘 매퍼 지도 */
export function resolveMapSource(search: string, select: boolean = MAP_SOURCE_SELECT): MapSource {
  if (!select) return 'mapper'
  const q = new URLSearchParams(search)
  const v = q.get('map')
  if (v === 'slam' || v === 'official') return v
  return q.get('view') === 'official' ? 'official' : 'mapper'
}

/**
 * 공식 병원 지도 (NVIDIA Isaac Sim carter_hospital_navigation.yaml) 의 격자 정보.
 * /hospital/map 을 아직 못 받았을 때 public/hospital-map.png 를 이 좌표로 그린다 (Isaac 병원 씬 좌표와 같음).
 */
export const OFFICIAL_MAP_INFO = {
  originX: -49.625, originY: -4.675, originYaw: 0, resolution: 0.05, width: 1532, height: 836,
} as const
export const OFFICIAL_MAP_IMAGE = '/hospital-map.png'
