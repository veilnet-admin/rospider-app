import { requireNativeView, requireOptionalNativeModule } from 'expo'
import type { ComponentType } from 'react'
import { Platform, type ViewProps } from 'react-native'

export type VslamTrackingStatus = 'idle' | 'tracking' | 'odom' | 'paused'

export type VslamStats = {
  status: VslamTrackingStatus
  fps: number
  voxelCount: number
  keyframeCount: number
  loopCount: number
  visualInliers: number
  icpInliers: number
  x: number
  y: number
  z: number
  yaw: number
}

export type VslamStartConfig = {
  robotId: string
  robotType: string
  wsUrl: string
  rgbTopic: string
  depthTopic: string
  rgbInfoTopic: string
  depthInfoTopic: string
  odomTopic: string
  imuTopic: string
  scanTopic: string
  minDepthM: number
  maxDepthM: number
  camX: number
  camY: number
  camZ: number
  camRoll: number
  camPitch: number
  camYaw: number
  minLidarM: number
  maxLidarM: number
  lidarX: number
  lidarY: number
  lidarZ: number
  lidarRoll: number
  lidarPitch: number
  lidarYaw: number
}

export type SavedMapMeta = {
  id: string
  name: string
  robotType: string
  voxelCount: number
  keyframeCount: number
  loopCount: number
  savedAt: number
}

export type VslamMapViewProps = ViewProps & {
  robotId: string
  follow: boolean
  showLidar?: boolean
  onFollowChange?: (event: { nativeEvent: { follow: boolean } }) => void
}

export const EMPTY_VSLAM_STATS: VslamStats = {
  status: 'idle',
  fps: 0,
  voxelCount: 0,
  keyframeCount: 0,
  loopCount: 0,
  visualInliers: 0,
  icpInliers: 0,
  x: 0,
  y: 0,
  z: 0,
  yaw: 0,
}

export type NativeVslamModule = {
  readonly available: boolean
  start(config: VslamStartConfig): void
  pause(robotId: string): void
  reset(robotId: string): void
  stop(robotId: string): void
  getStats(robotId: string): VslamStats
  listMaps(): Promise<SavedMapMeta[]>
  saveMap(robotId: string, name: string, robotType: string): Promise<SavedMapMeta>
  loadMap(robotId: string, mapId: string): Promise<boolean>
  deleteMap(mapId: string): Promise<void>
  exportPly(robotId: string, mapId: string | null, baseName: string): Promise<string>
}

type RawNativeVslam = Omit<NativeVslamModule, 'available'>

const nativeModule = Platform.OS === 'android' ? requireOptionalNativeModule<RawNativeVslam>('RospiderVslam') : null

export const vslamAvailable = nativeModule !== null

export const NativeVslamMapView: ComponentType<VslamMapViewProps> | null =
  nativeModule ? requireNativeView<VslamMapViewProps>('RospiderVslam') : null

export const VslamNativeBridge: NativeVslamModule = {
  available: vslamAvailable,
  start: (cfg) => nativeModule?.start(cfg),
  pause: (robotId) => nativeModule?.pause(robotId),
  reset: (robotId) => nativeModule?.reset(robotId),
  stop: (robotId) => nativeModule?.stop(robotId),
  getStats: (robotId) => nativeModule?.getStats(robotId) ?? EMPTY_VSLAM_STATS,
  listMaps: async () => (await nativeModule?.listMaps()) ?? [],
  saveMap: async (robotId, name, robotType) => {
    if (!nativeModule) throw new Error('VSLAM is only available on Android')
    return nativeModule.saveMap(robotId, name, robotType)
  },
  loadMap: async (robotId, mapId) => (await nativeModule?.loadMap(robotId, mapId)) ?? false,
  deleteMap: async (mapId) => {
    await nativeModule?.deleteMap(mapId)
  },
  exportPly: async (robotId, mapId, baseName) => {
    if (!nativeModule) throw new Error('VSLAM is only available on Android')
    return nativeModule.exportPly(robotId, mapId, baseName)
  },
}
