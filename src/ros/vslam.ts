import {
  EMPTY_VSLAM_STATS,
  VslamNativeBridge,
  type SavedMapMeta,
  type VslamStartConfig,
  type VslamStats,
} from '../../modules/vslam'

import type { RobotEntry } from './fleetStore'
import type { Profile } from './profiles'

export type VslamNativeLike = {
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

export type VslamState = {
  running: boolean
  stats: VslamStats
  savedMaps: SavedMapMeta[]
  // bumped whenever the native engine reports a newly closed loop
  lastLoopClosedAt: number | null
}

export const INITIAL_VSLAM_STATE: VslamState = Object.freeze({
  running: false,
  stats: EMPTY_VSLAM_STATS,
  savedMaps: [],
  lastLoopClosedAt: null,
})

const POLL_MS = 250

export function buildVslamConfig(entry: RobotEntry, profile: Profile): VslamStartConfig {
  const { vslam, feeds } = profile
  return {
    robotId: entry.id,
    robotType: entry.type,
    wsUrl: `ws://${entry.host}:${entry.bridgePort}`,
    rgbTopic: feeds.rgb,
    depthTopic: feeds.depth,
    rgbInfoTopic: vslam.rgbInfoTopic,
    depthInfoTopic: vslam.depthInfoTopic,
    odomTopic: vslam.odomTopic,
    imuTopic: vslam.imuTopic,
    minDepthM: vslam.depthRangeM.min,
    maxDepthM: vslam.depthRangeM.max,
    camX: vslam.cameraMount.x,
    camY: vslam.cameraMount.y,
    camZ: vslam.cameraMount.z,
    camRoll: vslam.cameraMount.roll,
    camPitch: vslam.cameraMount.pitch,
    camYaw: vslam.cameraMount.yaw,
  }
}

export function formatVoxelCount(n: number): string {
  if (n >= 1000) return `${(n / 1000).toFixed(1)}k`
  return String(n)
}

export class VslamController {
  private readonly entry: RobotEntry
  private readonly profile: Profile
  private readonly native: VslamNativeLike
  private state: VslamState = INITIAL_VSLAM_STATE
  private listeners = new Set<() => void>()
  private pollTimer: ReturnType<typeof setInterval> | null = null
  private disposed = false

  constructor(entry: RobotEntry, profile: Profile, native: VslamNativeLike = VslamNativeBridge) {
    this.entry = entry
    this.profile = profile
    this.native = native
  }

  getState = () => this.state

  subscribe = (listener: () => void) => {
    this.listeners.add(listener)
    return () => {
      this.listeners.delete(listener)
    }
  }

  start() {
    if (this.disposed) return
    this.native.start(buildVslamConfig(this.entry, this.profile))
    const stats = this.native.getStats(this.entry.id)
    this.set({ running: true, stats })
    this.startPolling()
  }

  pause() {
    if (this.disposed) return
    this.stopPolling()
    this.native.pause(this.entry.id)
    const stats = this.native.getStats(this.entry.id)
    this.set({ running: false, stats })
  }

  reset() {
    if (this.disposed) return
    this.native.reset(this.entry.id)
    const stats = this.native.getStats(this.entry.id)
    this.set({ stats, lastLoopClosedAt: null })
  }

  async refreshMaps() {
    if (this.disposed) return
    const savedMaps = await this.native.listMaps()
    this.set({ savedMaps })
  }

  async saveMap(name: string) {
    const meta = await this.native.saveMap(this.entry.id, name, this.entry.type)
    const savedMaps = await this.native.listMaps()
    this.set({ savedMaps })
    return meta
  }

  async loadMap(mapId: string) {
    this.stopPolling()
    const ok = await this.native.loadMap(this.entry.id, mapId)
    if (ok) {
      const stats = this.native.getStats(this.entry.id)
      this.set({ running: false, stats })
    }
    return ok
  }

  async deleteMap(mapId: string) {
    await this.native.deleteMap(mapId)
    const savedMaps = await this.native.listMaps()
    this.set({ savedMaps })
  }

  exportPly(mapId: string | null, baseName: string) {
    return this.native.exportPly(this.entry.id, mapId, baseName)
  }

  dispose() {
    if (this.disposed) return
    this.stopPolling()
    this.native.stop(this.entry.id)
    this.disposed = true
    this.listeners.clear()
  }

  private startPolling() {
    this.stopPolling()
    this.pollTimer = setInterval(() => {
      if (this.disposed) return
      const next = this.native.getStats(this.entry.id)
      const prev = this.state.stats
      const loopClosed = next.loopJustClosed || next.loopCount > prev.loopCount
      if (
        next.status !== prev.status ||
        next.voxelCount !== prev.voxelCount ||
        next.keyframeCount !== prev.keyframeCount ||
        next.loopCount !== prev.loopCount ||
        Math.abs(next.fps - prev.fps) >= 0.2 ||
        Math.abs(next.x - prev.x) >= 0.01 ||
        Math.abs(next.y - prev.y) >= 0.01 ||
        Math.abs(next.yaw - prev.yaw) >= 0.02 ||
        loopClosed
      ) {
        this.set({
          stats: next,
          lastLoopClosedAt: loopClosed ? Date.now() : this.state.lastLoopClosedAt,
        })
      }
    }, POLL_MS)
  }

  private stopPolling() {
    if (this.pollTimer) clearInterval(this.pollTimer)
    this.pollTimer = null
  }

  private set(patch: Partial<VslamState>) {
    if (this.disposed) return
    this.state = { ...this.state, ...patch }
    for (const listener of this.listeners) listener()
  }
}
