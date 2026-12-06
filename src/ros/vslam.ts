import {
  EMPTY_VSLAM_STATS,
  VslamNativeBridge,
  type NativeVslamModule,
  type SavedMapMeta,
  type VslamStartConfig,
  type VslamStats,
} from '../../modules/vslam'

import type { RobotEntry } from './fleetStore'
import type { Profile } from './profiles'

export type VslamNativeLike = NativeVslamModule

export type VslamState = {
  available: boolean
  running: boolean
  busy: boolean
  stats: VslamStats
  savedMaps: SavedMapMeta[]
  // bumped strictly when loopCount increments
  lastLoopClosedAt: number | null
}

export const INITIAL_VSLAM_STATE: VslamState = Object.freeze({
  available: false,
  running: false,
  busy: false,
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
    scanTopic: profile.scanTopic,
    minDepthM: vslam.depthRangeM.min,
    maxDepthM: vslam.depthRangeM.max,
    camX: vslam.cameraMount.x,
    camY: vslam.cameraMount.y,
    camZ: vslam.cameraMount.z,
    camRoll: vslam.cameraMount.roll,
    camPitch: vslam.cameraMount.pitch,
    camYaw: vslam.cameraMount.yaw,
    minLidarM: vslam.lidarRangeM.min,
    maxLidarM: vslam.lidarRangeM.max,
    lidarX: vslam.lidarMount.x,
    lidarY: vslam.lidarMount.y,
    lidarZ: vslam.lidarMount.z,
    lidarRoll: vslam.lidarMount.roll,
    lidarPitch: vslam.lidarMount.pitch,
    lidarYaw: vslam.lidarMount.yaw,
  }
}

export function formatVoxelCount(n: number): string {
  if (n >= 999_950) return `${(n / 1_000_000).toFixed(1)}M`
  if (n >= 1000) return `${(n / 1000).toFixed(1)}k`
  return String(n)
}

export class VslamController {
  private readonly entry: RobotEntry
  private readonly profile: Profile
  private readonly native: VslamNativeLike
  private state: VslamState
  private listeners = new Set<() => void>()
  private pollTimer: ReturnType<typeof setInterval> | null = null
  private loopToastTimer: ReturnType<typeof setTimeout> | null = null
  private busyCount = 0
  private disposed = false

  constructor(entry: RobotEntry, profile: Profile, native: VslamNativeLike = VslamNativeBridge) {
    this.entry = entry
    this.profile = profile
    this.native = native
    this.state = { ...INITIAL_VSLAM_STATE, available: native.available }
  }

  getState = () => this.state

  subscribe = (listener: () => void) => {
    this.listeners.add(listener)
    return () => {
      this.listeners.delete(listener)
    }
  }

  start() {
    if (this.disposed || !this.native.available || this.busyCount > 0) return
    this.native.start(buildVslamConfig(this.entry, this.profile))
    const stats = this.native.getStats(this.entry.id)
    this.set({ running: true, stats })
    this.startPolling()
  }

  pause() {
    if (this.disposed) return
    if (!this.state.running && !this.pollTimer) return
    this.stopPolling()
    this.native.pause(this.entry.id)
    const stats = this.native.getStats(this.entry.id)
    this.set({ running: false, stats })
  }

  reset() {
    if (this.disposed || !this.native.available || this.busyCount > 0) return
    this.clearLoopToastTimer()
    this.native.reset(this.entry.id)
    const stats = this.native.getStats(this.entry.id)
    this.set({ stats, lastLoopClosedAt: null })
  }

  async refreshMaps() {
    if (this.disposed || !this.native.available) return
    const savedMaps = await this.native.listMaps()
    if (this.disposed) return
    this.set({ savedMaps })
  }

  async saveMap(name: string) {
    if (this.disposed) throw new Error('Robot session closed')
    return this.withBusy(async () => {
      const meta = await this.native.saveMap(this.entry.id, name, this.entry.type)
      if (this.disposed) return meta
      const savedMaps = await this.native.listMaps()
      if (!this.disposed) this.set({ savedMaps })
      return meta
    })
  }

  async loadMap(mapId: string) {
    if (this.disposed || !this.native.available) return false
    return this.withBusy(async () => {
      this.stopPolling()
      this.clearLoopToastTimer()
      // Always pause the native engine and update TS state immediately so nothing races while awaiting loadMap
      this.native.pause(this.entry.id)
      this.set({ running: false, lastLoopClosedAt: null })
      try {
        const ok = await this.native.loadMap(this.entry.id, mapId)
        if (this.disposed) return false
        const stats = this.native.getStats(this.entry.id)
        this.set({ running: false, stats, lastLoopClosedAt: null })
        return ok
      } catch (e) {
        if (!this.disposed) {
          const stats = this.native.getStats(this.entry.id)
          this.set({ running: false, stats, lastLoopClosedAt: null })
        }
        throw e
      }
    })
  }

  async deleteMap(mapId: string) {
    if (this.disposed || !this.native.available) return
    return this.withBusy(async () => {
      await this.native.deleteMap(mapId)
      if (this.disposed) return
      const savedMaps = await this.native.listMaps()
      if (!this.disposed) this.set({ savedMaps })
    })
  }

  exportPly(mapId: string | null, baseName: string) {
    if (this.disposed) return Promise.reject(new Error('Robot session closed'))
    return this.withBusy(() => this.native.exportPly(this.entry.id, mapId, baseName))
  }

  dispose() {
    if (this.disposed) return
    this.stopPolling()
    this.clearLoopToastTimer()
    if (this.native.available) this.native.stop(this.entry.id)
    this.disposed = true
    this.listeners.clear()
  }

  private startPolling() {
    this.stopPolling()
    this.pollTimer = setInterval(() => {
      if (this.disposed) return
      const next = this.native.getStats(this.entry.id)
      const prev = this.state.stats
      const loopIncremented = next.loopCount > prev.loopCount
      if (
        next.status !== prev.status ||
        next.voxelCount !== prev.voxelCount ||
        next.keyframeCount !== prev.keyframeCount ||
        next.loopCount !== prev.loopCount ||
        next.visualInliers !== prev.visualInliers ||
        Math.abs(next.fps - prev.fps) >= 0.2 ||
        Math.abs(next.x - prev.x) >= 0.01 ||
        Math.abs(next.y - prev.y) >= 0.01 ||
        Math.abs(next.yaw - prev.yaw) >= 0.02 ||
        loopIncremented
      ) {
        const now = loopIncremented ? Date.now() : this.state.lastLoopClosedAt
        this.set({ stats: next, lastLoopClosedAt: now })
        if (loopIncremented) {
          this.clearLoopToastTimer()
          this.loopToastTimer = setTimeout(() => {
            this.loopToastTimer = null
            if (!this.disposed && this.state.lastLoopClosedAt === now) {
              this.set({ lastLoopClosedAt: null })
            }
          }, 3500)
        }
      }
    }, POLL_MS)
  }

  private stopPolling() {
    if (this.pollTimer) clearInterval(this.pollTimer)
    this.pollTimer = null
  }

  private clearLoopToastTimer() {
    if (this.loopToastTimer) clearTimeout(this.loopToastTimer)
    this.loopToastTimer = null
  }

  private async withBusy<T>(fn: () => Promise<T>): Promise<T> {
    this.busyCount += 1
    if (this.busyCount === 1) this.set({ busy: true })
    try {
      return await fn()
    } finally {
      this.busyCount = Math.max(0, this.busyCount - 1)
      if (this.busyCount === 0 && !this.disposed) this.set({ busy: false })
    }
  }

  private set(patch: Partial<VslamState>) {
    if (this.disposed) return
    this.state = { ...this.state, ...patch }
    for (const listener of this.listeners) listener()
  }
}
