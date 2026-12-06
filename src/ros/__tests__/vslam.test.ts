import { EMPTY_VSLAM_STATS, type SavedMapMeta, type VslamStartConfig, type VslamStats } from '../../../modules/vslam'
import { Fleet } from '../fleet'
import { PROFILES } from '../profiles'
import type { BridgeLike, BridgeStatus } from '../rosbridge'
import { RobotSession } from '../session'
import { VslamController, buildVslamConfig, formatVoxelCount, type VslamNativeLike } from '../vslam'

function makeFakeNative(available = true) {
  const calls: string[] = []
  let lastConfig: VslamStartConfig | null = null
  let stats: VslamStats = { ...EMPTY_VSLAM_STATS }
  const maps: SavedMapMeta[] = []
  let failLoad = false

  const bridge: VslamNativeLike = {
    available,
    start: (cfg) => {
      calls.push(`start:${cfg.robotId}`)
      lastConfig = cfg
      stats = { ...stats, status: 'tracking', fps: 9.2, voxelCount: 1200, keyframeCount: 3, visualInliers: 42 }
    },
    pause: (id) => {
      calls.push(`pause:${id}`)
      stats = { ...stats, status: 'paused', fps: 0 }
    },
    reset: (id) => {
      calls.push(`reset:${id}`)
      stats = { ...EMPTY_VSLAM_STATS, status: stats.status === 'paused' ? 'paused' : 'idle' }
    },
    stop: (id) => {
      calls.push(`stop:${id}`)
      stats = { ...EMPTY_VSLAM_STATS }
    },
    getStats: () => stats,
    listMaps: async () => [...maps],
    saveMap: async (_id, name, robotType) => {
      const m: SavedMapMeta = {
        id: `m-${maps.length + 1}`,
        name,
        robotType,
        voxelCount: stats.voxelCount,
        keyframeCount: stats.keyframeCount,
        loopCount: stats.loopCount,
        savedAt: 1000,
      }
      maps.unshift(m)
      return m
    },
    loadMap: async (_id, mapId) => {
      if (failLoad) throw new Error('corrupt file')
      const found = maps.find((m) => m.id === mapId)
      if (!found) return false
      stats = { ...stats, status: 'paused', voxelCount: found.voxelCount, keyframeCount: found.keyframeCount }
      return true
    },
    deleteMap: async (mapId) => {
      const idx = maps.findIndex((m) => m.id === mapId)
      if (idx >= 0) maps.splice(idx, 1)
    },
    exportPly: async (_id, mapId, baseName) => `Downloads/ROSpider/${baseName}_${mapId ?? 'live'}.ply`,
  }
  return {
    bridge,
    calls,
    getLastConfig: () => lastConfig,
    setStats: (s: VslamStats) => { stats = s },
    setFailLoad: (v: boolean) => { failLoad = v },
  }
}

function makeRecordingBridge() {
  let status: BridgeStatus = 'idle'
  const listeners = new Set<(s: BridgeStatus) => void>()
  const published: string[] = []
  const subscribed: string[] = []
  const serviceCalls: string[] = []
  const bridge: BridgeLike = {
    autoReconnect: true,
    getStatus: () => status,
    onStatus: (l) => {
      listeners.add(l)
      return () => listeners.delete(l)
    },
    connect: () => {
      status = 'connected'
      for (const l of listeners) l(status)
    },
    reconnect: () => {},
    disconnect: () => {
      status = 'idle'
    },
    publish: (topic) => {
      published.push(topic)
      return true
    },
    subscribe: (topic) => {
      subscribed.push(topic)
      return () => {}
    },
    callService: async <T,>(service: string) => {
      serviceCalls.push(service)
      return {} as T
    },
  }
  return { bridge, published, subscribed, serviceCalls }
}

const ROVER_ENTRY = {
  id: 'rover-1',
  name: 'ROSOrin',
  type: 'rosorin-mecanum' as const,
  host: '192.168.4.186',
  bridgePort: 9090,
  videoPort: 8080,
}

const SPIDER_ENTRY = {
  id: 'spider-1',
  name: 'Spider',
  type: 'spider' as const,
  host: '192.168.4.9',
  bridgePort: 9090,
  videoPort: 8080,
}

describe('VslamController', () => {
  beforeEach(() => {
    jest.useFakeTimers()
  })

  afterEach(() => {
    jest.useRealTimers()
  })

  it('builds a dedicated rosbridge config for both ROSOrin and Spider profiles', () => {
    expect(buildVslamConfig(ROVER_ENTRY, PROFILES['rosorin-mecanum'])).toMatchObject({
      robotId: 'rover-1',
      robotType: 'rosorin-mecanum',
      wsUrl: 'ws://192.168.4.186:9090',
      rgbTopic: '/depth_cam/rgb0/image_raw',
      depthTopic: '/depth_cam/depth0/image_raw',
      rgbInfoTopic: '/depth_cam/rgb0/camera_info',
      depthInfoTopic: '/depth_cam/depth0/camera_info',
      odomTopic: '/odom',
      imuTopic: '/imu',
      scanTopic: '/scan_raw',
      minLidarM: 0.15,
      maxLidarM: 10.0,
      lidarZ: 0.1644,
    })
    expect(buildVslamConfig(SPIDER_ENTRY, PROFILES.spider)).toMatchObject({
      robotId: 'spider-1',
      robotType: 'spider',
      wsUrl: 'ws://192.168.4.9:9090',
      rgbTopic: '/depth_cam/rgb/image_raw',
      depthTopic: '/depth_cam/depth/image_raw',
      rgbInfoTopic: '/depth_cam/rgb/camera_info',
      depthInfoTopic: '/depth_cam/depth/camera_info',
      scanTopic: '/scan',
      minLidarM: 0.15,
      maxLidarM: 10.0,
      lidarZ: 0.19,
    })
  })

  it('formats voxel counts compactly', () => {
    expect(formatVoxelCount(0)).toBe('0')
    expect(formatVoxelCount(999)).toBe('999')
    expect(formatVoxelCount(1250)).toBe('1.3k')
    expect(formatVoxelCount(23400)).toBe('23.4k')
    expect(formatVoxelCount(999900)).toBe('999.9k')
    expect(formatVoxelCount(999950)).toBe('1.0M')
    expect(formatVoxelCount(1_000_000)).toBe('1.0M')
    expect(formatVoxelCount(1_250_000)).toBe('1.3M')
    expect(formatVoxelCount(2_000_000)).toBe('2.0M')
  })

  it('starts, polls live stats and visualInliers, edge-triggers loop closure once, pauses, resets, and disposes', () => {
    const fake = makeFakeNative()
    const ctrl = new VslamController(ROVER_ENTRY, PROFILES['rosorin-mecanum'], fake.bridge)

    expect(ctrl.getState().running).toBe(false)
    ctrl.start()
    expect(ctrl.getState().running).toBe(true)
    expect(ctrl.getState().stats.voxelCount).toBe(1200)
    expect(fake.getLastConfig()?.wsUrl).toBe('ws://192.168.4.186:9090')

    // visualInliers change alone must publish an update
    fake.setStats({ ...ctrl.getState().stats, visualInliers: 88 })
    jest.advanceTimersByTime(250)
    expect(ctrl.getState().stats.visualInliers).toBe(88)

    // Loop count increment bumps lastLoopClosedAt once, not on subsequent identical polls
    fake.setStats({ ...ctrl.getState().stats, voxelCount: 4500, loopCount: 1 })
    jest.advanceTimersByTime(250)
    const firstLoopAt = ctrl.getState().lastLoopClosedAt
    expect(firstLoopAt).not.toBeNull()

    jest.advanceTimersByTime(500)
    expect(ctrl.getState().lastLoopClosedAt).toBe(firstLoopAt)
    // Auto-clears after 3.5 s so switching robots never flashes a stale toast
    jest.advanceTimersByTime(3100)
    expect(ctrl.getState().lastLoopClosedAt).toBeNull()

    ctrl.pause()
    expect(ctrl.getState().running).toBe(false)
    expect(ctrl.getState().stats.status).toBe('paused')
    // Calling pause again while already paused is a no-op
    const pauseCallsBefore = fake.calls.filter((c) => c.startsWith('pause:')).length
    ctrl.pause()
    expect(fake.calls.filter((c) => c.startsWith('pause:')).length).toBe(pauseCallsBefore)

    ctrl.reset()
    expect(ctrl.getState().stats.voxelCount).toBe(0)
    expect(ctrl.getState().lastLoopClosedAt).toBeNull()

    ctrl.dispose()
    expect(fake.calls).toContain('stop:rover-1')
  })

  it('stays idle and starts no polling timer when native VSLAM is unavailable', () => {
    const fake = makeFakeNative(false)
    const ctrl = new VslamController(ROVER_ENTRY, PROFILES['rosorin-mecanum'], fake.bridge)
    expect(ctrl.getState().available).toBe(false)
    ctrl.start()
    expect(ctrl.getState().running).toBe(false)
    expect(fake.calls).toHaveLength(0)
    ctrl.dispose()
  })

  it('saves, lists, loads, exports PLY, deletes maps, and reconciles running state on failed loadMap', async () => {
    const fake = makeFakeNative()
    const ctrl = new VslamController(ROVER_ENTRY, PROFILES['rosorin-mecanum'], fake.bridge)
    ctrl.start()

    const saved = await ctrl.saveMap('Lab Room')
    expect(saved.name).toBe('Lab Room')
    expect(ctrl.getState().savedMaps).toHaveLength(1)

    const plyPath = await ctrl.exportPly(saved.id, saved.name)
    expect(plyPath).toContain('.ply')

    // Missing mapId pauses native first and reconciles running -> false cleanly
    const pausesBeforeMissing = fake.calls.filter((c) => c === 'pause:rover-1').length
    expect(await ctrl.loadMap('missing-id')).toBe(false)
    expect(ctrl.getState().running).toBe(false)
    expect(ctrl.getState().busy).toBe(false)
    expect(fake.calls.filter((c) => c === 'pause:rover-1').length).toBe(pausesBeforeMissing + 1)

    // Throwing loadMap clears active loop toast and reconciles running & busy -> false
    ctrl.start()
    fake.setStats({ ...ctrl.getState().stats, loopCount: 2 })
    jest.advanceTimersByTime(250)
    expect(ctrl.getState().lastLoopClosedAt).not.toBeNull()
    fake.setFailLoad(true)
    await expect(ctrl.loadMap(saved.id)).rejects.toThrow('corrupt file')
    expect(ctrl.getState().running).toBe(false)
    expect(ctrl.getState().busy).toBe(false)
    expect(ctrl.getState().lastLoopClosedAt).toBeNull()
    fake.setFailLoad(false)

    const ok = await ctrl.loadMap(saved.id)
    expect(ok).toBe(true)
    expect(ctrl.getState().stats.voxelCount).toBe(1200)

    await ctrl.deleteMap(saved.id)
    expect(ctrl.getState().savedMaps).toHaveLength(0)

    ctrl.dispose()
    await expect(ctrl.saveMap('After Dispose')).rejects.toThrow(/closed/)
    await expect(ctrl.exportPly(null, 'After Dispose')).rejects.toThrow(/closed/)
  })

  it('pauses on session.pause() and stops on session.dispose() without touching the control RosBridge', () => {
    const fake = makeFakeNative()
    const rec = makeRecordingBridge()
    const session = new RobotSession(ROVER_ENTRY, () => rec.bridge, { vslamNative: fake.bridge })
    session.start()

    const pubBefore = rec.published.length
    const subBefore = rec.subscribed.length
    const svcBefore = rec.serviceCalls.length

    session.vslam.start()
    jest.advanceTimersByTime(500)
    // VSLAM must never publish, subscribe, or call services on the control bridge
    expect(rec.published.length).toBe(pubBefore)
    expect(rec.subscribed.length).toBe(subBefore)
    expect(rec.serviceCalls.length).toBe(svcBefore)

    session.pause()
    expect(session.vslam.getState().running).toBe(false)
    expect(fake.calls).toContain('pause:rover-1')

    session.dispose()
    expect(fake.calls).toContain('stop:rover-1')
  })

  it('propagates Fleet.pauseAll() and Fleet.remove() to VSLAM lifecycle', () => {
    const rec = makeRecordingBridge()
    const fleet = new Fleet({
      load: () => [ROVER_ENTRY],
      save: () => {},
      makeBridge: () => rec.bridge,
    })
    fleet.start()
    const session = fleet.session(ROVER_ENTRY.id)
    expect(session).toBeDefined()
    const pauseSpy = jest.spyOn(session!.vslam, 'pause')
    const disposeSpy = jest.spyOn(session!.vslam, 'dispose')

    fleet.pauseAll()
    expect(pauseSpy).toHaveBeenCalledTimes(1)

    fleet.remove(ROVER_ENTRY.id)
    expect(disposeSpy).toHaveBeenCalledTimes(1)
    expect(fleet.session(ROVER_ENTRY.id)).toBeUndefined()
    fleet.dispose()
  })
})
