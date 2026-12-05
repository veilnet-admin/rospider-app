import { PROFILES } from '../profiles'
import { RobotSession } from '../session'
import type { BridgeLike, BridgeStatus } from '../rosbridge'
import { VslamController, buildVslamConfig, type VslamNativeLike } from '../vslam'
import { EMPTY_VSLAM_STATS, type SavedMapMeta, type VslamStartConfig, type VslamStats } from '../../../modules/vslam'

function makeFakeNative() {
  const calls: string[] = []
  let lastConfig: VslamStartConfig | null = null
  let stats: VslamStats = { ...EMPTY_VSLAM_STATS }
  const maps: SavedMapMeta[] = []

  const bridge: VslamNativeLike = {
    start: (cfg) => {
      calls.push(`start:${cfg.robotId}`)
      lastConfig = cfg
      stats = { ...stats, status: 'tracking', fps: 9.2, voxelCount: 1200, keyframeCount: 3 }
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
  return { bridge, calls, getLastConfig: () => lastConfig, setStats: (s: VslamStats) => { stats = s } }
}

function makeFakeBridge(): BridgeLike {
  let status: BridgeStatus = 'idle'
  const listeners = new Set<(s: BridgeStatus) => void>()
  return {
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
    publish: () => true,
    subscribe: () => () => {},
    callService: async <T,>() => ({}) as T,
  }
}

const ROVER_ENTRY = {
  id: 'rover-1',
  name: 'ROSOrin',
  type: 'rosorin-mecanum' as const,
  host: '192.168.4.186',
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

  it('builds a dedicated rosbridge config from robot entry and profile', () => {
    const cfg = buildVslamConfig(ROVER_ENTRY, PROFILES['rosorin-mecanum'])
    expect(cfg).toMatchObject({
      robotId: 'rover-1',
      robotType: 'rosorin-mecanum',
      wsUrl: 'ws://192.168.4.186:9090',
      rgbTopic: '/depth_cam/rgb0/image_raw',
      depthTopic: '/depth_cam/depth0/image_raw',
      rgbInfoTopic: '/depth_cam/rgb0/camera_info',
      depthInfoTopic: '/depth_cam/depth0/camera_info',
      odomTopic: '/odom',
      imuTopic: '/imu',
    })
  })

  it('starts, polls live stats, pauses, resets, and disposes cleanly', () => {
    const fake = makeFakeNative()
    const ctrl = new VslamController(ROVER_ENTRY, PROFILES['rosorin-mecanum'], fake.bridge)

    expect(ctrl.getState().running).toBe(false)
    ctrl.start()
    expect(ctrl.getState().running).toBe(true)
    expect(ctrl.getState().stats.voxelCount).toBe(1200)
    expect(fake.getLastConfig()?.wsUrl).toBe('ws://192.168.4.186:9090')

    fake.setStats({ ...ctrl.getState().stats, voxelCount: 4500, loopCount: 1, loopJustClosed: true })
    jest.advanceTimersByTime(300)
    expect(ctrl.getState().stats.voxelCount).toBe(4500)
    expect(ctrl.getState().stats.loopCount).toBe(1)

    ctrl.pause()
    expect(ctrl.getState().running).toBe(false)
    expect(ctrl.getState().stats.status).toBe('paused')

    ctrl.reset()
    expect(ctrl.getState().stats.voxelCount).toBe(0)

    ctrl.dispose()
    expect(fake.calls).toContain('stop:rover-1')
  })

  it('saves, lists, loads, exports PLY, and deletes named maps', async () => {
    const fake = makeFakeNative()
    const ctrl = new VslamController(ROVER_ENTRY, PROFILES['rosorin-mecanum'], fake.bridge)
    ctrl.start()

    const saved = await ctrl.saveMap('Lab Room')
    expect(saved.name).toBe('Lab Room')
    expect(ctrl.getState().savedMaps).toHaveLength(1)

    const plyPath = await ctrl.exportPly(saved.id, saved.name)
    expect(plyPath).toContain('.ply')

    ctrl.reset()
    expect(ctrl.getState().stats.voxelCount).toBe(0)

    const ok = await ctrl.loadMap(saved.id)
    expect(ok).toBe(true)
    expect(ctrl.getState().running).toBe(false)
    expect(ctrl.getState().stats.voxelCount).toBe(1200)

    await ctrl.deleteMap(saved.id)
    expect(ctrl.getState().savedMaps).toHaveLength(0)
    ctrl.dispose()
  })

  it('pauses on session.pause() and stops on session.dispose() without touching the control bridge', () => {
    const fake = makeFakeNative()
    const session = new RobotSession(ROVER_ENTRY, makeFakeBridge, { vslamNative: fake.bridge })
    session.start()
    session.vslam.start()
    expect(session.vslam.getState().running).toBe(true)

    session.pause()
    expect(session.vslam.getState().running).toBe(false)
    expect(fake.calls).toContain('pause:rover-1')

    session.dispose()
    expect(fake.calls).toContain('stop:rover-1')
  })
})
