import { probeRobot, type ProbeResult } from '../probe'
import type { BridgeLike } from '../rosbridge'

type Script = { connects: boolean; topics?: string[] }

function scripted({ connects, topics = [] }: Script) {
  let status: ReturnType<BridgeLike['getStatus']> = 'idle'
  const listeners = new Set<(s: typeof status) => void>()
  const bridge: BridgeLike & { closed: boolean; url: string } = {
    closed: false,
    url: '',
    autoReconnect: true,
    getStatus: () => status,
    onStatus: (l) => {
      listeners.add(l)
      return () => listeners.delete(l)
    },
    connect(url) {
      bridge.url = url
      status = 'connecting'
      setTimeout(() => {
        status = connects ? 'connected' : 'disconnected'
        for (const l of listeners) l(status)
      }, 10)
    },
    reconnect() {},
    disconnect() {
      bridge.closed = true
    },
    publish: () => true,
    subscribe: () => () => {},
    callService: <T,>(service: string) =>
      (service === '/rosapi/topics' ? Promise.resolve({ topics, types: [] }) : Promise.reject(new Error('no'))) as Promise<T>,
  }
  return bridge
}

const target = { host: '192.168.4.186', bridgePort: 9090, videoPort: 8080, type: 'rosorin-mecanum' as const }

const okVideo = () => Promise.resolve({ ok: true, text: () => Promise.resolve('<a href="/stream?topic=/a">a</a><a href="/stream?topic=/b">b</a>') })

describe('probeRobot', () => {
  it('passes every check for a reachable robot of the chosen type, and closes its link', async () => {
    const bridge = scripted({ connects: true, topics: ['/cmd_vel', '/odom_raw'] })
    const result = await probeRobot(target, () => bridge, okVideo as never)
    expect(bridge.url).toBe('ws://192.168.4.186:9090')
    expect(result).toEqual<ProbeResult>({
      bridge: { ok: true, detail: 'ws :9090' },
      video: { ok: true, detail: '2 feeds' },
      type: { ok: true, detail: 'ROSOrin Mecanum' },
    })
    expect(bridge.closed).toBe(true)
  })

  it('says which type the robot looks like when it is not the chosen one', async () => {
    const bridge = scripted({ connects: true, topics: ['/controller/traveling'] })
    const result = await probeRobot(target, () => bridge, okVideo as never)
    expect(result.type).toEqual({ ok: false, detail: 'Looks like a Spider' })
  })

  it('fails the bridge and type checks when the robot cannot be reached', async () => {
    const bridge = scripted({ connects: false })
    const result = await probeRobot(target, () => bridge, (() => Promise.reject(new Error('down'))) as never)
    expect(result.bridge.ok).toBe(false)
    expect(result.video).toEqual({ ok: false, detail: 'Not reachable' })
    expect(result.type.ok).toBe(false)
    expect(bridge.closed).toBe(true)
  })

  it('fails the video check for a server that is not a camera server', async () => {
    const rosbridgeOnVideoPort = () => Promise.resolve({ ok: false, text: () => Promise.resolve('Can "Upgrade" only to "WebSocket".') })
    const result = await probeRobot(target, () => scripted({ connects: true }), rosbridgeOnVideoPort as never)
    expect(result.video.ok).toBe(false)
    const emptyServer = () => Promise.resolve({ ok: true, text: () => Promise.resolve('<html></html>') })
    const empty = await probeRobot(target, () => scripted({ connects: true }), emptyServer as never)
    expect(empty.video).toEqual({ ok: false, detail: 'No camera feeds' })
  })
})
