import type { BridgeStatus } from '../rosbridge'
import { RobotSession, type BridgeLike } from '../session'
import type { RobotEntry } from '../fleetStore'
import { PROFILES } from '../profiles'

class FakeBridge implements BridgeLike {
  status: BridgeStatus = 'idle'
  autoReconnect = true
  url = ''
  listeners = new Set<(s: BridgeStatus) => void>()
  published: { topic: string; type: string; msg: any }[] = []
  subscriptions = new Map<string, (msg: any) => void>()
  calls: string[] = []
  answer: (service: string) => Promise<any> = () => Promise.resolve({})
  reconnects = 0

  getStatus = () => this.status
  onStatus = (l: (s: BridgeStatus) => void) => {
    this.listeners.add(l)
    return () => this.listeners.delete(l)
  }
  setStatus(s: BridgeStatus) {
    this.status = s
    for (const l of this.listeners) l(s)
  }
  connect = (url: string) => {
    this.url = url
    this.setStatus('connecting')
  }
  reconnect = () => {
    this.reconnects += 1
  }
  disconnect = () => this.setStatus('idle')
  publish = (topic: string, type: string, msg: object) => {
    this.published.push({ topic, type, msg })
    return true
  }
  subscribe = (topic: string, _type: string, handler: (msg: any) => void) => {
    this.subscriptions.set(topic, handler)
    return () => this.subscriptions.delete(topic)
  }
  callService = <T,>(service: string) => {
    this.calls.push(service)
    return this.answer(service) as Promise<T>
  }
}

const spider: RobotEntry = { id: 's', name: 'Spider', type: 'spider', host: '192.168.4.9', bridgePort: 9090, videoPort: 8080 }
const rover: RobotEntry = { id: 'r', name: 'ROSOrin', type: 'rosorin-mecanum', host: '192.168.4.186', bridgePort: 9090, videoPort: 8080 }

const flush = () => new Promise((resolve) => jest.requireActual<typeof globalThis>('timers').setImmediate(resolve))

beforeEach(() => jest.useFakeTimers())
afterEach(() => jest.useRealTimers())

const make = (entry: RobotEntry) => {
  const bridge = new FakeBridge()
  const session = new RobotSession(entry, () => bridge)
  return { bridge, session }
}

describe('RobotSession', () => {
  it('connects to the robot and reads its battery', () => {
    const { bridge, session } = make(rover)
    session.start()
    expect(bridge.url).toBe('ws://192.168.4.186:9090')
    bridge.subscriptions.get(PROFILES['rosorin-mecanum'].batteryTopic)?.({ data: 11820 })
    expect(session.getState().batteryMv).toBe(11820)
  })

  it('measures the round trip while connected', async () => {
    const { bridge, session } = make(rover)
    session.start()
    bridge.setStatus('connected')
    await flush()
    expect(bridge.calls).toContain('/rosapi/get_time')
    expect(session.getState().rtt).not.toBeNull()
  })

  it('stops the robot on the first missed probe and redials after two', async () => {
    const { bridge, session } = make(rover)
    bridge.answer = () => Promise.reject(new Error('timed out'))
    session.start()
    bridge.setStatus('connected')
    await flush()
    expect(session.getState().linkOk).toBe(false)
    expect(bridge.published.at(-1)).toMatchObject({ topic: '/cmd_vel', msg: { linear: { x: 0, y: 0 }, angular: { z: 0 } } })
    expect(bridge.reconnects).toBe(0)
    jest.advanceTimersByTime(3000)
    await flush()
    expect(bridge.reconnects).toBe(1)
  })

  it('stops a Spider by halting its gait and any action group', () => {
    const { bridge, session } = make(spider)
    session.start()
    bridge.setStatus('connected')
    session.stop()
    const topics = bridge.published.map((p) => p.topic)
    expect(topics).toEqual(expect.arrayContaining(['/controller/traveling', '/controller/run_actionset']))
    expect(bridge.published.find((p) => p.topic === '/controller/traveling')?.msg.gait).toBe(0)
    expect(session.getState().stopped).toBe(true)
    session.resume()
    expect(session.getState().stopped).toBe(false)
  })

  it('stops a ROSOrin with a zero velocity on its drive topic', () => {
    const { bridge, session } = make(rover)
    session.start()
    bridge.setStatus('connected')
    session.stop()
    expect(bridge.published.map((p) => p.topic)).toEqual(['/cmd_vel'])
  })

  it('keeps an entered mode alive and exits it on stop', async () => {
    const { bridge, session } = make(rover)
    session.start()
    bridge.setStatus('connected')
    const lidar = PROFILES['rosorin-mecanum'].modes.find((m) => m.id === 'lidar')!
    await session.enterMode(lidar)
    expect(session.getState().activeMode?.id).toBe('lidar')
    bridge.calls = []
    jest.advanceTimersByTime(4000)
    expect(bridge.calls.filter((c) => c === '/lidar_app/heartbeat')).toHaveLength(2)
    session.stop()
    expect(bridge.calls).toContain('/lidar_app/exit')
    expect(session.getState().activeMode).toBeNull()
  })

  it('halts motion and disconnects when disposed, and then stays quiet', () => {
    const { bridge, session } = make(rover)
    session.start()
    bridge.setStatus('connected')
    session.dispose()
    expect(bridge.published.map((p) => p.topic)).toEqual(['/cmd_vel'])
    expect(bridge.status).toBe('idle')
    bridge.calls = []
    jest.advanceTimersByTime(10000)
    expect(bridge.calls).toEqual([])
  })

  it('builds low-resolution stream addresses for the fleet cards', () => {
    const { session } = make(rover)
    expect(session.videoUrl('/depth_cam/rgb0/image_raw', { width: 320, quality: 40 })).toBe(
      'http://192.168.4.186:8080/stream?topic=/depth_cam/rgb0/image_raw&width=320&height=200&quality=40'
    )
  })
})
