import type { BridgeLike, BridgeStatus } from '../rosbridge'
import { controlsBlocked, INITIAL_STATE, RobotSession } from '../session'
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
    bridge.published = []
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
    expect(bridge.calls).not.toContain('/lidar_app/exit')
    session.stop()
    expect(bridge.calls).toContain('/lidar_app/exit')
    expect(session.getState().activeMode).toBeNull()
  })

  it('halts motion and disconnects when disposed, and then stays quiet', () => {
    const { bridge, session } = make(rover)
    session.start()
    bridge.setStatus('connected')
    bridge.published = []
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

  it('beats at once when a mode is entered, then every 2 s', async () => {
    const { bridge, session } = make(rover)
    session.start()
    bridge.setStatus('connected')
    await session.enterMode(lidarOf(rover))
    expect(bridge.calls.filter((c) => c === '/lidar_app/heartbeat')).toHaveLength(1)
  })

  it('undoes a mode whose start was overtaken by STOP', async () => {
    const { bridge, session } = make(rover)
    let enter!: () => void
    bridge.answer = (service) =>
      service === '/lidar_app/enter' ? new Promise((resolve) => (enter = () => resolve({}))) : Promise.resolve({})
    session.start()
    bridge.setStatus('connected')
    const starting = session.enterMode(lidarOf(rover))
    session.stop()
    enter()
    await expect(starting).rejects.toThrow(/stopped/i)
    expect(session.getState().activeMode).toBeNull()
    expect(bridge.calls).toContain('/lidar_app/exit')
    bridge.calls = []
    jest.advanceTimersByTime(6000)
    expect(bridge.calls).not.toContain('/lidar_app/heartbeat')
  })

  it('refuses to start a mode while stopped', async () => {
    const { bridge, session } = make(rover)
    session.start()
    bridge.setStatus('connected')
    session.stop()
    await expect(session.enterMode(lidarOf(rover))).rejects.toThrow(/stopped/i)
    expect(bridge.calls).not.toContain('/lidar_app/enter')
  })

  it('tells a robot to stop when its link comes back, since it may still be moving', async () => {
    const { bridge, session } = make(rover)
    session.start()
    bridge.setStatus('connected')
    await flush()
    bridge.setStatus('disconnected')
    bridge.published = []
    bridge.setStatus('connected')
    expect(bridge.published.map((p) => p.topic)).toContain('/cmd_vel')
  })

  it('sends a STOP pressed while offline once the link is back', () => {
    const { bridge, session } = make(spider)
    session.start()
    bridge.setStatus('disconnected')
    session.stop()
    bridge.published = []
    bridge.setStatus('connected')
    expect(bridge.published.map((p) => p.topic)).toEqual(expect.arrayContaining(['/controller/traveling', '/controller/run_actionset']))
  })

  it('drops a mode the robot ended on its own during a long outage', async () => {
    const { bridge, session } = make(rover)
    session.start()
    bridge.setStatus('connected')
    await session.enterMode(lidarOf(rover))
    bridge.setStatus('disconnected')
    jest.advanceTimersByTime(6000)
    bridge.calls = []
    bridge.setStatus('connected')
    expect(session.getState().activeMode).toBeNull()
    expect(bridge.calls).toContain('/lidar_app/exit')
  })

  it('keeps a mode across a short blip, beating at once on reconnect', async () => {
    const { bridge, session } = make(rover)
    session.start()
    bridge.setStatus('connected')
    await session.enterMode(lidarOf(rover))
    bridge.setStatus('disconnected')
    jest.advanceTimersByTime(1500)
    bridge.calls = []
    bridge.setStatus('connected')
    expect(session.getState().activeMode?.id).toBe('lidar')
    expect(bridge.calls).toContain('/lidar_app/heartbeat')
  })

  it('leaves a running mode alone when a screen halts manual motion', async () => {
    const { bridge, session } = make(spider)
    session.start()
    bridge.setStatus('connected')
    await session.enterMode(PROFILES.spider.modes.find((m) => m.id === 'line')!)
    bridge.published = []
    session.halt()
    expect(bridge.published).toEqual([])
  })

  it('ends modes and motion when the app goes to the background, without locking', async () => {
    const { bridge, session } = make(spider)
    session.start()
    bridge.setStatus('connected')
    await session.enterMode(PROFILES.spider.modes.find((m) => m.id === 'line')!)
    bridge.published = []
    session.pause()
    expect(bridge.calls).toContain('/line_following/exit')
    expect(bridge.published.map((p) => p.topic)).toEqual(expect.arrayContaining(['/controller/traveling', '/controller/run_actionset']))
    expect(session.getState()).toMatchObject({ activeMode: null, stopped: false })
  })

  it('stops a Spider fully when disposed: gait, action group and mode', async () => {
    const { bridge, session } = make(spider)
    session.start()
    bridge.setStatus('connected')
    await session.enterMode(PROFILES.spider.modes.find((m) => m.id === 'line')!)
    bridge.published = []
    session.dispose()
    expect(bridge.published.map((p) => p.topic)).toEqual(expect.arrayContaining(['/controller/traveling', '/controller/run_actionset']))
    expect(bridge.calls).toContain('/line_following/exit')
  })

  it('does not count a probe cut off by the socket closing as a miss', async () => {
    const { bridge, session } = make(rover)
    const pending: ((e: Error) => void)[] = []
    bridge.answer = (service) =>
      service === '/rosapi/get_time' ? new Promise((_, reject) => pending.push(reject)) : Promise.resolve({})
    session.start()
    bridge.setStatus('connected')
    pending.shift()!(new Error('timed out'))
    await flush()
    jest.advanceTimersByTime(3000)
    bridge.setStatus('disconnected')
    pending.shift()!(new Error('Connection closed'))
    await flush()
    expect(bridge.reconnects).toBe(0)
  })

  it('undoes a mode whose start was overtaken by the app going to the background', async () => {
    const { bridge, session } = make(rover)
    let enter!: () => void
    bridge.answer = (service) =>
      service === '/lidar_app/enter' ? new Promise((resolve) => (enter = () => resolve({}))) : Promise.resolve({})
    session.start()
    bridge.setStatus('connected')
    const starting = session.enterMode(lidarOf(rover))
    session.pause()
    enter()
    await expect(starting).rejects.toThrow(/stopped/i)
    expect(session.getState().activeMode).toBeNull()
    expect(bridge.calls).toContain('/lidar_app/exit')
  })

  it('drops a mode whose heartbeats went unanswered for 5 s, even when the link failed silently first', async () => {
    const { bridge, session } = make(rover)
    session.start()
    bridge.setStatus('connected')
    await session.enterMode(lidarOf(rover))
    await flush()
    // the link goes quiet: nothing answers, then the socket drops
    bridge.answer = () => new Promise(() => {})
    jest.advanceTimersByTime(4500)
    bridge.setStatus('disconnected')
    jest.advanceTimersByTime(1500)
    bridge.answer = () => Promise.resolve({})
    bridge.calls = []
    bridge.setStatus('connected')
    expect(session.getState().activeMode).toBeNull()
    expect(bridge.calls).toContain('/lidar_app/exit')
  })

  it('sends the exit of a mode stopped while offline once the link is back', async () => {
    const { bridge, session } = make(rover)
    session.start()
    bridge.setStatus('connected')
    await session.enterMode(lidarOf(rover))
    bridge.setStatus('disconnected')
    session.stop()
    bridge.calls = []
    bridge.setStatus('connected')
    expect(bridge.calls).toContain('/lidar_app/exit')
  })

  it('counts every stand-down, so screens can tell their work was cut off', () => {
    const { bridge, session } = make(rover)
    session.start()
    bridge.setStatus('connected')
    session.pause()
    session.stop()
    expect(session.getState().cutoffs).toBe(2)
  })
})

describe('RobotSession, catching up after an outage', () => {
  it('sends the action-group stop of a background spell spent offline once the link is back', () => {
    const { bridge, session } = make(spider)
    session.start()
    bridge.setStatus('disconnected')
    session.pause()
    bridge.published = []
    bridge.setStatus('connected')
    expect(bridge.published.map((p) => p.topic)).toContain('/controller/run_actionset')
  })

  it('resends a stand-down made on a failing link once the robot answers again', async () => {
    const { bridge, session } = make(spider)
    bridge.answer = () => Promise.reject(new Error('timed out'))
    session.start()
    bridge.setStatus('connected')
    await flush()
    expect(session.getState().linkOk).toBe(false)
    // the socket still says connected, so this stop may be lost on the way
    session.pause()
    bridge.published = []
    bridge.answer = () => Promise.resolve({})
    jest.advanceTimersByTime(3000)
    await flush()
    expect(session.getState().linkOk).toBe(true)
    expect(bridge.published.map((p) => p.topic)).toContain('/controller/run_actionset')
    // and only once
    bridge.published = []
    jest.advanceTimersByTime(3000)
    await flush()
    expect(bridge.published.map((p) => p.topic)).not.toContain('/controller/run_actionset')
  })

  it('resends a stand-down made on a failing link when the link is redialled', async () => {
    const { bridge, session } = make(spider)
    bridge.answer = () => Promise.reject(new Error('timed out'))
    session.start()
    bridge.setStatus('connected')
    await flush()
    session.pause()
    bridge.setStatus('disconnected')
    bridge.published = []
    bridge.setStatus('connected')
    expect(bridge.published.map((p) => p.topic)).toContain('/controller/run_actionset')
  })

  it('hands what the robot has not heard to a session that replaces it', async () => {
    const { bridge, session } = make(spider)
    session.start()
    bridge.setStatus('connected')
    await session.enterMode(lidarOf(spider))
    bridge.setStatus('disconnected')
    session.dispose()
    const next = new FakeBridge()
    const replacement = new RobotSession(spider, () => next, session.carryOver())
    replacement.start()
    next.setStatus('connected')
    expect(next.calls).toContain(`${lidarOf(spider).ns}/exit`)
    // a fresh session sends only a gait stop on connect: the action-group stop is the one carried
    expect(next.published.map((p) => p.topic)).toContain('/controller/run_actionset')
    replacement.dispose()
  })

  it('refuses to start a mode while the link is failing, so nothing owed can follow its start', async () => {
    const { bridge, session } = make(rover)
    bridge.answer = () => Promise.reject(new Error('timed out'))
    session.start()
    bridge.setStatus('connected')
    await flush()
    expect(session.getState().linkOk).toBe(false)
    bridge.calls = []
    await expect(session.enterMode(lidarOf(rover))).rejects.toThrow()
    expect(bridge.calls).not.toContain('/lidar_app/enter')
  })

  it('keeps the controls locked while a stop is owed, until a probe sent after it answers', async () => {
    const { bridge, session } = make(spider)
    bridge.answer = () => Promise.reject(new Error('timed out'))
    session.start()
    bridge.setStatus('connected')
    await flush()
    let answer: (v: object) => void = () => {}
    bridge.answer = () => new Promise((resolve) => (answer = resolve))
    jest.advanceTimersByTime(3000)
    session.pause()
    // an older probe answers: it says nothing of the stop, so nothing unlocks
    answer({})
    await flush()
    expect(controlsBlocked(session.getState())).toBe(true)
    // though the robot was heard from
    expect(session.getState().lastSeenAt).not.toBeNull()
    await expect(session.enterMode(lidarOf(spider))).rejects.toThrow(/failing/)
    // the next probe left after the stop: its answer resends the stop, then unlocks
    bridge.answer = () => Promise.resolve({})
    bridge.published = []
    jest.advanceTimersByTime(3000)
    await flush()
    expect(bridge.published.map((p) => p.topic)).toContain('/controller/run_actionset')
    expect(controlsBlocked(session.getState())).toBe(false)
    session.dispose()
  })

  it('keeps a stop owed when the probe that answers was sent before it', async () => {
    const { bridge, session } = make(spider)
    bridge.answer = () => Promise.reject(new Error('timed out'))
    session.start()
    bridge.setStatus('connected')
    await flush()
    // the next probe leaves, then the app goes to the background before it is answered
    let answer: (v: object) => void = () => {}
    bridge.answer = () => new Promise((resolve) => (answer = resolve))
    jest.advanceTimersByTime(3000)
    session.pause()
    answer({})
    await flush()
    // that answer says nothing of the stop sent after it: still owed on a redial
    bridge.setStatus('disconnected')
    bridge.published = []
    bridge.setStatus('connected')
    expect(bridge.published.map((p) => p.topic)).toContain('/controller/run_actionset')
  })

  it('times a mode from when its last answered heartbeat was sent, the safe side on a slow link', async () => {
    const { bridge, session } = make(rover)
    // every answer takes 2 s to come back
    bridge.answer = () => new Promise((resolve) => setTimeout(() => resolve({}), 2000))
    session.start()
    bridge.setStatus('connected')
    const entering = session.enterMode(lidarOf(rover))
    jest.advanceTimersByTime(2000)
    await entering
    // the beat sent on entry (t=2 s) is answered at t=4 s; nothing answers after that
    bridge.answer = () => new Promise(() => {})
    jest.advanceTimersByTime(2000)
    await flush()
    bridge.setStatus('disconnected')
    jest.advanceTimersByTime(3200)
    bridge.answer = () => Promise.resolve({})
    bridge.setStatus('connected')
    // 3.2 s since that beat was answered, but 5.2 s since it was sent: the robot has left the mode
    expect(session.getState().activeMode).toBeNull()
  })
})

describe('controlsBlocked', () => {
  it('blocks the controls while stopped, in a mode, on a failing link, or offline', () => {
    const ok = { ...INITIAL_STATE, status: 'connected' as const }
    expect(controlsBlocked(ok)).toBe(false)
    expect(controlsBlocked({ ...ok, stopped: true })).toBe(true)
    expect(controlsBlocked({ ...ok, activeMode: lidarOf(rover) })).toBe(true)
    expect(controlsBlocked({ ...ok, linkOk: false })).toBe(true)
    expect(controlsBlocked({ ...ok, status: 'disconnected' })).toBe(true)
  })
})

const lidarOf = (entry: RobotEntry) => PROFILES[entry.type].modes.find((m) => m.id === 'lidar')!
