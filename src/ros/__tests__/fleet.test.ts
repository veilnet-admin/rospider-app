import { Fleet } from '../fleet'
import type { RobotEntry } from '../fleetStore'
import type { BridgeLike } from '../rosbridge'

type Fake = BridgeLike & { url: string; published: string[]; connected: () => void }

function fakeBridge(): Fake {
  let status: ReturnType<BridgeLike['getStatus']> = 'idle'
  const listeners = new Set<(s: typeof status) => void>()
  const setStatus = (s: typeof status) => {
    status = s
    for (const l of listeners) l(s)
  }
  const bridge: Fake = {
    url: '',
    published: [],
    autoReconnect: true,
    getStatus: () => status,
    onStatus: (l) => {
      listeners.add(l)
      return () => listeners.delete(l)
    },
    connect(url) {
      bridge.url = url
      setStatus('connecting')
    },
    reconnect() {},
    disconnect: () => setStatus('idle'),
    publish(topic) {
      bridge.published.push(topic)
      return true
    },
    subscribe: () => () => {},
    callService: () => new Promise(() => {}),
    connected: () => setStatus('connected'),
  }
  return bridge
}

const spider: RobotEntry = { id: 's', name: 'Spider', type: 'spider', host: '192.168.4.9', bridgePort: 9090, videoPort: 8080 }
const rover: RobotEntry = { id: 'r', name: 'ROSOrin', type: 'rosorin-mecanum', host: '192.168.4.186', bridgePort: 9090, videoPort: 8080 }

// sessions probe the link on timers; each test's fleet is disposed so none outlive it
const live: Fleet[] = []
beforeEach(() => jest.useFakeTimers())
afterEach(() => {
  live.splice(0).forEach((f) => f.dispose())
  jest.useRealTimers()
})

const make = (stored: RobotEntry[]) => {
  const bridges: Fake[] = []
  let saved: RobotEntry[] | null = null
  const fleet = new Fleet({
    load: () => stored,
    save: (list) => {
      saved = list
    },
    makeBridge: () => {
      const b = fakeBridge()
      bridges.push(b)
      return b
    },
  })
  live.push(fleet)
  return { fleet, bridges, saved: () => saved }
}

describe('Fleet', () => {
  it('connects to every saved robot when it starts', () => {
    const { fleet, bridges } = make([spider, rover])
    fleet.start()
    expect(fleet.getRobots()).toEqual([spider, rover])
    expect(bridges.map((b) => b.url)).toEqual(['ws://192.168.4.9:9090', 'ws://192.168.4.186:9090'])
  })

  it('adds a robot, saves it and connects to it', () => {
    const { fleet, bridges, saved } = make([])
    fleet.start()
    const entry = fleet.add({ name: 'ROSOrin', type: 'rosorin-mecanum', host: '192.168.4.186', bridgePort: 9090, videoPort: 8080 })
    expect(saved()).toEqual([entry])
    expect(fleet.session(entry.id)).toBeDefined()
    expect(bridges[0].url).toBe('ws://192.168.4.186:9090')
  })

  it('reconnects a robot whose address changes, and keeps it for a rename', () => {
    const { fleet, bridges } = make([rover])
    fleet.start()
    const first = fleet.session('r')
    fleet.update('r', { ...rover, name: 'Rover' })
    expect(fleet.session('r')).toBe(first)
    fleet.update('r', { ...rover, host: '192.168.4.187' })
    expect(fleet.session('r')).not.toBe(first)
    expect(bridges.at(-1)?.url).toBe('ws://192.168.4.187:9090')
    expect(bridges[0].getStatus()).toBe('idle')
  })

  it('removes a robot, closing its connection', () => {
    const { fleet, bridges, saved } = make([spider, rover])
    fleet.start()
    fleet.remove('s')
    expect(fleet.session('s')).toBeUndefined()
    expect(bridges[0].getStatus()).toBe('idle')
    expect(saved()).toEqual([rover])
  })

  it('STOP ALL stops every connected robot', () => {
    const { fleet, bridges } = make([spider, rover])
    fleet.start()
    bridges.forEach((b) => b.connected())
    bridges.forEach((b) => (b.published = []))
    fleet.stopAll()
    expect(bridges[0].published).toEqual(expect.arrayContaining(['/controller/traveling', '/controller/run_actionset']))
    expect(bridges[1].published).toContain('/cmd_vel')
    expect(fleet.session('s')?.getState().stopped).toBe(true)
    expect(fleet.session('r')?.getState().stopped).toBe(true)
  })

  it('stops every robot when the app goes to the background, without locking them', () => {
    const { fleet, bridges } = make([spider, rover])
    fleet.start()
    bridges.forEach((b) => b.connected())
    bridges.forEach((b) => (b.published = []))
    fleet.pauseAll()
    expect(bridges[0].published).toEqual(['/controller/traveling', '/controller/run_actionset'])
    expect(bridges[1].published).toEqual(['/cmd_vel'])
    expect(fleet.session('s')?.getState().stopped).toBe(false)
  })

  it('keeps a STOP across an edit that relinks the robot', () => {
    const { fleet } = make([rover])
    fleet.start()
    fleet.session('r')!.stop()
    fleet.update('r', { ...rover, host: '192.168.4.187' })
    expect(fleet.session('r')?.getState().stopped).toBe(true)
  })

  it('sends the stop an offline robot missed over the link an edit opens', () => {
    const { fleet, bridges } = make([spider])
    fleet.start()
    // never connected: the stop the old session sends as the edit replaces it is owed
    fleet.update('s', { ...spider, host: '192.168.4.10' })
    const next = bridges.at(-1)!
    next.connected()
    expect(next.published).toContain('/controller/run_actionset')
  })

  it('has the new session in place when listeners hear of an edit', () => {
    const { fleet } = make([rover])
    fleet.start()
    const old = fleet.session('r')
    let seen: unknown = null
    fleet.subscribe(() => (seen = fleet.session('r')))
    fleet.update('r', { ...rover, host: '192.168.4.187' })
    expect(seen).not.toBe(old)
    expect(seen).toBe(fleet.session('r'))
  })

  it('counts the robots online, heard from sessions opened after the listener came', () => {
    const { fleet, bridges } = make([spider, rover])
    let heard = 0
    // the fleet screen listens before the fleet has started
    const off = fleet.subscribeSessions(() => (heard += 1))
    fleet.start()
    expect(fleet.onlineCount()).toBe(0)
    bridges[0].connected()
    expect(fleet.onlineCount()).toBe(1)
    expect(heard).toBeGreaterThan(0)
    // an edit that relinks a robot opens a new session: it is heard too
    fleet.update('r', { ...rover, host: '192.168.4.187' })
    heard = 0
    bridges.at(-1)!.connected()
    expect(heard).toBeGreaterThan(0)
    expect(fleet.onlineCount()).toBe(2)
    off()
    heard = 0
    bridges[0].disconnect()
    expect(heard).toBe(0)
  })

  it('starts once, and afresh after dispose', () => {
    const { fleet, bridges } = make([rover])
    fleet.start()
    fleet.start()
    expect(bridges).toHaveLength(1)
    fleet.dispose()
    fleet.start()
    expect(bridges).toHaveLength(2)
  })
})
