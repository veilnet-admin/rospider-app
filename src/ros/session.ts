import type { RobotEntry } from './fleetStore'
import { PROFILES, type ModeDef, type Profile } from './profiles'
import { createRobot, type Robot } from './commands'
import type { BridgeStatus } from './rosbridge'

// One robot's live connection: its bridge, link health, battery, the mode it
// is running and whether it has been stopped. Plain TypeScript so screens read it
// with useSyncExternalStore and tests drive it with a fake bridge.

export type BridgeLike = {
  autoReconnect: boolean
  getStatus(): BridgeStatus
  onStatus(listener: (status: BridgeStatus) => void): () => void
  connect(url: string): void
  reconnect(): void
  disconnect(): void
  publish(topic: string, type: string, msg: object): boolean
  subscribe(topic: string, type: string, handler: (msg: any) => void, throttleMs?: number): () => void
  callService<T = any>(service: string, args?: object, timeoutMs?: number): Promise<T>
}

export type SessionState = {
  status: BridgeStatus
  // last rosbridge round trip in ms, null while unknown or unreachable
  rtt: number | null
  // false from a missed probe until the next answered one
  linkOk: boolean
  batteryMv: number | null
  // when the robot last answered a probe, ms since the epoch
  lastSeenAt: number | null
  activeMode: ModeDef | null
  // STOP was pressed; controls stay locked until resume
  stopped: boolean
  // how many times STOP has been pressed, so a screen can tell its work was cut off
  stops: number
}

// app modes exit on their own when they miss heartbeats for 5 s
const HEARTBEAT_MS = 2000
// round-trip probe; two misses in a row means the link is dead
const PING_MS = 3000
const PING_TIMEOUT_MS = 2500
const MISSES_BEFORE_RECONNECT = 2
const BATTERY_THROTTLE_MS = 2000

export class RobotSession {
  readonly bridge: BridgeLike
  readonly robot: Robot
  readonly profile: Profile
  entry: RobotEntry
  private state: SessionState = { status: 'idle', rtt: null, linkOk: true, batteryMv: null, lastSeenAt: null, activeMode: null, stopped: false, stops: 0 }
  private listeners = new Set<() => void>()
  private teardown: (() => void)[] = []
  private probeTimer: ReturnType<typeof setInterval> | null = null
  private heartbeatTimer: ReturnType<typeof setInterval> | null = null
  private misses = 0
  private disposed = false

  constructor(entry: RobotEntry, makeBridge: () => BridgeLike) {
    this.entry = entry
    this.profile = PROFILES[entry.type]
    this.bridge = makeBridge()
    this.robot = createRobot(this.bridge, this.profile)
  }

  getState = () => this.state

  subscribe = (listener: () => void) => {
    this.listeners.add(listener)
    return () => {
      this.listeners.delete(listener)
    }
  }

  start() {
    this.teardown.push(this.bridge.onStatus((status) => this.onStatus(status)))
    this.teardown.push(
      this.bridge.subscribe(
        this.profile.batteryTopic,
        'std_msgs/msg/UInt16',
        (msg: { data: number }) => this.set({ batteryMv: msg.data }),
        BATTERY_THROTTLE_MS
      )
    )
    this.bridge.autoReconnect = true
    this.bridge.connect(`ws://${this.entry.host}:${this.entry.bridgePort}`)
  }

  dispose() {
    this.disposed = true
    if (this.bridge.getStatus() === 'connected') this.robot.stopMotion()
    this.stopProbe()
    this.stopHeartbeat()
    for (const undo of this.teardown) undo()
    this.teardown = []
    this.bridge.disconnect()
    this.listeners.clear()
  }

  // a camera stream; `small` scales it to that width, keeping the camera's shape, at low quality
  videoUrl(topic: string, small?: { width: number; quality: number }) {
    const base = `http://${this.entry.host}:${this.entry.videoPort}/stream?topic=${topic}`
    if (!small) return base
    const { width, height } = this.profile.camera
    return `${base}&width=${small.width}&height=${Math.round((small.width * height) / width)}&quality=${small.quality}`
  }

  // stop moving without locking the controls: leaving a screen, the app going to the background
  halt() {
    if (this.bridge.getStatus() === 'connected') this.robot.stopMotion()
  }

  // STOP: halt everything, leave any mode, and lock the controls until resume
  stop() {
    this.robot.stopAll()
    const mode = this.state.activeMode
    if (mode) this.robot.exitMode(mode).catch(() => {})
    this.setMode(null)
    this.set({ stopped: true, stops: this.state.stops + 1 })
  }

  resume() {
    this.set({ stopped: false })
  }

  async enterMode(mode: ModeDef) {
    const current = this.state.activeMode
    if (current && current.id !== mode.id) await this.robot.exitMode(current).catch(() => {})
    this.robot.stopMotion()
    await this.robot.enterMode(mode)
    this.setMode(mode)
  }

  async exitMode() {
    const mode = this.state.activeMode
    this.setMode(null)
    if (mode) await this.robot.exitMode(mode).catch(() => {})
  }

  private set(patch: Partial<SessionState>) {
    if (this.disposed) return
    this.state = { ...this.state, ...patch }
    for (const listener of this.listeners) listener()
  }

  private onStatus(status: BridgeStatus) {
    this.set({ status })
    if (status === 'connected') {
      this.startProbe()
      if (this.state.activeMode) this.startHeartbeat()
    } else {
      this.stopProbe()
      this.stopHeartbeat()
      this.set({ rtt: null })
    }
  }

  private setMode(mode: ModeDef | null) {
    this.set({ activeMode: mode })
    this.stopHeartbeat()
    if (mode && this.state.status === 'connected') this.startHeartbeat()
  }

  private startProbe() {
    this.stopProbe()
    this.misses = 0
    this.probe()
    this.probeTimer = setInterval(() => this.probe(), PING_MS)
  }

  private stopProbe() {
    if (this.probeTimer) clearInterval(this.probeTimer)
    this.probeTimer = null
  }

  private probe() {
    const started = Date.now()
    this.robot
      .ping(PING_TIMEOUT_MS)
      .then(() => {
        if (this.disposed) return
        this.misses = 0
        const now = Date.now()
        this.set({ rtt: now - started, linkOk: true, lastSeenAt: now })
      })
      .catch(() => {
        if (this.disposed) return
        this.misses += 1
        // the robot may be moving on a link that is going: tell it to stop while it might still hear
        if (this.misses === 1) this.robot.stopMotion()
        this.set({ rtt: null, linkOk: false })
        if (this.misses >= MISSES_BEFORE_RECONNECT) this.bridge.reconnect()
      })
  }

  private startHeartbeat() {
    this.stopHeartbeat()
    const mode = this.state.activeMode
    if (!mode) return
    this.heartbeatTimer = setInterval(() => {
      this.robot.heartbeat(mode).catch(() => {})
    }, HEARTBEAT_MS)
  }

  private stopHeartbeat() {
    if (this.heartbeatTimer) clearInterval(this.heartbeatTimer)
    this.heartbeatTimer = null
  }
}
