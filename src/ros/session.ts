import { createRobot, type Robot } from './commands'
import type { RobotEntry } from './fleetStore'
import { PROFILES, type ModeDef, type Profile } from './profiles'
import type { BridgeLike, BridgeStatus } from './rosbridge'
import { VslamController, type VslamNativeLike } from './vslam'

// One robot's live connection: its bridge, link health, battery, the mode it
// is running and whether it has been stopped. Plain TypeScript so screens read it
// with useSyncExternalStore and tests drive it with a fake bridge.

export type SessionState = {
  status: BridgeStatus
  // last rosbridge round trip in ms, null while unknown or unreachable
  rtt: number | null
  // false from a missed probe, or a stand-down the robot may not have heard, until a probe
  // sent after both is answered
  linkOk: boolean
  batteryMv: number | null
  // when the robot last answered a probe, ms since the epoch
  lastSeenAt: number | null
  activeMode: ModeDef | null
  // STOP was pressed; controls stay locked until resume
  stopped: boolean
  // how many times everything was stood down (STOP, the app going to the background), so a
  // screen can tell its work was cut off
  cutoffs: number
}

export const INITIAL_STATE: SessionState = Object.freeze({
  status: 'idle',
  rtt: null,
  linkOk: true,
  batteryMv: null,
  lastSeenAt: null,
  activeMode: null,
  stopped: false,
  cutoffs: 0,
})

// a mode is driving, STOP was pressed, or the link is failing: the controls do nothing
export const controlsBlocked = (s: SessionState) => s.stopped || s.activeMode !== null || !s.linkOk || s.status !== 'connected'

// app modes exit on their own when they miss heartbeats for 5 s
const HEARTBEAT_MS = 2000
const MODE_TIMEOUT_MS = 5000
// round-trip probe; two misses in a row means the link is dead
const PING_MS = 3000
const PING_TIMEOUT_MS = 2500
const MISSES_BEFORE_RECONNECT = 2
const BATTERY_THROTTLE_MS = 2000

// the fleet cards, the add card and the other-camera window stream small and light
export const SMALL_STREAM = { width: 320, quality: 40 }

export const bridgeUrl = (target: { host: string; bridgePort: number }) => `ws://${target.host}:${target.bridgePort}`

// a camera stream; `small` scales it to that width, keeping the camera's shape, at low quality
export function streamUrl(
  target: { host: string; videoPort: number },
  topic: string,
  camera: { width: number; height: number },
  small?: { width: number; quality: number }
) {
  const base = `http://${target.host}:${target.videoPort}/stream?topic=${topic}`
  if (!small) return base
  return `${base}&width=${small.width}&height=${Math.round((small.width * camera.height) / camera.width)}&quality=${small.quality}`
}

export type CarryOver = { stopped?: boolean; pendingStop?: boolean; pendingExits?: ModeDef[]; vslamNative?: VslamNativeLike }

export class RobotSession {
  readonly bridge: BridgeLike
  readonly robot: Robot
  readonly profile: Profile
  readonly vslam: VslamController
  entry: RobotEntry
  private state: SessionState
  private listeners = new Set<() => void>()
  private teardown: (() => void)[] = []
  private probeTimer: ReturnType<typeof setInterval> | null = null
  private heartbeatTimer: ReturnType<typeof setInterval> | null = null
  private misses = 0
  // bumped whenever the probe restarts, so an answer to an older probe is ignored
  private probeGeneration = 0
  // when the last answered heartbeat was sent, ms since the epoch: the robot heard it no
  // earlier, so a mode is never thought alive longer than it is
  private lastBeatAt = 0
  // a stand-down the robot could not hear: its full stop is sent when the link is back
  private pendingStop = false
  // modes stood down while the robot could not hear it: told to exit when the link is back
  private pendingExits: ModeDef[] = []
  // bumped by every stand-down the robot may not hear: an answer to a probe sent before it
  // says nothing of it, so only a later probe's answer settles what is owed
  private owedSince = 0
  private disposed = false

  // `options` carries over what a replaced session for the same robot still owed it (carryOver)
  constructor(entry: RobotEntry, makeBridge: () => BridgeLike, options: CarryOver = {}) {
    this.entry = entry
    this.profile = PROFILES[entry.type]
    this.bridge = makeBridge()
    this.robot = createRobot(this.bridge, this.profile)
    this.vslam = new VslamController(entry, this.profile, options.vslamNative)
    this.state = { ...INITIAL_STATE, stopped: options.stopped ?? false }
    this.pendingStop = options.pendingStop ?? false
    this.pendingExits = [...(options.pendingExits ?? [])]
  }

  // what a session replacing this one must keep: a STOP, and what the robot has not heard
  carryOver(): CarryOver {
    return { stopped: this.state.stopped, pendingStop: this.pendingStop, pendingExits: [...this.pendingExits] }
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
        (msg: { data: number }) => {
          if (msg.data !== this.state.batteryMv) this.set({ batteryMv: msg.data })
        },
        BATTERY_THROTTLE_MS
      )
    )
    this.bridge.autoReconnect = true
    this.bridge.connect(bridgeUrl(this.entry))
  }

  // the robot is leaving the app (removed, or replaced by an edit): stop everything it is doing
  dispose() {
    this.standDown()
    this.vslam.dispose()
    this.stopProbe()
    this.stopHeartbeat()
    for (const undo of this.teardown) undo()
    this.teardown = []
    this.set({ status: 'idle', activeMode: null })
    this.disposed = true
    this.listeners.clear()
    this.bridge.disconnect()
  }

  videoUrl(topic: string, small?: { width: number; quality: number }) {
    return streamUrl(this.entry, topic, this.profile.camera, small)
  }

  // a screen that drove the robot is closing: stop manual motion. A running mode is
  // left alone, since the mode, not the screen, is driving.
  halt() {
    if (this.bridge.getStatus() === 'connected' && !this.state.activeMode) this.robot.stopMotion()
  }

  // the app went to the background: end modes, action groups and motion, but stay unlocked
  pause() {
    this.standDown()
    this.vslam.pause()
  }

  // STOP: end everything and lock the controls until resume. While stopped, the stop is
  // sent again on every reconnect, with the exit of a mode the robot could not hear.
  stop() {
    this.standDown()
    this.set({ stopped: true })
  }

  resume() {
    this.set({ stopped: false })
  }

  async enterMode(mode: ModeDef) {
    if (this.state.stopped) throw new Error('Stopped: resume first')
    // on a failing link the start may be lost, and a stop or exit still owed could land after
    // it; the link only counts as healthy once nothing is owed
    if (this.state.status !== 'connected' || !this.state.linkOk) throw new Error('The link to the robot is failing')
    // a stand-down (STOP, the app leaving, the robot leaving the fleet) while this awaits cuts it off
    const cutoffs = this.state.cutoffs
    const cutOff = () => this.disposed || this.state.cutoffs !== cutoffs
    const current = this.state.activeMode
    if (current && current.id !== mode.id) await this.exitMode()
    if (cutOff()) throw new Error('Stopped before the mode started')
    this.robot.stopMotion()
    const sentAt = Date.now()
    await this.robot.enterMode(mode)
    if (cutOff()) {
      this.robot.exitMode(mode).catch(() => {})
      throw new Error('Stopped while the mode was starting')
    }
    this.lastBeatAt = sentAt
    this.setMode(mode)
  }

  async exitMode() {
    const mode = this.state.activeMode
    this.setMode(null)
    if (mode) await this.robot.exitMode(mode).catch(() => {})
  }

  // stop everything the robot is doing: motion, an action group, a mode
  private standDown() {
    const mode = this.state.activeMode
    this.robot.stopAll()
    // offline, or on a link that stopped answering though its socket is open: the robot may
    // not hear this, so it is sent again once the robot answers
    if (this.state.status !== 'connected' || !this.state.linkOk) {
      this.owedSince += 1
      this.pendingStop = true
      if (mode) this.pendingExits.push(mode)
    }
    void this.exitMode()
    this.set({ cutoffs: this.state.cutoffs + 1 })
  }

  // the full stop the robot may have missed
  private sendOwed() {
    this.robot.stopAll()
    this.pendingStop = false
  }

  // modes the robot was told to leave while it could not hear; not one entered since
  private sendOwedExits() {
    const active = this.state.activeMode?.id
    for (const mode of this.pendingExits) if (mode.id !== active) this.robot.exitMode(mode).catch(() => {})
    this.pendingExits = []
  }

  private set(patch: Partial<SessionState>) {
    if (this.disposed) return
    this.state = { ...this.state, ...patch }
    for (const listener of this.listeners) listener()
  }

  private onStatus(status: BridgeStatus) {
    if (this.disposed) return
    if (status !== 'connected') {
      this.stopProbe()
      this.stopHeartbeat()
      this.set({ status, rtt: null })
      return
    }

    // a mode the robot ended on its own: it heard no heartbeat for its timeout
    if (this.state.activeMode && Date.now() - this.lastBeatAt >= MODE_TIMEOUT_MS) void this.exitMode()
    // the robot may still be moving on a command from before the link went down, and a
    // STOP pressed meanwhile never reached it
    if (this.state.stopped || this.pendingStop) this.sendOwed()
    else if (!this.state.activeMode) this.robot.stopMotion()
    this.sendOwedExits()

    this.set({ status })
    this.startProbe()
    if (this.state.activeMode) this.startHeartbeat()
  }

  private setMode(mode: ModeDef | null) {
    if (this.disposed) return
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
    this.probeGeneration += 1
    if (this.probeTimer) clearInterval(this.probeTimer)
    this.probeTimer = null
  }

  private probe() {
    const started = Date.now()
    const generation = this.probeGeneration
    const owedSince = this.owedSince
    this.robot
      .ping(PING_TIMEOUT_MS)
      .then(() => {
        if (this.disposed || generation !== this.probeGeneration) return
        this.misses = 0
        // an answer to a probe sent before a stand-down says nothing of it: the link stays
        // failing, and the controls locked, until a probe sent after it answers
        if (owedSince !== this.owedSince) {
          this.set({ lastSeenAt: Date.now() })
          return
        }
        // the link came back without a redial: resend what was said while it failed
        if (this.pendingStop) this.sendOwed()
        this.sendOwedExits()
        const now = Date.now()
        this.set({ rtt: now - started, linkOk: true, lastSeenAt: now })
      })
      .catch(() => {
        if (this.disposed || generation !== this.probeGeneration) return
        this.misses += 1
        // the robot may be moving on a link that is going: tell it to stop while it might still hear
        if (this.misses === 1 && !this.state.activeMode) this.robot.stopMotion()
        this.set({ rtt: null, linkOk: false })
        if (this.misses >= MISSES_BEFORE_RECONNECT) this.bridge.reconnect()
      })
  }

  private startHeartbeat() {
    this.stopHeartbeat()
    const mode = this.state.activeMode
    if (!mode || this.disposed) return
    const beat = () => {
      const sentAt = Date.now()
      this.robot
        .heartbeat(mode)
        .then(() => {
          this.lastBeatAt = Math.max(this.lastBeatAt, sentAt)
        })
        .catch(() => {})
    }
    beat()
    this.heartbeatTimer = setInterval(beat, HEARTBEAT_MS)
  }

  private stopHeartbeat() {
    if (this.heartbeatTimer) clearInterval(this.heartbeatTimer)
    this.heartbeatTimer = null
  }
}
