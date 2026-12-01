// Turns stick positions into velocity commands that are gentle on the robot:
// a dead zone and an expo curve for fine control near centre, then either a
// ramped stream (a rover's chassis holds the last command) or a few
// well-spaced changes (each new command restarts a walker's gait).

export type Stick = {
  // right-positive, [-1, 1]
  x: number
  // up-positive, [-1, 1]
  y: number
  // right-positive, [-1, 1]
  turn: number
}

export type Command = { vx: number; vy: number; wz: number }

export type DriveOutput = { kind: 'drive'; cmd: Command } | { kind: 'stop' } | null

const DEADZONE = 0.12
const EXPO = 0.4

export const ZERO: Command = Object.freeze({ vx: 0, vy: 0, wz: 0 })
// zero commands a rover is sent after it settles, in case one is lost
const STOP_REPEATS = 3
// a walker's speeds snap to quarters of its range at the speed set
const WALK_LEVELS = 4
// a tick longer than this (a stalled JS thread) is treated as this long, and a clock
// that runs backwards as no time at all, so a ramp is never skipped or reversed
const MAX_TICK_MS = 200

export const clampDt = (dtMs: number) => Math.min(MAX_TICK_MS, Math.max(0, dtMs))

const round3 = (v: number) => Math.round(v * 1000) / 1000 || 0

// dead zone, then a cubic blend: half the throw gives under a third of the speed
export function shapeAxis(v: number, deadzone = DEADZONE, expo = EXPO): number {
  const magnitude = Math.min(1, Math.abs(v))
  if (magnitude <= deadzone) return 0
  const t = (magnitude - deadzone) / (1 - deadzone)
  return Math.sign(v) * ((1 - expo) * t + expo * t * t * t)
}

// moves `current` toward `target` by at most `rate` per second, braking `brake` times faster
export function slew(current: number, target: number, rate: number, dtS: number, brake = 2): number {
  const braking = current !== 0 && (Math.abs(target) < Math.abs(current) || Math.sign(target) !== Math.sign(current))
  const step = rate * (braking ? brake : 1) * dtS
  if (Math.abs(target - current) <= step) return target
  return current + Math.sign(target - current) * step
}

export const sameCommand = (a: Command, b: Command) => a.vx === b.vx && a.vy === b.vy && a.wz === b.wz
const isZero = (c: Command) => sameCommand(c, ZERO)

type Limits = { vx: number; vy: number; wz: number }
type StreamOptions = { limits: Limits; style: 'stream'; accel: { linear: number; angular: number } }
type ChangesOptions = { limits: Limits; style: 'changes'; minIntervalMs: number }

export class DriveShaper {
  // what the robot was last told, for the readout
  current: Command = ZERO
  private clock = 0
  private lastSentAt = -Infinity
  private lastSent: Command | null = ZERO
  private zerosLeft = 0

  constructor(private readonly options: StreamOptions | ChangesOptions) {}

  // forget what was sent, so the next tick sends whatever the stick says
  reset() {
    this.current = ZERO
    this.lastSent = null
    this.lastSentAt = -Infinity
    this.zerosLeft = 0
  }

  // one control tick: the stick now, the speed setting (0..1), and the time since the last tick
  tick(stick: Stick, scale: number, dtMs: number): DriveOutput {
    const dt = clampDt(dtMs)
    this.clock += dt
    // robot frame: x ahead, y to the left, z counter-clockwise
    const shaped: Command = { vx: shapeAxis(stick.y), vy: -shapeAxis(stick.x), wz: -shapeAxis(stick.turn) }
    return this.options.style === 'stream' ? this.stream(this.options, shaped, scale, dt) : this.changes(this.options, shaped, scale)
  }

  private stream({ limits, accel }: StreamOptions, shaped: Command, scale: number, dtMs: number): DriveOutput {
    const dtS = dtMs / 1000
    const next: Command = {
      vx: round3(slew(this.current.vx, shaped.vx * limits.vx * scale, accel.linear, dtS)),
      vy: round3(slew(this.current.vy, shaped.vy * limits.vy * scale, accel.linear, dtS)),
      wz: round3(slew(this.current.wz, shaped.wz * limits.wz * scale, accel.angular, dtS)),
    }
    this.current = next
    if (!isZero(next)) {
      this.zerosLeft = STOP_REPEATS
      return { kind: 'drive', cmd: next }
    }
    if (this.zerosLeft > 0) {
      this.zerosLeft -= 1
      return { kind: 'drive', cmd: next }
    }
    return null
  }

  private changes({ limits, minIntervalMs }: ChangesOptions, shaped: Command, scale: number): DriveOutput {
    const snap = (v: number, limit: number) => round3((Math.round(v * WALK_LEVELS) / WALK_LEVELS) * limit * scale)
    const next: Command = { vx: snap(shaped.vx, limits.vx), vy: snap(shaped.vy, limits.vy), wz: snap(shaped.wz, limits.wz) }
    if (this.lastSent && sameCommand(next, this.lastSent)) return null
    if (isZero(next)) {
      this.lastSent = ZERO
      this.lastSentAt = this.clock
      this.current = ZERO
      return { kind: 'stop' }
    }
    if (this.clock - this.lastSentAt < minIntervalMs) return null
    this.lastSent = next
    this.lastSentAt = this.clock
    this.current = next
    return { kind: 'drive', cmd: next }
  }
}
