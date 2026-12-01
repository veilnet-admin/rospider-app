import { clampDt, shapeAxis, slew } from './shaping'

// Where the Spider's gripper should be, held in the app and moved at steady
// rates by the controls. The arm is then told to go there; it is never asked
// where it is mid-move, so lag in its reports can no longer make it stall or
// overshoot.

// cylindrical, around the arm's base: reach r (m), yaw (rad, left-positive),
// height z (m), and the wrist's pitch (degrees)
export type Cylindrical = { r: number; yaw: number; z: number; pitch: number }

// reach and lift are [-1, 1], up/out-positive; turn is right-positive; wrist is held up, down or neither
export type ArmInput = { reach: number; turn: number; lift: number; wrist: -1 | 0 | 1 }

export type ArmSpeed = 'fine' | 'normal'

// top speeds: metres, radians and degrees per second
export const SPEEDS: Record<ArmSpeed, { linear: number; yaw: number; pitch: number }> = {
  fine: { linear: 0.03, yaw: 0.35, pitch: 25 },
  normal: { linear: 0.07, yaw: 0.8, pitch: 50 },
}

// a safety box; the arm's own solver refuses what it cannot reach inside it
export const WORKSPACE = {
  r: [0.05, 0.35],
  z: [-0.1, 0.35],
  yaw: [-1.5, 1.5],
  pitch: [-50, 50],
} as const satisfies Record<keyof Cylindrical, readonly [number, number]>

// time to reach full speed; stopping takes a quarter of it
const RAMP_S = 0.25
const STOP_FACTOR = 4

type Axis = keyof Cylindrical
const AXES: Axis[] = ['r', 'yaw', 'z', 'pitch']
const ZERO: Cylindrical = { r: 0, yaw: 0, z: 0, pitch: 0 }

const clamp = (v: number, lo: number, hi: number) => Math.min(hi, Math.max(lo, v))

export class ArmTarget {
  target: Cylindrical | null = null
  private velocity: Cylindrical = ZERO
  private lastGood: Cylindrical | null = null

  // where the arm is now, read once before it is moved
  set(at: Cylindrical) {
    this.target = { ...at }
    this.lastGood = { ...at }
    this.velocity = ZERO
  }

  // forget the target: the arm may have been moved by something else (Rest, or the
  // controls being off), so it is read afresh
  clear() {
    this.target = null
    this.lastGood = null
    this.velocity = ZERO
  }

  // one tick of the controls; true when the target moved
  advance(input: ArmInput, speed: ArmSpeed, dtMs: number): boolean {
    const target = this.target
    if (!target) return false
    const top = SPEEDS[speed]
    const dtS = clampDt(dtMs) / 1000
    const desired: Cylindrical = {
      r: shapeAxis(input.reach) * top.linear,
      yaw: -shapeAxis(input.turn) * top.yaw,
      z: shapeAxis(input.lift) * top.linear,
      pitch: input.wrist * top.pitch,
    }
    const maxFor: Cylindrical = { r: top.linear, yaw: top.yaw, z: top.linear, pitch: top.pitch }

    const velocity = { ...this.velocity }
    const next = { ...target }
    let moved = false
    for (const axis of AXES) {
      velocity[axis] = slew(velocity[axis], desired[axis], maxFor[axis] / RAMP_S, dtS, STOP_FACTOR)
      if (velocity[axis] === 0) continue
      // an arm read outside the box may only move back toward it, never jump to its edge
      const lo = Math.min(WORKSPACE[axis][0], target[axis])
      const hi = Math.max(WORKSPACE[axis][1], target[axis])
      const value = clamp(target[axis] + velocity[axis] * dtS, lo, hi)
      // at an edge: stop pushing on that axis
      if (value === lo || value === hi) velocity[axis] = 0
      if (value !== target[axis]) {
        next[axis] = value
        moved = true
      }
    }
    this.velocity = velocity
    this.target = next
    return moved
  }

  // the arm's solver could reach `solved`, a target this sent it (the target may have moved on since)
  accept(solved: Cylindrical) {
    this.lastGood = { ...solved }
  }

  // the arm's solver cannot reach the target sent: go back to the last one it could, and stop
  reject() {
    if (this.lastGood) this.target = { ...this.lastGood }
    this.velocity = ZERO
  }

  // the target in the arm's frame: x ahead, y to the left, z up (m)
  position(): [number, number, number] | null {
    const t = this.target
    if (!t) return null
    return [t.r * Math.cos(t.yaw), t.r * Math.sin(t.yaw), t.z]
  }
}
