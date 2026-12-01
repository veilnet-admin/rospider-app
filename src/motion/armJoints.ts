import { ARM } from '@/ros/commands'

import { clampDt } from './shaping'

// The Spider's arm, joint by joint: each thumbwheel sets one servo's angle, and
// the arm follows it. There is no speed to tune: a joint goes where its wheel
// points, capped at a safe turning speed, and stops before a pose that would
// put the gripper into the robot's body, among its legs or into the floor.

export type JointKey = 'base' | 'shoulder' | 'elbow' | 'wrist' | 'roll'
// degrees from each servo's centre (pulse 500)
export type JointAngles = Record<JointKey, number>

// the arm's servos turn 240 deg over 1000 pulses
const DEG_PER_PULSE = 0.24
export const angleOf = (pulse: number) => (pulse - 500) * DEG_PER_PULSE
export const pulseOf = (deg: number) => Math.round(500 + deg / DEG_PER_PULSE)

// each joint's servo and the range the arm's own kinematics allow it (arm_kinematics
// transform.py): shoulder pulses 125-875, wrist 42-958, the others the full 0-1000
export const JOINTS: { key: JointKey; servo: number; label: string; min: number; max: number }[] = [
  { key: 'base', servo: 19, label: 'Base', min: -120, max: 120 },
  { key: 'shoulder', servo: 20, label: 'Shoulder', min: -90, max: 90 },
  { key: 'elbow', servo: 21, label: 'Elbow', min: -120, max: 120 },
  { key: 'wrist', servo: 22, label: 'Wrist', min: -109, max: 109 },
  { key: 'roll', servo: 23, label: 'Roll', min: -120, max: 120 },
]
const KEYS = JOINTS.map((j) => j.key)
const JOINT = Object.fromEntries(JOINTS.map((j) => [j.key, j])) as Record<JointKey, (typeof JOINTS)[number]>

// the stowed pose the robot's own routines use
export const HOME_ANGLES = Object.fromEntries(
  ARM.home.map(([servo, pulse]) => [JOINTS.find((j) => j.servo === servo)!.key, angleOf(pulse)])
) as JointAngles

// --- where the arm is -------------------------------------------------------

type Vec3 = [number, number, number]
type Mat = number[][]

// the arm's links (m), as its own kinematics have them: the shoulder sits 0.195 above the
// kinematics frame's origin, then two 0.08 links, and 0.16686 from the wrist to the tip
const SHOULDER_Z = 0.195
const UPPER_ARM = 0.08
const FOREARM = 0.08
const HAND = 0.16686
const GRIP_CENTRE = 0.08

const RAD = Math.PI / 180
const mul = (a: Mat, b: Mat) => a.map((row) => b[0].map((_, j) => row.reduce((sum, v, k) => sum + v * b[k][j], 0)))
// one modified Denavit-Hartenberg step
const link = (alphaDeg: number, a: number, theta: number): Mat => {
  const ca = Math.cos(alphaDeg * RAD)
  const sa = Math.sin(alphaDeg * RAD)
  const ct = Math.cos(theta)
  const st = Math.sin(theta)
  return [
    [ct, -st, 0, a],
    [st * ca, ct * ca, -sa, 0],
    [st * sa, ct * sa, ca, 0],
    [0, 0, 0, 1],
  ]
}

// the kinematics frame in the body's (URDF base_link): the arm's base is 0.065 forward of
// the body's centre and its shoulder 0.1256 above it
const BODY_X = 0.065
const BODY_Z = 0.1256 - SHOULDER_Z

// the elbow, wrist, gripper centre and tip, in the arm's kinematics frame or the body's
export function armPoints(j: JointAngles, frame: 'kinematics' | 'body' = 'body') {
  // servo angles to the kinematics' joint angles (transform.py's maps)
  const theta = [j.base, -90 - j.shoulder, -j.elbow, -90 - j.wrist, j.roll].map((d) => d * RAD)
  const chain: [number, number][] = [
    [0, 0],
    [-90, 0],
    [0, UPPER_ARM],
    [0, FOREARM],
    [-90, 0],
  ]
  let m: Mat = [
    [1, 0, 0, 0],
    [0, 1, 0, 0],
    [0, 0, 1, SHOULDER_Z],
    [0, 0, 0, 1],
  ]
  const origins: Vec3[] = []
  chain.forEach(([alpha, a], i) => {
    m = mul(m, link(alpha, a, theta[i]))
    origins.push([m[0][3], m[1][3], m[2][3]])
  })
  const along = (d: number): Vec3 => [m[0][3] + m[0][2] * d, m[1][3] + m[1][2] * d, m[2][3] + m[2][2] * d]
  const place = (p: Vec3): Vec3 => (frame === 'body' ? [p[0] + BODY_X, p[1], p[2] + BODY_Z] : p)
  return { elbow: place(origins[2]), wrist: place(origins[3]), grip: place(along(GRIP_CENTRE)), tip: place(along(HAND)) }
}

// --- where it may go --------------------------------------------------------
// In the body's frame (m). From the robot description: the body, lidar and head fit in
// the box; the legs fill the space beside and under it below LEG_TOP, except straight
// ahead between the front legs; the floor is 0.116 below the body's centre at the
// normal stance. To be checked on the robot and tuned.
const BODY_BOX = { xMin: -0.14, xMax: 0.16, y: 0.11, top: 0.1 }
const LEG_TOP = 0.03
const FRONT_GAP = { xMin: 0.16, y: 0.09 }
const FLOOR_MIN = -0.116 + 0.04

// how far a point is inside a place it must not be (m); zero when clear
function pointIntrusion([x, y, z]: Vec3) {
  let depth = 0
  if (z < FLOOR_MIN) depth += FLOOR_MIN - z
  if (x >= BODY_BOX.xMin && x <= BODY_BOX.xMax && Math.abs(y) <= BODY_BOX.y && z <= BODY_BOX.top) {
    depth += Math.min(x - BODY_BOX.xMin, BODY_BOX.xMax - x, BODY_BOX.y - Math.abs(y), BODY_BOX.top - z)
  }
  if (z < LEG_TOP && !(x >= FRONT_GAP.xMin && Math.abs(y) <= FRONT_GAP.y)) {
    // out by going up, or into the gap between the front legs
    depth += Math.min(LEG_TOP - z, Math.max(FRONT_GAP.xMin - x, Math.abs(y) - FRONT_GAP.y))
  }
  return depth
}

// how far the wrist, gripper and tip are inside the body, the legs or the floor, summed;
// zero for a safe pose. (The elbow is left out: the shoulder's range never takes it below
// the shoulder, so it can reach none of them.)
export function intrusion(j: JointAngles) {
  const p = armPoints(j)
  return pointIntrusion(p.wrist) + pointIntrusion(p.grip) + pointIntrusion(p.tip)
}

export const isSafe = (j: JointAngles) => intrusion(j) === 0

const STEP_DEG = 0.25
const clamp = (v: number, lo: number, hi: number) => Math.min(hi, Math.max(lo, v))
// a little slack for rounding, so a pose is not refused for going in by nothing
const EPS = 1e-9

// the poses a move passes through, no joint more than STEP_DEG apart; the servos move
// together, each at its own steady rate, so the way is a straight line in joint space
function along(from: JointAngles, to: JointAngles) {
  const span = Math.max(...KEYS.map((k) => Math.abs(to[k] - from[k])))
  const steps = Math.max(1, Math.ceil(span / STEP_DEG))
  const poses: JointAngles[] = []
  for (let i = 1; i <= steps; i++) {
    const t = i / steps
    poses.push(Object.fromEntries(KEYS.map((k) => [k, from[k] + (to[k] - from[k]) * t])) as JointAngles)
  }
  return poses
}

// the furthest a move gets without going further in anywhere on its way: from a safe pose,
// short of the first unsafe one; from an unsafe pose, only as long as it backs out
function furthestAlong(from: JointAngles, to: JointAngles) {
  let last = from
  let depth = intrusion(from)
  for (const pose of along(from, to)) {
    const next = intrusion(pose)
    if (next > depth + EPS) return last
    last = pose
    depth = next
  }
  return to
}

// a move that never goes further in on its way
export const pathSafe = (from: JointAngles, to: JointAngles) => furthestAlong(from, to) === to

// how far one joint can turn from `from` towards `to`: inside its range, and no further
// than a safe pose (or, from an unsafe one, than it keeps backing out)
export function furthestSafe(from: JointAngles, key: JointKey, to: number) {
  const goal = clamp(to, JOINT[key].min, JOINT[key].max)
  return furthestAlong(from, { ...from, [key]: goal })[key]
}

// --- following the wheels ---------------------------------------------------

// a flick of a wheel moves the arm no faster than this
export const MAX_DEG_PER_S = 180
// each move lasts a little longer than a tick, so a joint turning with its wheel never pauses
export const MOVE_S = 0.12

export type FollowerMoves = { moves: [number, number][]; duration: number }

export class JointFollower {
  // where the wheels point
  target: JointAngles | null = null
  // where the arm has been told to go
  commanded: JointAngles | null = null
  // bumped when the follower moves the wheels itself (a hold), so the screen can show it
  version = 0
  private sent: Record<JointKey, number> | null = null
  // a long move (Rest) still running: the wheels wait for it
  private busyMs = 0

  // where the arm is: read before the wheels move it
  seed(at: JointAngles) {
    this.target = { ...at }
    this.commanded = { ...at }
    this.sent = Object.fromEntries(KEYS.map((k) => [k, pulseOf(at[k])])) as Record<JointKey, number>
    this.busyMs = 0
  }

  // the arm was sent to `at` by a move lasting `ms`: the wheels start from there once it is done
  settle(at: JointAngles, ms: number) {
    this.seed(at)
    this.busyMs = ms
  }

  // forget the arm: it is read afresh before the wheels move it again
  clear() {
    this.target = null
    this.commanded = null
    this.sent = null
    this.busyMs = 0
  }

  // stop where the arm has been told to go
  hold() {
    if (!this.commanded || !this.target) return
    if (KEYS.some((k) => this.target![k] !== this.commanded![k])) this.version += 1
    this.target = { ...this.commanded }
  }

  // a wheel turned: the angle it may have, or null while the arm is unknown or busy
  setTarget(key: JointKey, deg: number) {
    if (!this.target || this.busyMs > 0) return null
    const v = furthestSafe(this.target, key, deg)
    this.target = { ...this.target, [key]: v }
    return v
  }

  // one tick: the servos to move, as [id, pulse], and how long the move takes; null when
  // none need to
  tick(dtMs: number): FollowerMoves | null {
    const { target, commanded, sent } = this
    if (!target || !commanded || !sent) return null
    const dt = clampDt(dtMs)
    if (this.busyMs > 0) {
      this.busyMs = Math.max(0, this.busyMs - dt)
      return null
    }
    const maxStep = (MAX_DEG_PER_S * dt) / 1000
    const step = { ...commanded }
    for (const k of KEYS) step[k] = commanded[k] + clamp(target[k] - commanded[k], -maxStep, maxStep)
    // joints chasing their wheels together can pass through a pose none of them ends in:
    // stop short of it, and the wheels with it
    const next = furthestAlong(commanded, step)
    if (next !== step) {
      this.target = { ...next }
      this.version += 1
    }
    this.commanded = next
    const moves: [number, number][] = []
    let largest = 0
    for (const j of JOINTS) {
      const pulse = pulseOf(next[j.key])
      if (pulse !== sent[j.key]) {
        moves.push([j.servo, pulse])
        largest = Math.max(largest, Math.abs(angleOf(pulse) - angleOf(sent[j.key])))
        sent[j.key] = pulse
      }
    }
    // a late tick asks for a longer move, never a faster one
    return moves.length ? { moves, duration: Math.max(MOVE_S, largest / MAX_DEG_PER_S) } : null
  }
}
