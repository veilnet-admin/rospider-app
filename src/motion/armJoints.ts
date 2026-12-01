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

type Zone = 'body' | 'legs' | 'floor'
type PointDepths = Record<Zone, number>
const POINTS = ['wrist', 'grip', 'tip'] as const
const ZONES: Zone[] = ['body', 'legs', 'floor']

// how far a point is inside each place it must not be (m); zero where clear
function pointDepths([x, y, z]: Vec3): PointDepths {
  const inBody = x >= BODY_BOX.xMin && x <= BODY_BOX.xMax && Math.abs(y) <= BODY_BOX.y && z <= BODY_BOX.top
  const inLegs = z < LEG_TOP && !(x >= FRONT_GAP.xMin && Math.abs(y) <= FRONT_GAP.y)
  return {
    body: inBody ? Math.min(x - BODY_BOX.xMin, BODY_BOX.xMax - x, BODY_BOX.y - Math.abs(y), BODY_BOX.top - z) : 0,
    // out by going up, or into the gap between the front legs
    legs: inLegs ? Math.min(LEG_TOP - z, Math.max(FRONT_GAP.xMin - x, Math.abs(y) - FRONT_GAP.y)) : 0,
    floor: z < FLOOR_MIN ? FLOOR_MIN - z : 0,
  }
}

// how far the wrist, gripper centre and tip are inside the body, the legs and the floor.
// (The elbow is left out: the shoulder's range never takes it below the shoulder, so it
// can reach none of them.)
export function depths(j: JointAngles): Record<(typeof POINTS)[number], PointDepths> {
  const p = armPoints(j)
  return { wrist: pointDepths(p.wrist), grip: pointDepths(p.grip), tip: pointDepths(p.tip) }
}

// all of it, summed: zero for a safe pose
export function intrusion(j: JointAngles) {
  const d = depths(j)
  return POINTS.reduce((sum, point) => sum + ZONES.reduce((s, zone) => s + d[point][zone], 0), 0)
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

// no point further into any place than it was: a clear point stays clear
function noDeeper(before: ReturnType<typeof depths>, after: ReturnType<typeof depths>) {
  return POINTS.every((point) => ZONES.every((zone) => after[point][zone] <= before[point][zone] + EPS))
}

// the furthest a move gets without going further in anywhere on its way: from a safe pose,
// short of the first unsafe one; from an unsafe pose, only as long as every point backs out
// or stays put
function furthestAlong(from: JointAngles, to: JointAngles) {
  let last = from
  let was = depths(from)
  for (const pose of along(from, to)) {
    const now = depths(pose)
    if (!noDeeper(was, now)) return last
    last = pose
    was = now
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

type Move = { from: JointAngles; to: JointAngles; start: number; end: number }

const lerp = (a: JointAngles, b: JointAngles, t: number) =>
  Object.fromEntries(KEYS.map((k) => [k, a[k] + (b[k] - a[k]) * t])) as JointAngles

// a long gap (the app in the background) counts for no more than this
const MAX_ELAPSE_MS = 5000

export class JointFollower {
  // where the wheels point
  target: JointAngles | null = null
  // where the arm has been told to go
  commanded: JointAngles | null = null
  // bumped when the follower moves the wheels itself (a hold), so the screen can show it
  version = 0
  private sent: Record<JointKey, number> | null = null
  // the follower's own clock (ms), run by its ticks: it keeps going while the arm is read afresh
  private clock = 0
  // the last move sent, to tell where the servos are part way along it
  private move: Move | null = null
  // a long move (Rest) still running: the wheels wait for it, through a fresh reading too
  private busyUntil = 0
  // the wall time (ms) the clock was last brought up to; 0 before the first time
  private wallAt = 0

  // where the arm is: read before the wheels move it. A move remembered as going somewhere
  // else is forgotten: the robot moved the arm meanwhile (its stop routine sets a pose)
  seed(at: JointAngles) {
    const move = this.move
    if (move && KEYS.some((k) => Math.abs(move.to[k] - at[k]) > DEG_PER_PULSE)) this.move = null
    this.target = { ...at }
    this.commanded = { ...at }
    this.sent = Object.fromEntries(KEYS.map((k) => [k, pulseOf(at[k])])) as Record<JointKey, number>
  }

  // the arm was sent to `at` by a move lasting `ms`: the wheels start from there once it is done
  settle(at: JointAngles, ms: number) {
    const from = this.commanded ? this.where() : at
    this.seed(at)
    this.move = { from, to: { ...at }, start: this.clock, end: this.clock + ms }
    this.busyUntil = this.clock + ms
  }

  // Rest pressed at wall time `nowMs`: back to the stowed pose over `ms`, checked from where
  // the servos are that moment. False, and nothing changed, when the way home would go
  // further into the body, the legs or the floor; the caller sends the move on true.
  rest(nowMs: number, ms: number) {
    if (!this.commanded) return false
    this.elapse(this.since(nowMs))
    if (!pathSafe(this.where(), HOME_ANGLES)) return false
    this.settle(HOME_ANGLES, ms)
    return true
  }

  // forget the arm: it is read afresh before the wheels move it again. A move still running
  // is remembered, so the wheels still wait for it and know where it has got to.
  clear() {
    this.target = null
    this.commanded = null
    this.sent = null
  }

  // stop where the arm has been told to go
  hold() {
    if (!this.commanded || !this.target) return
    if (KEYS.some((k) => this.target![k] !== this.commanded![k])) this.version += 1
    this.target = { ...this.commanded }
  }

  // STOP, or the link going: stop the servos where they have got to on a move still running
  // (a Rest takes 1.5 s), and the wheels with them; null when the arm is still
  halt(dtMs: number): FollowerMoves | null {
    this.elapse(dtMs)
    const move = this.move
    if (!move || this.clock >= move.end) {
      this.hold()
      return null
    }
    // even while the arm is being read afresh: the move runs on regardless
    const at = this.where()
    this.move = null
    this.busyUntil = 0
    this.seed(at)
    this.version += 1
    return { moves: JOINTS.map((j) => [j.servo, pulseOf(at[j.key])]), duration: MOVE_S }
  }

  // a wheel turned: the angle it may have, or null while the arm is unknown or busy
  setTarget(key: JointKey, deg: number) {
    if (!this.target || this.clock < this.busyUntil) return null
    const v = furthestSafe(this.target, key, deg)
    this.target = { ...this.target, [key]: v }
    return v
  }

  // one tick: the servos to move, as [id, pulse], and how long the move takes; null when
  // none need to
  tick(dtMs: number): FollowerMoves | null {
    this.elapse(dtMs)
    const { target, commanded, sent } = this
    if (!target || !commanded || !sent || this.clock < this.busyUntil) return null
    const maxStep = (MAX_DEG_PER_S * clampDt(dtMs)) / 1000
    const step = { ...commanded }
    for (const k of KEYS) step[k] = commanded[k] + clamp(target[k] - commanded[k], -maxStep, maxStep)
    // the servos go from where they have got to, straight to the new goal: check that way.
    // Joints chasing their wheels together can pass through a pose none of them ends in:
    // stop short of it, and the wheels with it.
    const from = this.where()
    const next = furthestAlong(from, step)
    if (next !== step) {
      this.target = { ...next }
      this.version += 1
    }
    this.commanded = next
    const moves: [number, number][] = []
    let largest = 0
    // nothing new to send: every servo carries on with the move it has
    if (JOINTS.every((j) => pulseOf(next[j.key]) === sent[j.key])) return null
    // else every servo still on its way is sent again with the rest, so all of them move
    // along the one timed, checked line
    for (const j of JOINTS) {
      const pulse = pulseOf(next[j.key])
      const travel = Math.abs(angleOf(pulse) - from[j.key])
      if (pulse === sent[j.key] && travel <= DEG_PER_PULSE / 2) continue
      moves.push([j.servo, pulse])
      largest = Math.max(largest, travel)
      sent[j.key] = pulse
    }
    // a late tick, or a servo still on its way, asks for a longer move, never a faster one
    const duration = Math.max(MOVE_S, largest / MAX_DEG_PER_S)
    this.move = { from, to: next, start: this.clock, end: this.clock + duration * 1000 }
    return { moves, duration }
  }

  // the wall time (ms) passed since this was last asked, for the next tick, halt or elapse;
  // the servos keep moving with or without ticks
  since(nowMs: number) {
    const dt = this.wallAt ? nowMs - this.wallAt : 0
    this.wallAt = nowMs
    return dt
  }

  // time passing without a tick: the wheels were off, and the servos kept moving
  elapse(dtMs: number) {
    this.clock += Math.min(Math.max(0, dtMs), MAX_ELAPSE_MS)
  }

  // where the servos are now, part way along a move or where they were told to go
  position(): JointAngles {
    return this.where()
  }

  // where the servos are: part way along the last move while it runs, else where they were told
  private where(): JointAngles {
    const move = this.move
    if (move && this.clock < move.end) return lerp(move.from, move.to, (this.clock - move.start) / (move.end - move.start))
    return { ...(this.commanded ?? move?.to ?? HOME_ANGLES) }
  }
}
