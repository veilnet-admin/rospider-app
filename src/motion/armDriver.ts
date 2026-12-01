import { ARM, pitchDegrees, type ArmPose, type ArmSolution } from '@/ros/commands'

import { ArmTarget, type ArmInput, type ArmSpeed, type Cylindrical } from './armTarget'
import { clampDt, shapeAxis } from './shaping'

// Moves the Spider's arm toward the app-held target, one tick at a time: reads
// where the arm is when it is first moved (and again after Rest or the controls
// being off), then asks the arm's solver for one target at a time and sends the
// servos to each answer. A tick that finds a request still out sends nothing; the
// next one sends the newest target.

// the shortest servo move; a move lasts as long as the target was moving since the
// request before it, so a slow answer does not speed the arm up (up to MAX_MOVE_S)
export const SERVO_MOVE_S = 0.2
const MAX_MOVE_S = 1
const REST_MOVE_S = 1.5

export type ArmRobot = {
  getArmPose(): Promise<ArmPose>
  solveArmPose(position: [number, number, number], pitchDeg: number): Promise<ArmSolution>
  setServos(positions: [number, number][], duration: number): boolean
}

const clampPulse = (v: number) => Math.round(Math.max(0, Math.min(1000, v)))

const wants = (i: ArmInput) => shapeAxis(i.reach) !== 0 || shapeAxis(i.turn) !== 0 || shapeAxis(i.lift) !== 0 || i.wrist !== 0

function cylindrical(pose: ArmPose['pose']): Cylindrical {
  const { x, y, z } = pose.position
  return { r: Math.hypot(x, y), yaw: Math.atan2(y, x), z, pitch: pitchDegrees(pose.orientation) }
}

export class ArmDriver {
  private arm = new ArmTarget()
  private inFlight = false
  private seeding = false
  private dirty = false
  // bumped by rest and deactivate, so an answer to a request made before is dropped
  private generation = 0
  // ms of ticks since the driver was made, the clock for the timings below
  private clock = 0
  // ms the target moved since the last request: the next move's duration
  private movingMs = 0
  private restUntil = -Infinity

  // `blocked` says the controls are off (STOP, a mode, a failing link): nothing is sent
  constructor(
    private readonly robot: ArmRobot,
    private readonly blocked: () => boolean = () => false
  ) {}

  target(): Cylindrical | null {
    return this.arm.target
  }

  tick(input: ArmInput, speed: ArmSpeed, dtMs: number) {
    this.clock += clampDt(dtMs)
    if (this.blocked()) return
    const arm = this.arm
    if (!arm.target) {
      // reading the arm while it stows would catch it mid-move
      if (wants(input) && this.clock >= this.restUntil) this.seed()
      return
    }
    const moved = arm.advance(input, speed, dtMs)
    if (moved) this.movingMs += clampDt(dtMs)
    this.dirty = moved || this.dirty
    if (!this.dirty || this.inFlight) return
    const position = arm.position()
    if (!position) return
    const asked = { ...arm.target }
    const duration = Math.min(MAX_MOVE_S, Math.max(SERVO_MOVE_S, this.movingMs / 1000))
    this.movingMs = 0
    this.dirty = false
    this.inFlight = true
    const generation = this.generation
    this.robot
      .solveArmPose(position, asked.pitch)
      .then((solution) => {
        if (generation !== this.generation) return
        if (this.blocked() || !solution.success || solution.pulse.length < 4) {
          arm.reject()
          return
        }
        const [p1, p2, p3, p4] = solution.pulse
        const sent = this.robot.setServos(
          [
            [ARM.joints[0], clampPulse(p1)],
            [ARM.joints[1], clampPulse(p2)],
            [ARM.joints[2], clampPulse(p3)],
            [ARM.joints[3], clampPulse(p4)],
          ],
          duration
        )
        if (!sent) {
          arm.reject()
          return
        }
        arm.accept(asked)
      })
      .catch(() => {
        if (generation === this.generation) arm.reject()
      })
      .finally(() => {
        if (generation === this.generation) this.inFlight = false
      })
  }

  // the robot's own stowed pose; the arm is read again once it has had time to get there
  rest() {
    this.forget()
    this.restUntil = this.clock + REST_MOVE_S * 1000
    this.robot.setServos(ARM.home, REST_MOVE_S)
  }

  // the controls are off (STOP, a lock, Walk, leaving the screen): drop what is in flight
  // and read the arm afresh next time, since something else may move it meanwhile
  deactivate() {
    this.forget()
  }

  private forget() {
    this.generation += 1
    this.inFlight = false
    this.seeding = false
    this.dirty = false
    this.movingMs = 0
    this.arm.clear()
  }

  private seed() {
    if (this.seeding) return
    this.seeding = true
    const generation = this.generation
    this.robot
      .getArmPose()
      .then((res) => {
        if (generation !== this.generation || !res.success) return
        this.arm.set(cylindrical(res.pose))
        this.movingMs = 0
      })
      .catch(() => {})
      .finally(() => {
        if (generation === this.generation) this.seeding = false
      })
  }
}
