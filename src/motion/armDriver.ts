import { ARM, pitchDegrees, type ArmPose, type ArmSolution } from '@/ros/commands'

import { ArmTarget, type ArmInput, type ArmSpeed, type Cylindrical } from './armTarget'
import { DEADZONE } from './shaping'

// Moves the Spider's arm toward the app-held target, one tick at a time: reads
// where the arm is once, on its first move, then asks the arm's solver for one
// target at a time and sends the servos to each answer. A tick that finds a
// request still out sends nothing; the next one sends the newest target.

// each servo move lasts a little longer than the gap between them, so motion never pauses
export const SERVO_MOVE_S = 0.2
const REST_MOVE_S = 1.5

export type ArmRobot = {
  getArmPose(): Promise<ArmPose>
  solveArmPose(position: [number, number, number], pitchDeg: number): Promise<ArmSolution>
  setServos(positions: [number, number][], duration: number): boolean
}

const clampPulse = (v: number) => Math.round(Math.max(0, Math.min(1000, v)))

const wants = (i: ArmInput) =>
  Math.abs(i.reach) > DEADZONE || Math.abs(i.turn) > DEADZONE || Math.abs(i.lift) > DEADZONE || i.wrist !== 0

function cylindrical(pose: ArmPose['pose']): Cylindrical {
  const { x, y, z } = pose.position
  return { r: Math.hypot(x, y), yaw: Math.atan2(y, x), z, pitch: pitchDegrees(pose.orientation) }
}

export class ArmDriver {
  private arm = new ArmTarget()
  private inFlight = false
  private seeding = false
  private dirty = false
  // bumped by rest, so an answer to a request made before it is dropped
  private generation = 0

  constructor(private readonly robot: ArmRobot) {}

  target(): Cylindrical | null {
    return this.arm.target
  }

  tick(input: ArmInput, speed: ArmSpeed, dtMs: number) {
    const arm = this.arm
    if (!arm.target) {
      if (wants(input)) this.seed()
      return
    }
    this.dirty = arm.advance(input, speed, dtMs) || this.dirty
    if (!this.dirty || this.inFlight) return
    const position = arm.position()
    if (!position) return
    this.dirty = false
    this.inFlight = true
    const asked = this.generation
    this.robot
      .solveArmPose(position, arm.target.pitch)
      .then((solution) => {
        if (asked !== this.generation) return
        if (solution.success && solution.pulse.length >= 4) {
          const [p1, p2, p3, p4] = solution.pulse
          this.robot.setServos(
            [
              [ARM.joints[0], clampPulse(p1)],
              [ARM.joints[1], clampPulse(p2)],
              [ARM.joints[2], clampPulse(p3)],
              [ARM.joints[3], clampPulse(p4)],
            ],
            SERVO_MOVE_S
          )
          arm.accept()
        } else {
          arm.reject()
        }
      })
      .catch(() => {
        if (asked === this.generation) arm.reject()
      })
      .finally(() => {
        if (asked === this.generation) this.inFlight = false
      })
  }

  // the robot's own stowed pose; the arm is read again on its next move
  rest() {
    this.generation += 1
    this.inFlight = false
    this.dirty = false
    this.arm.clear()
    this.robot.setServos(ARM.home, REST_MOVE_S)
  }

  private seed() {
    if (this.seeding) return
    this.seeding = true
    const asked = this.generation
    this.robot
      .getArmPose()
      .then((res) => {
        if (asked === this.generation && res.success) this.arm.set(cylindrical(res.pose))
      })
      .catch(() => {})
      .finally(() => {
        this.seeding = false
      })
  }
}
