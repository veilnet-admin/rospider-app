import { useEffect, useMemo, useState } from 'react'

import { angleOf, HOME_ANGLES, JointFollower, JOINTS, type JointAngles, type JointKey } from '@/motion/armJoints'
import { ARM, type ServoStateList } from '@/ros/commands'
import { controlsBlocked, type RobotSession } from '@/ros/session'

// the arm loop: ten times a second
const ARM_TICK_MS = 100
// each move lasts a little longer than a tick, so a joint turning with its wheel never pauses
const MOVE_S = 0.12
const REST_MOVE_S = 1.5
const GRIP_MOVE_S = 0.4

// Runs the Spider's arm from its thumbwheels while `active`: each wheel sets one joint's angle.
export function useArmJoints(session: RobotSession, active: boolean) {
  const { robot, bridge } = session
  // cleared and read afresh each time the wheels come on, for whichever robot is on screen
  const [follower] = useState(() => new JointFollower())
  // each time the wheels come on is a new reading of the arm: angles read for an earlier
  // one are not shown
  const reading = useMemo(() => ({ session, active }), [session, active])
  // where the wheels point, for the reading they belong to
  const [read, setRead] = useState<{ reading: object; angles: JointAngles } | null>(null)
  const angles = read && read.reading === reading ? read.angles : null
  // the gripper cannot be read, so its state is unknown until the first tap
  const [grip, setGrip] = useState<'open' | 'closed' | null>(null)

  useEffect(() => {
    if (!active) return
    // read where the arm is each time the wheels come on: something else may have moved it
    follower.clear()
    let done = false
    const unsubscribe = bridge.subscribe(ARM.statesTopic, ARM.statesType, (msg: ServoStateList) => {
      if (done) return
      const at = new Map(msg.servo_state.map((s) => [s.id, s.position]))
      if (!JOINTS.every((j) => at.has(j.servo))) return
      done = true
      const angles = Object.fromEntries(JOINTS.map((j) => [j.key, angleOf(at.get(j.servo)!)])) as JointAngles
      follower.seed(angles)
      setRead({ reading, angles })
    })
    let last = performance.now()
    const timer = setInterval(() => {
      const now = performance.now()
      const dt = now - last
      last = now
      // a STOP or a failing link stops the arm where it was told to go
      if (controlsBlocked(session.getState())) {
        follower.hold()
        return
      }
      const moves = follower.tick(dt)
      if (moves) robot.setServos(moves, MOVE_S)
    }, ARM_TICK_MS)
    return () => {
      clearInterval(timer)
      unsubscribe()
      follower.hold()
    }
  }, [active, bridge, robot, session, follower, reading])

  return {
    angles,
    grip,
    // a wheel turned: the angle the joint takes, short of an unsafe pose
    turn(key: JointKey, deg: number) {
      const v = follower.setTarget(key, deg)
      if (v === null || !angles) return
      setRead({ reading, angles: { ...angles, [key]: v } })
    },
    toggleGrip() {
      const next = grip === 'closed' ? 'open' : 'closed'
      setGrip(next)
      robot.setServos([[ARM.gripperId, next === 'open' ? ARM.gripperOpen : ARM.gripperClosed]], GRIP_MOVE_S)
    },
    rest() {
      robot.setServos(ARM.home, REST_MOVE_S)
      follower.seed(HOME_ANGLES)
      setRead({ reading, angles: HOME_ANGLES })
    },
  }
}
