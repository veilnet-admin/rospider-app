import { useEffect, useMemo, useState } from 'react'

import { angleOf, HOME_ANGLES, JointFollower, JOINTS, pathSafe, type JointAngles, type JointKey } from '@/motion/armJoints'
import { ARM, type ServoStateList } from '@/ros/commands'
import { controlsBlocked, type RobotSession } from '@/ros/session'

// the arm loop: ten times a second
const ARM_TICK_MS = 100
const REST_MOVE_S = 1.5
const GRIP_MOVE_S = 0.4
// no reading of the arm by then: say so
const READ_TIMEOUT_MS = 3000

export type ArmNote = 'reading' | 'no-reading' | 'rest-blocked' | null

// Runs the Spider's arm from its thumbwheels while `active`: each wheel sets one joint's angle.
export function useArmJoints(session: RobotSession, active: boolean) {
  const { robot, bridge } = session
  // cleared and read afresh each time the wheels come on, for whichever robot is on screen
  const [follower] = useState(() => new JointFollower())
  // when the wheels last went off: the servos kept moving meanwhile
  const [offAt] = useState(() => ({ at: performance.now() }))
  // each time the wheels come on is a new reading of the arm: what belongs to an earlier
  // one is not shown
  const reading = useMemo(() => ({ session, active }), [session, active])
  // where the wheels point, for the reading they belong to
  const [read, setRead] = useState<{ reading: object; angles: JointAngles } | null>(null)
  const angles = read && read.reading === reading ? read.angles : null
  const [timedOut, setTimedOut] = useState<object | null>(null)
  const [restBlocked, setRestBlocked] = useState<object | null>(null)
  // the gripper cannot be read, so its state is unknown until the first tap; it belongs to one robot
  const [gripOf, setGripOf] = useState<{ session: RobotSession; grip: 'open' | 'closed' } | null>(null)
  const grip = gripOf && gripOf.session === session ? gripOf.grip : null

  // show where the follower has the wheels
  const show = () => {
    if (follower.target) setRead({ reading, angles: { ...follower.target } })
  }

  useEffect(() => {
    if (!active) return
    // read where the arm is each time the wheels come on: something else may have moved it
    follower.elapse(performance.now() - offAt.at)
    follower.clear()
    let done = false
    const unsubscribe = bridge.subscribe(ARM.statesTopic, ARM.statesType, (msg: ServoStateList) => {
      // a Rest pressed before the reading came already told the arm where it is going
      if (done || follower.target) return
      const at = new Map(msg.servo_state.map((s) => [s.id, s.position]))
      if (!JOINTS.every((j) => at.has(j.servo))) return
      done = true
      const angles = Object.fromEntries(JOINTS.map((j) => [j.key, angleOf(at.get(j.servo)!)])) as JointAngles
      follower.seed(angles)
      setRead({ reading, angles })
    })
    const timeout = setTimeout(() => {
      if (!follower.target) setTimedOut(reading)
    }, READ_TIMEOUT_MS)
    let last = performance.now()
    let version = follower.version
    const timer = setInterval(() => {
      const now = performance.now()
      const dt = now - last
      last = now
      // a STOP or a failing link stops the arm, part way along a Rest if it is on one
      if (controlsBlocked(session.getState())) {
        const out = follower.halt(dt)
        if (out) robot.setServos(out.moves, out.duration)
        return
      }
      const out = follower.tick(dt)
      if (out) robot.setServos(out.moves, out.duration)
      // the follower stopped the wheels short of an unsafe pose: show where
      if (follower.version !== version) {
        version = follower.version
        if (follower.target) setRead({ reading, angles: { ...follower.target } })
      }
    }, ARM_TICK_MS)
    return () => {
      clearTimeout(timeout)
      clearInterval(timer)
      unsubscribe()
      // the wheels went off: on a STOP or a failing link the arm stops where it has got to
      const now = performance.now()
      if (controlsBlocked(session.getState())) {
        const out = follower.halt(now - last)
        if (out) robot.setServos(out.moves, out.duration)
      } else {
        follower.elapse(now - last)
        follower.hold()
      }
      offAt.at = now
    }
  }, [active, bridge, robot, session, follower, reading, offAt])

  const note: ArmNote = angles
    ? restBlocked === reading
      ? 'rest-blocked'
      : null
    : timedOut === reading
      ? 'no-reading'
      : 'reading'

  return {
    angles,
    grip,
    note,
    // a wheel turned: the joint takes the angle, short of an unsafe pose
    turn(key: JointKey, deg: number) {
      if (follower.setTarget(key, deg) === null) return
      setRestBlocked(null)
      show()
    },
    toggleGrip() {
      const next = grip === 'closed' ? 'open' : 'closed'
      setGripOf({ session, grip: next })
      robot.setServos([[ARM.gripperId, next === 'open' ? ARM.gripperOpen : ARM.gripperClosed]], GRIP_MOVE_S)
    },
    // back to the stowed pose, unless the way there passes through the body or legs; the
    // wheels wait for the move
    rest() {
      if (!follower.commanded) return
      // the way the servos will go: from where they are now, part way along a move or not
      if (!pathSafe(follower.position(), HOME_ANGLES)) {
        setRestBlocked(reading)
        return
      }
      setRestBlocked(null)
      robot.setServos(ARM.home, REST_MOVE_S)
      follower.settle(HOME_ANGLES, REST_MOVE_S * 1000)
      show()
    },
  }
}
