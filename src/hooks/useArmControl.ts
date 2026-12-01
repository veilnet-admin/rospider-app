import { useEffect, useMemo, useRef, useState } from 'react'

import { ArmDriver } from '@/motion/armDriver'
import type { ArmInput, ArmSpeed } from '@/motion/armTarget'
import { ARM } from '@/ros/commands'
import { controlsBlocked, type RobotSession } from '@/ros/session'

// the arm loop: ten times a second
const ARM_TICK_MS = 100
const GRIP_MOVE_S = 0.4

const IDLE: ArmInput = { reach: 0, turn: 0, lift: 0, wrist: 0 }

// Runs the Spider's arm from the Arm-mode controls while `active`.
export function useArmControl(session: RobotSession, active: boolean, speed: ArmSpeed) {
  const { robot } = session
  const input = useRef<ArmInput>({ ...IDLE })
  // the driver checks the session itself, so a STOP stops it before the screen re-renders
  const driver = useMemo(() => new ArmDriver(robot, () => controlsBlocked(session.getState())), [robot, session])
  // which wrist buttons are held; the newest held one wins
  const wrist = useRef<{ up: boolean; down: boolean; last: -1 | 0 | 1 }>({ up: false, down: false, last: 0 })
  const speedRef = useRef(speed)
  // the gripper cannot be read, so its state is unknown until the first tap
  const [grip, setGrip] = useState<'open' | 'closed' | null>(null)

  useEffect(() => {
    speedRef.current = speed
  }, [speed])

  useEffect(() => {
    if (!active) return
    let last = performance.now()
    const timer = setInterval(() => {
      const now = performance.now()
      driver.tick(input.current, speedRef.current, now - last)
      last = now
    }, ARM_TICK_MS)
    return () => {
      clearInterval(timer)
      // a button unmounted while held never reports its release
      input.current = { ...IDLE }
      wrist.current = { up: false, down: false, last: 0 }
      driver.deactivate()
    }
  }, [active, driver])

  return {
    grip,
    setStick(x: number, y: number) {
      input.current = { ...input.current, turn: x, reach: y }
    },
    setLift(y: number) {
      input.current = { ...input.current, lift: y }
    },
    // the wrist moves while a button is held; with both held, the one pressed last wins
    setWrist(direction: -1 | 1, held: boolean) {
      const w = wrist.current
      if (direction === 1) w.up = held
      else w.down = held
      if (held) w.last = direction
      const value = w.up && w.down ? w.last : w.up ? 1 : w.down ? -1 : 0
      input.current = { ...input.current, wrist: value }
    },
    toggleGrip() {
      const next = grip === 'closed' ? 'open' : 'closed'
      setGrip(next)
      robot.setServos([[ARM.gripperId, next === 'open' ? ARM.gripperOpen : ARM.gripperClosed]], GRIP_MOVE_S)
    },
    rest() {
      input.current = { ...IDLE }
      wrist.current = { up: false, down: false, last: 0 }
      driver.rest()
    },
  }
}
