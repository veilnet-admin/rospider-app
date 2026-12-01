import { useEffect, useRef, useState } from 'react'

import { ArmDriver } from '@/motion/armDriver'
import type { ArmInput, ArmSpeed } from '@/motion/armTarget'
import { ARM } from '@/ros/commands'
import type { RobotSession } from '@/ros/session'

// the arm loop: ten times a second
const ARM_TICK_MS = 100
const GRIP_MOVE_S = 0.4

const IDLE: ArmInput = { reach: 0, turn: 0, lift: 0, wrist: 0 }

// Runs the Spider's arm from the Arm-mode controls while `active`.
export function useArmControl(session: RobotSession, active: boolean, speed: ArmSpeed) {
  const { robot } = session
  const input = useRef<ArmInput>({ ...IDLE })
  const [driver] = useState(() => new ArmDriver(robot))
  const speedRef = useRef(speed)
  const [grip, setGrip] = useState<'open' | 'closed'>('open')

  useEffect(() => {
    speedRef.current = speed
  }, [speed])

  useEffect(() => {
    if (!active) return
    let last = Date.now()
    const timer = setInterval(() => {
      const now = Date.now()
      driver.tick(input.current, speedRef.current, now - last)
      last = now
    }, ARM_TICK_MS)
    return () => {
      clearInterval(timer)
      input.current = { ...IDLE }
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
    setWrist(direction: -1 | 0 | 1) {
      input.current = { ...input.current, wrist: direction }
    },
    toggleGrip() {
      const next = grip === 'open' ? 'closed' : 'open'
      setGrip(next)
      robot.setServos([[ARM.gripperId, next === 'open' ? ARM.gripperOpen : ARM.gripperClosed]], GRIP_MOVE_S)
    },
    rest() {
      input.current = { ...IDLE }
      driver.rest()
    },
  }
}
