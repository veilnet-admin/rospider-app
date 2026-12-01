import { createContext, use, useEffect, useState, useSyncExternalStore, type ReactNode } from 'react'
import { AppState } from 'react-native'

import { Fleet } from './fleet'
import { loadFleet, saveFleet } from './fleetStorage'
import { RosBridge } from './rosbridge'
import type { RobotSession, SessionState } from './session'

const FleetContext = createContext<Fleet | null>(null)
const RobotContext = createContext<RobotSession | null>(null)

export const makeBridge = () => new RosBridge()

export function FleetProvider({ children }: { children: ReactNode }) {
  const [fleet] = useState(() => {
    const f = new Fleet({ load: loadFleet, save: saveFleet, makeBridge })
    f.start()
    return f
  })

  // a robot left moving while the tablet is away keeps going: stop them all
  useEffect(() => {
    const sub = AppState.addEventListener('change', (state) => {
      if (state !== 'active') fleet.haltAll()
    })
    return () => sub.remove()
  }, [fleet])

  return <FleetContext value={fleet}>{children}</FleetContext>
}

export function useFleet(): Fleet {
  const fleet = use(FleetContext)
  if (!fleet) throw new Error('useFleet must be used inside FleetProvider')
  return fleet
}

export function useRobots() {
  const fleet = useFleet()
  return useSyncExternalStore(fleet.subscribe, fleet.getRobots)
}

const IDLE: SessionState = { status: 'idle', rtt: null, linkOk: true, batteryMv: null, lastSeenAt: null, activeMode: null, stopped: false, stops: 0 }
const noop = () => () => {}

export function useSessionState(session: RobotSession | undefined): SessionState {
  return useSyncExternalStore(session?.subscribe ?? noop, session?.getState ?? (() => IDLE))
}

// the robot whose screens are open
export const RobotProvider = RobotContext

export function useRobot(): RobotSession {
  const session = use(RobotContext)
  if (!session) throw new Error('useRobot must be used inside a robot screen')
  return session
}

// latest message on a topic of one robot, throttled on the robot side; an empty topic subscribes to nothing
export function useTopic<T>(session: RobotSession | undefined, topic: string, type: string, throttleMs = 0): T | null {
  const key = session && topic ? `${session.entry.id}${topic}` : ''
  const [latest, setLatest] = useState<{ key: string; msg: T } | null>(null)
  useEffect(() => {
    if (!session || !topic) return
    return session.bridge.subscribe(topic, type, (msg) => setLatest({ key, msg: msg as T }), throttleMs)
  }, [session, key, topic, type, throttleMs])
  return latest && latest.key === key ? latest.msg : null
}
