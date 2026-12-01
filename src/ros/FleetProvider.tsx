import { createContext, use, useCallback, useEffect, useState, useSyncExternalStore, type ReactNode } from 'react'
import { AppState } from 'react-native'

import { Fleet } from './fleet'
import { loadFleet, saveFleet } from './fleetStorage'
import { RosBridge } from './rosbridge'
import { INITIAL_STATE, type RobotSession, type SessionState } from './session'

const FleetContext = createContext<Fleet | null>(null)
const RobotContext = createContext<RobotSession | null>(null)

export const makeBridge = () => new RosBridge()

export function FleetProvider({ children }: { children: ReactNode }) {
  const [fleet] = useState(() => new Fleet({ load: loadFleet, save: saveFleet, makeBridge }))

  useEffect(() => {
    fleet.start()
    return () => fleet.dispose()
  }, [fleet])

  // a robot left moving, or in a mode, while the tablet is away keeps going: end it
  useEffect(() => {
    const sub = AppState.addEventListener('change', (state) => {
      if (state !== 'active') fleet.pauseAll()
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

// a robot's current session: an edit that relinks it replaces the session
export function useSession(id: string): RobotSession | undefined {
  const fleet = useFleet()
  const get = useCallback(() => fleet.session(id), [fleet, id])
  return useSyncExternalStore(fleet.subscribe, get)
}

const noop = () => () => {}
const idle = () => INITIAL_STATE

export function useSessionState(session: RobotSession | undefined): SessionState {
  return useSyncExternalStore(session?.subscribe ?? noop, session?.getState ?? idle)
}

// how many robots are connected; changes only when that number does
export function useOnlineCount(): number {
  const fleet = useFleet()
  const robots = useRobots()
  const subscribe = useCallback(
    (listener: () => void) => {
      const offs = robots.map((r) => fleet.session(r.id)?.subscribe(listener))
      return () => offs.forEach((off) => off?.())
    },
    [fleet, robots]
  )
  const count = useCallback(
    () => robots.filter((r) => fleet.session(r.id)?.getState().status === 'connected').length,
    [fleet, robots]
  )
  return useSyncExternalStore(subscribe, count)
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
  const [latest, setLatest] = useState<{ session: RobotSession; topic: string; msg: T } | null>(null)
  useEffect(() => {
    if (!session || !topic) return
    return session.bridge.subscribe(topic, type, (msg) => setLatest({ session, topic, msg: msg as T }), throttleMs)
  }, [session, topic, type, throttleMs])
  return latest && latest.session === session && latest.topic === topic ? latest.msg : null
}
