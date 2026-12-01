import { useCallback, useRef, useSyncExternalStore } from 'react'

import { useFleet, useRobots } from '@/ros/FleetProvider'
import type { SessionState } from '@/ros/session'

// every robot's session state, in fleet order, for summaries across the fleet
export function useAllSessionStates(): SessionState[] {
  const fleet = useFleet()
  const robots = useRobots()
  const cache = useRef<SessionState[]>([])

  const subscribe = useCallback(
    (listener: () => void) => {
      const offs = robots.map((r) => fleet.session(r.id)?.subscribe(listener))
      return () => offs.forEach((off) => off?.())
    },
    [fleet, robots]
  )

  const snapshot = useCallback(() => {
    const next = robots.map((r) => fleet.session(r.id)?.getState()).filter((s): s is SessionState => s !== undefined)
    const prev = cache.current
    if (next.length === prev.length && next.every((s, i) => s === prev[i])) return prev
    cache.current = next
    return next
  }, [fleet, robots])

  return useSyncExternalStore(subscribe, snapshot)
}
