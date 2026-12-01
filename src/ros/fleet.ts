import { addRobot, removeRobot, updateRobot, type RobotDraft, type RobotEntry } from './fleetStore'
import type { BridgeLike } from './rosbridge'
import { RobotSession, type CarryOver } from './session'

// Every robot the tablet knows, each with its own live session. Plain
// TypeScript: FleetProvider holds one and screens read it with useSyncExternalStore.

type Deps = {
  load: () => RobotEntry[]
  save: (fleet: RobotEntry[]) => void
  makeBridge: () => BridgeLike
}

const newId = () => `${Date.now().toString(36)}-${Math.random().toString(36).slice(2, 8)}`

export class Fleet {
  private robots: RobotEntry[] = []
  private sessions = new Map<string, RobotSession>()
  private listeners = new Set<() => void>()
  private started = false

  // the saved robots are read at once, so the first screen already lists them
  constructor(private readonly deps: Deps) {
    this.robots = deps.load()
  }

  // open a session to every robot; again after dispose, it starts afresh
  start() {
    if (this.started) return
    this.started = true
    for (const entry of this.robots) this.open(entry)
    this.emit()
  }

  dispose() {
    this.started = false
    for (const session of this.sessions.values()) session.dispose()
    this.sessions.clear()
  }

  getRobots = () => this.robots

  subscribe = (listener: () => void) => {
    this.listeners.add(listener)
    return () => {
      this.listeners.delete(listener)
    }
  }

  // hears any robot's session change, sessions opened later included (the fleet starting,
  // an edit relinking a robot)
  subscribeSessions = (listener: () => void) => {
    let offs: (() => void)[] = []
    const attach = () => {
      offs.forEach((off) => off())
      offs = [...this.sessions.values()].map((session) => session.subscribe(listener))
    }
    attach()
    const offFleet = this.subscribe(() => {
      attach()
      listener()
    })
    return () => {
      offFleet()
      offs.forEach((off) => off())
    }
  }

  // how many robots are connected
  onlineCount = () => [...this.sessions.values()].filter((s) => s.getState().status === 'connected').length

  session(id: string): RobotSession | undefined {
    return this.sessions.get(id)
  }

  // sessions change before the list is saved and announced, so a listener never
  // finds a robot without its session, or with the one it replaced
  add(draft: RobotDraft): RobotEntry {
    const id = newId()
    const robots = addRobot(this.robots, draft, id)
    const entry = robots.find((r) => r.id === id)!
    this.open(entry)
    this.commit(robots)
    return entry
  }

  update(id: string, draft: RobotDraft) {
    const before = this.robots.find((r) => r.id === id)
    if (!before) return
    const robots = updateRobot(this.robots, id, draft)
    const after = robots.find((r) => r.id === id)!
    const session = this.sessions.get(id)
    const relink =
      before.type !== after.type ||
      before.host !== after.host ||
      before.bridgePort !== after.bridgePort ||
      before.videoPort !== after.videoPort
    if (relink || !session) {
      // a STOP holds across the new link, and so does a stop the robot has not heard yet,
      // its old session's last one included
      session?.dispose()
      this.open(after, session?.carryOver())
    } else {
      session.entry = after
    }
    this.commit(robots)
  }

  remove(id: string) {
    this.sessions.get(id)?.dispose()
    this.sessions.delete(id)
    this.commit(removeRobot(this.robots, id))
  }

  // STOP ALL: every robot stops, leaves its mode and locks until resumed; one that is
  // offline is told when its link comes back
  stopAll() {
    for (const session of this.sessions.values()) session.stop()
  }

  // the app went to the background: end every mode and motion, but stay ready
  pauseAll() {
    for (const session of this.sessions.values()) session.pause()
  }

  private open(entry: RobotEntry, carry?: CarryOver) {
    const session = new RobotSession(entry, this.deps.makeBridge, carry)
    this.sessions.set(entry.id, session)
    session.start()
  }

  private commit(robots: RobotEntry[]) {
    this.robots = robots
    this.deps.save(robots)
    this.emit()
  }

  private emit() {
    for (const listener of this.listeners) listener()
  }
}
