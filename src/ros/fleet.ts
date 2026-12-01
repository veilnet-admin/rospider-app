import { addRobot, removeRobot, updateRobot, type RobotDraft, type RobotEntry } from './fleetStore'
import { RobotSession, type BridgeLike } from './session'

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

  constructor(private readonly deps: Deps) {}

  // open a session to every saved robot
  start() {
    this.robots = this.deps.load()
    for (const entry of this.robots) this.open(entry)
    this.emit()
  }

  dispose() {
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

  session(id: string): RobotSession | undefined {
    return this.sessions.get(id)
  }

  add(draft: RobotDraft): RobotEntry {
    const id = newId()
    this.commit(addRobot(this.robots, draft, id))
    const entry = this.robots.find((r) => r.id === id)!
    this.open(entry)
    return entry
  }

  update(id: string, draft: RobotDraft) {
    const before = this.robots.find((r) => r.id === id)
    if (!before) return
    this.commit(updateRobot(this.robots, id, draft))
    const after = this.robots.find((r) => r.id === id)!
    const session = this.sessions.get(id)
    const relink =
      before.type !== after.type ||
      before.host !== after.host ||
      before.bridgePort !== after.bridgePort ||
      before.videoPort !== after.videoPort
    if (relink || !session) {
      session?.dispose()
      this.open(after)
    } else {
      session.entry = after
    }
  }

  remove(id: string) {
    this.sessions.get(id)?.dispose()
    this.sessions.delete(id)
    this.commit(removeRobot(this.robots, id))
  }

  // STOP ALL: every robot halts, leaves its mode and locks until resumed
  stopAll() {
    for (const session of this.sessions.values()) session.stop()
  }

  // the app went to the background: stop moving, but stay ready
  haltAll() {
    for (const session of this.sessions.values()) session.halt()
  }

  private open(entry: RobotEntry) {
    const session = new RobotSession(entry, this.deps.makeBridge)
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
