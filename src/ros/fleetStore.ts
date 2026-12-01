import { ROBOT_TYPES, type RobotType } from './profiles'

// The robots the tablet knows about. Pure list operations; fleetStorage.ts keeps the list.

export type RobotEntry = {
  id: string
  name: string
  type: RobotType
  host: string
  bridgePort: number
  videoPort: number
}

export type RobotDraft = Omit<RobotEntry, 'id'>

// what the add-robot card's fields hold
export type RobotForm = { name: string; type: RobotType; host: string; bridgePort: string; videoPort: string }

export type FormErrors = Partial<Record<'name' | 'host' | 'bridgePort' | 'videoPort', string>>

const NAME_MAX = 24
// an IPv4 address or a host name; no scheme, path or port
const HOST = /^(?=.{1,253}$)[A-Za-z0-9](?:[A-Za-z0-9-]{0,61}[A-Za-z0-9])?(?:\.[A-Za-z0-9](?:[A-Za-z0-9-]{0,61}[A-Za-z0-9])?)*$/

function port(value: string): number | null {
  if (!/^\d{1,5}$/.test(value.trim())) return null
  const n = Number(value.trim())
  return n >= 1 && n <= 65535 ? n : null
}

export function validateDraft(
  form: RobotForm,
  fleet: RobotEntry[],
  editingId?: string
): { ok: true; draft: RobotDraft } | { ok: false; errors: FormErrors } {
  const errors: FormErrors = {}
  const name = form.name.trim()
  const host = form.host.trim()
  const bridgePort = port(form.bridgePort)
  const videoPort = port(form.videoPort)

  if (!name) errors.name = 'Give it a name'
  else if (name.length > NAME_MAX) errors.name = `At most ${NAME_MAX} characters`
  if (!HOST.test(host)) errors.host = 'An address like 192.168.4.9'
  if (bridgePort === null) errors.bridgePort = 'A port from 1 to 65535'
  if (videoPort === null) errors.videoPort = 'A port from 1 to 65535'
  if (!errors.host && bridgePort !== null) {
    const taken = fleet.some((r) => r.id !== editingId && r.host === host && r.bridgePort === bridgePort)
    if (taken) errors.host = 'Already in the fleet'
  }

  if (Object.keys(errors).length > 0 || bridgePort === null || videoPort === null) return { ok: false, errors }
  return { ok: true, draft: { name, type: form.type, host, bridgePort, videoPort } }
}

export function addRobot(fleet: RobotEntry[], draft: RobotDraft, id: string): RobotEntry[] {
  return [...fleet, { id, ...draft }]
}

export function updateRobot(fleet: RobotEntry[], id: string, draft: RobotDraft): RobotEntry[] {
  return fleet.map((r) => (r.id === id ? { ...draft, id } : r))
}

export function removeRobot(fleet: RobotEntry[], id: string): RobotEntry[] {
  return fleet.filter((r) => r.id !== id)
}

export function serializeFleet(fleet: RobotEntry[]): string {
  return JSON.stringify(fleet)
}

function isEntry(value: unknown): value is RobotEntry {
  if (typeof value !== 'object' || value === null) return false
  const r = value as Record<string, unknown>
  return (
    typeof r.id === 'string' &&
    typeof r.name === 'string' &&
    typeof r.host === 'string' &&
    typeof r.type === 'string' &&
    (ROBOT_TYPES as string[]).includes(r.type) &&
    Number.isInteger(r.bridgePort) &&
    Number.isInteger(r.videoPort)
  )
}

// a stored list, keeping only well-formed entries; anything unreadable is an empty fleet
export function parseFleet(raw: string | null): RobotEntry[] {
  if (!raw) return []
  try {
    const value: unknown = JSON.parse(raw)
    return Array.isArray(value) ? value.filter(isEntry) : []
  } catch {
    return []
  }
}
