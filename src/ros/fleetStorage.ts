import Storage from 'expo-sqlite/kv-store'

import { parseFleet, serializeFleet, type RobotEntry } from './fleetStore'

const KEY = 'fleet.robots'

export function loadFleet(): RobotEntry[] {
  try {
    return parseFleet(Storage.getItemSync(KEY))
  } catch {
    return []
  }
}

export function saveFleet(fleet: RobotEntry[]) {
  Storage.setItemSync(KEY, serializeFleet(fleet))
}
