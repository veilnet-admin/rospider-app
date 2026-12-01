import type { LaserScan } from './commands'

// Readings shared by the fleet cards and the control screens.

// both robots run 3S packs that need charging below 10 V; warn a little before
export const BATTERY_WARN_MV = 10500

export function batteryReading(mv: number | null): { label: string; low: boolean } {
  if (mv === null) return { label: '—', low: false }
  return { label: `${(mv / 1000).toFixed(1)} V`, low: mv <= BATTERY_WARN_MV }
}

const DIRECTIONS = ['ahead', 'front-left', 'left', 'rear-left', 'behind', 'rear-right', 'right', 'front-right']

// closest valid return, with its bearing in words (laser frame: 0 ahead, positive to the left)
export function nearestObstacle(scan: LaserScan | null): { range: number; direction: string } | null {
  if (!scan) return null
  let range = Infinity
  let angle = 0
  for (let i = 0; i < scan.ranges.length; i++) {
    const r = scan.ranges[i]
    if (r === null || !Number.isFinite(r) || r < scan.range_min || r > scan.range_max) continue
    if (r < range) {
      range = r
      angle = scan.angle_min + i * scan.angle_increment
    }
  }
  if (!Number.isFinite(range)) return null
  const sector = ((Math.round(angle / (Math.PI / 4)) % 8) + 8) % 8
  return { range, direction: DIRECTIONS[sector] }
}
