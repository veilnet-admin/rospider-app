import type { LaserScan } from './commands'

// Readings shared by the fleet cards and the control screens.

// both robots run 3S packs that need charging below 10 V; warn a little before
export const BATTERY_WARN_MV = 10500

export function batteryReading(mv: number | null): { label: string; low: boolean } {
  if (mv === null) return { label: '—', low: false }
  return { label: `${(mv / 1000).toFixed(1)} V`, low: mv <= BATTERY_WARN_MV }
}

// a return that is a real reading within `maxM`
const valid = (scan: LaserScan, r: number | null, maxM: number): r is number =>
  r !== null && Number.isFinite(r) && r >= scan.range_min && r <= Math.min(maxM, scan.range_max)

// each valid return within `maxM` in the robot's frame, seen from above: x to the right, y ahead (m)
export function scanPoints(scan: LaserScan | null, maxM: number): { r: number; x: number; y: number }[] {
  if (!scan) return []
  const points: { r: number; x: number; y: number }[] = []
  scan.ranges.forEach((r, i) => {
    if (!valid(scan, r, maxM)) return
    // laser frame: angle 0 ahead, positive to the left
    const a = scan.angle_min + i * scan.angle_increment
    points.push({ r, x: -r * Math.sin(a), y: r * Math.cos(a) })
  })
  return points
}

// an SVG path of dots for scan points, the robot at (cx, cy) facing up
export const scanPath = (points: { x: number; y: number }[], cx: number, cy: number, pxPerM: number) =>
  points.map((p) => `M${(cx + p.x * pxPerM).toFixed(1)} ${(cy - p.y * pxPerM).toFixed(1)}h0.01`).join('')

const DIRECTIONS = ['ahead', 'front-left', 'left', 'rear-left', 'behind', 'rear-right', 'right', 'front-right']

// closest valid return, with its bearing in words (laser frame: 0 ahead, positive to the left)
export function nearestObstacle(scan: LaserScan | null): { range: number; direction: string } | null {
  if (!scan) return null
  let range = Infinity
  let angle = 0
  for (let i = 0; i < scan.ranges.length; i++) {
    const r = scan.ranges[i]
    if (!valid(scan, r, Infinity)) continue
    if (r < range) {
      range = r
      angle = scan.angle_min + i * scan.angle_increment
    }
  }
  if (!Number.isFinite(range)) return null
  const sector = ((Math.round(angle / (Math.PI / 4)) % 8) + 8) % 8
  return { range, direction: DIRECTIONS[sector] }
}
