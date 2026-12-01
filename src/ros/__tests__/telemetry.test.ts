import { BATTERY_WARN_MV, batteryReading, nearestObstacle } from '../telemetry'

describe('batteryReading', () => {
  it('shows volts to one decimal', () => {
    expect(batteryReading(11820)).toEqual({ label: '11.8 V', low: false })
  })

  it('warns from 10.5 V down', () => {
    expect(BATTERY_WARN_MV).toBe(10500)
    expect(batteryReading(10500).low).toBe(true)
    expect(batteryReading(10510).low).toBe(false)
  })

  it('shows a dash while unknown', () => {
    expect(batteryReading(null)).toEqual({ label: '—', low: false })
  })
})

describe('nearestObstacle', () => {
  const scan = (ranges: (number | null)[]) => ({
    angle_min: 0,
    angle_increment: (2 * Math.PI) / ranges.length,
    range_min: 0.05,
    range_max: 12,
    ranges,
  })

  it('finds the closest valid return and names its direction', () => {
    // 8 beams: 0 ahead, 2 left, 4 behind, 6 right
    expect(nearestObstacle(scan([3, 3, 0.4, 3, 3, 3, 3, 3]))).toEqual({ range: 0.4, direction: 'left' })
    expect(nearestObstacle(scan([3, 3, 3, 3, 3, 3, 0.36, 3]))).toEqual({ range: 0.36, direction: 'right' })
  })

  it('ignores missing and out-of-range returns', () => {
    expect(nearestObstacle(scan([null, 0.01, Infinity, 2, 30, 3, 3, 3]))).toEqual({ range: 2, direction: 'rear-left' })
  })

  it('has nothing to say without a scan', () => {
    expect(nearestObstacle(null)).toBeNull()
    expect(nearestObstacle(scan([null, null]))).toBeNull()
  })
})
