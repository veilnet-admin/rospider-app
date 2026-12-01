import { DriveShaper, shapeAxis, type DriveOutput } from '../shaping'

const limits = { vx: 0.2, vy: 0.2, wz: 0.5 }

describe('shapeAxis', () => {
  it('ignores a resting thumb inside the dead zone', () => {
    expect(shapeAxis(0.05)).toBe(0)
    expect(shapeAxis(-0.1)).toBe(0)
  })

  it('reaches full scale at the edge, symmetrically', () => {
    expect(shapeAxis(1)).toBeCloseTo(1)
    expect(shapeAxis(-1)).toBeCloseTo(-1)
  })

  it('starts gently past the dead zone and rises monotonically', () => {
    const samples = [0.2, 0.4, 0.6, 0.8, 1].map((v) => shapeAxis(v))
    for (let i = 1; i < samples.length; i++) expect(samples[i]).toBeGreaterThan(samples[i - 1])
    // fine control: half the throw gives well under half the speed
    expect(shapeAxis(0.5)).toBeLessThan(0.4)
  })
})

const run = (shaper: DriveShaper, stick: { x: number; y: number; turn: number }, ticks: number, dtMs: number) => {
  const out: DriveOutput[] = []
  for (let i = 0; i < ticks; i++) out.push(shaper.tick(stick, 1, dtMs))
  return out
}

describe('DriveShaper, stream style (rover)', () => {
  const make = () => new DriveShaper({ limits, style: 'stream', accel: { linear: 0.6, angular: 2 } })

  it('ramps up to the commanded speed instead of jumping', () => {
    const shaper = make()
    const first = shaper.tick({ x: 0, y: 1, turn: 0 }, 1, 100)
    expect(first?.kind).toBe('drive')
    if (first?.kind !== 'drive') return
    // 0.6 m/s² for 100 ms
    expect(first.cmd.vx).toBeCloseTo(0.06)
    const later = run(shaper, { x: 0, y: 1, turn: 0 }, 10, 100).at(-1)
    expect(later).toEqual({ kind: 'drive', cmd: { vx: 0.2, vy: 0, wz: 0 } })
  })

  it('keeps sending while moving, since the chassis holds the last command', () => {
    const shaper = make()
    const out = run(shaper, { x: 0, y: 1, turn: 0 }, 20, 100)
    expect(out.every((o) => o?.kind === 'drive')).toBe(true)
  })

  it('brakes faster than it accelerates, then sends a few zeros and goes quiet', () => {
    const shaper = make()
    run(shaper, { x: 0, y: 1, turn: 0 }, 20, 100)
    const out = run(shaper, { x: 0, y: 0, turn: 0 }, 10, 100)
    const vx = out.map((o) => (o?.kind === 'drive' ? o.cmd.vx : null))
    // 0.2 m/s at twice the acceleration: zero after two ticks
    expect(vx.slice(0, 2)).toEqual([expect.closeTo(0.08, 5), 0])
    expect(vx.filter((v) => v === 0)).toHaveLength(3)
    expect(out.slice(4)).toEqual(Array(6).fill(null))
  })

  it('maps the stick to the robot frame: right strafes to negative y, right turn is negative z', () => {
    const shaper = make()
    const out = run(shaper, { x: 1, y: 0, turn: 1 }, 20, 100).at(-1)
    expect(out).toEqual({ kind: 'drive', cmd: { vx: 0, vy: -0.2, wz: -0.5 } })
  })

  it('scales by the speed setting', () => {
    const shaper = make()
    let last: DriveOutput = null
    for (let i = 0; i < 20; i++) last = shaper.tick({ x: 0, y: 1, turn: 0 }, 0.5, 100)
    expect(last).toEqual({ kind: 'drive', cmd: { vx: 0.1, vy: 0, wz: 0 } })
  })
})

describe('DriveShaper, changes style (walker)', () => {
  const make = () => new DriveShaper({ limits, style: 'changes', minIntervalMs: 200 })

  it('sends a new command only when it changes by a whole step', () => {
    const shaper = make()
    const first = shaper.tick({ x: 0, y: 1, turn: 0 }, 1, 50)
    expect(first).toEqual({ kind: 'drive', cmd: { vx: 0.2, vy: 0, wz: 0 } })
    expect(run(shaper, { x: 0, y: 0.97, turn: 0 }, 10, 50)).toEqual(Array(10).fill(null))
  })

  it('holds a real change until the minimum interval has passed', () => {
    const shaper = make()
    shaper.tick({ x: 0, y: 1, turn: 0 }, 1, 50)
    const out = run(shaper, { x: 0, y: 0.6, turn: 0 }, 4, 50)
    expect(out.slice(0, 3)).toEqual([null, null, null])
    expect(out[3]?.kind).toBe('drive')
  })

  it('stops at once on release, even inside the interval, and only once', () => {
    const shaper = make()
    shaper.tick({ x: 0, y: 1, turn: 0 }, 1, 50)
    expect(shaper.tick({ x: 0, y: 0, turn: 0 }, 1, 50)).toEqual({ kind: 'stop' })
    expect(run(shaper, { x: 0, y: 0, turn: 0 }, 5, 50)).toEqual(Array(5).fill(null))
  })

  it('reset forgets the last command, so the next input is sent', () => {
    const shaper = make()
    shaper.tick({ x: 0, y: 1, turn: 0 }, 1, 50)
    shaper.reset()
    expect(shaper.tick({ x: 0, y: 1, turn: 0 }, 1, 50)?.kind).toBe('drive')
  })
})

describe('DriveShaper, bad clocks', () => {
  it('never runs a ramp backwards or skips it when the clock jumps', () => {
    const shaper = new DriveShaper({ limits, style: 'stream', accel: { linear: 0.5, angular: 1.5 } })
    const back = shaper.tick({ x: 0, y: 1, turn: 0 }, 1, -500)
    expect(back === null || (back.kind === 'drive' && back.cmd.vx >= 0)).toBe(true)
    const leap = shaper.tick({ x: 0, y: 1, turn: 0 }, 1, 5000)
    expect(leap?.kind).toBe('drive')
    if (leap?.kind !== 'drive') return
    // at most one long tick's worth of ramp
    expect(leap.cmd.vx).toBeLessThanOrEqual(0.5 * 0.2 + 1e-9)
  })
})

describe('DriveShaper, walker at lower speeds', () => {
  it('keeps four steps at every speed: a half push walks even at Slow', () => {
    const shaper = new DriveShaper({ limits, style: 'changes', minIntervalMs: 200 })
    const out = shaper.tick({ x: 0, y: 0.5, turn: 0 }, 0.25, 50)
    expect(out?.kind).toBe('drive')
    if (out?.kind !== 'drive') return
    expect(out.cmd.vx).toBeGreaterThan(0)
    expect(out.cmd.vx).toBeLessThan(0.2 * 0.25)
  })
})
