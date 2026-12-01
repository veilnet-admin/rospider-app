import { ArmTarget, SPEEDS, WORKSPACE } from '../armTarget'

const seed = { r: 0.15, yaw: 0, z: 0.1, pitch: 0 }
const idle = { reach: 0, turn: 0, lift: 0, wrist: 0 } as const

const hold = (arm: ArmTarget, input: Parameters<ArmTarget['advance']>[0], ms: number, speed: 'fine' | 'normal' = 'normal') => {
  for (let t = 0; t < ms; t += 50) arm.advance(input, speed, 50)
}

describe('ArmTarget', () => {
  it('does nothing until it knows where the arm is', () => {
    const arm = new ArmTarget()
    expect(arm.advance({ ...idle, reach: 1 }, 'normal', 50)).toBe(false)
    expect(arm.target).toBeNull()
  })

  it('holds still with the controls at rest', () => {
    const arm = new ArmTarget()
    arm.set(seed)
    expect(arm.advance(idle, 'normal', 50)).toBe(false)
    expect(arm.target).toEqual(seed)
  })

  it('eases into motion and then moves at the set rate', () => {
    const arm = new ArmTarget()
    arm.set(seed)
    arm.advance({ ...idle, reach: 1 }, 'normal', 50)
    const firstStep = arm.target!.r - seed.r
    // gentler than full speed on the first tick
    expect(firstStep).toBeGreaterThan(0)
    expect(firstStep).toBeLessThan(SPEEDS.normal.linear * 0.05)
    hold(arm, { ...idle, reach: 1 }, 1000)
    const perSecond = arm.target!.r - seed.r
    expect(perSecond).toBeGreaterThan(SPEEDS.normal.linear * 0.75)
    expect(perSecond).toBeLessThanOrEqual(SPEEDS.normal.linear * 1.05)
  })

  it('stops almost at once on release: no drift, no overshoot', () => {
    const arm = new ArmTarget()
    arm.set(seed)
    hold(arm, { ...idle, lift: 1 }, 1000)
    const atRelease = arm.target!.z
    hold(arm, idle, 1000)
    expect(arm.target!.z - atRelease).toBeLessThan(0.003)
    expect(arm.advance(idle, 'normal', 50)).toBe(false)
  })

  it('moves slower in fine mode', () => {
    const fine = new ArmTarget()
    const normal = new ArmTarget()
    fine.set(seed)
    normal.set(seed)
    hold(fine, { ...idle, turn: 1 }, 1000, 'fine')
    hold(normal, { ...idle, turn: 1 }, 1000, 'normal')
    expect(Math.abs(fine.target!.yaw)).toBeLessThan(Math.abs(normal.target!.yaw) * 0.6)
  })

  it('turns right for a right push', () => {
    const arm = new ArmTarget()
    arm.set(seed)
    hold(arm, { ...idle, turn: 1 }, 500)
    expect(arm.target!.yaw).toBeLessThan(0)
  })

  it('stays inside the workspace', () => {
    const arm = new ArmTarget()
    arm.set(seed)
    hold(arm, { ...idle, reach: 1, lift: 1 }, 20000)
    expect(arm.target!.r).toBe(WORKSPACE.r[1])
    expect(arm.target!.z).toBe(WORKSPACE.z[1])
  })

  it('falls back to the last reachable target when the arm cannot get there', () => {
    const arm = new ArmTarget()
    arm.set(seed)
    hold(arm, { ...idle, reach: 1 }, 300)
    const good = { ...arm.target! }
    arm.accept(good)
    hold(arm, { ...idle, reach: 1 }, 300)
    arm.reject()
    expect(arm.target).toEqual(good)
    // and does not keep pushing at speed into the limit
    arm.advance({ ...idle, reach: 1 }, 'normal', 50)
    expect(arm.target!.r - good.r).toBeLessThan(SPEEDS.normal.linear * 0.05)
  })

  it('converts the target to a position in front of the robot', () => {
    const arm = new ArmTarget()
    arm.set({ r: 0.2, yaw: Math.PI / 2, z: 0.05, pitch: -10 })
    const [x, y, z] = arm.position()!
    expect(x).toBeCloseTo(0)
    expect(y).toBeCloseTo(0.2)
    expect(z).toBeCloseTo(0.05)
  })
})

describe('ArmTarget, edge cases', () => {
  it('moves an arm that starts outside the box only back toward it, never jumping', () => {
    const arm = new ArmTarget()
    arm.set({ r: 0.15, yaw: 0, z: 0.4, pitch: 0 })
    hold(arm, { ...idle, lift: 1 }, 200)
    expect(arm.target!.z).toBeCloseTo(0.4)
    hold(arm, { ...idle, lift: -1 }, 100)
    expect(arm.target!.z).toBeLessThan(0.4)
    expect(arm.target!.z).toBeGreaterThan(0.39)
  })

  it('ignores a clock that runs backwards and caps one that leaps', () => {
    const arm = new ArmTarget()
    arm.set(seed)
    hold(arm, { ...idle, reach: 1 }, 500)
    const before = arm.target!.r
    arm.advance({ ...idle, reach: 1 }, 'normal', -1000)
    expect(arm.target!.r).toBeGreaterThanOrEqual(before)
    const mid = arm.target!.r
    arm.advance({ ...idle, reach: 1 }, 'normal', 5000)
    expect(arm.target!.r - mid).toBeLessThanOrEqual(SPEEDS.normal.linear * 0.2 + 1e-9)
  })

  it('remembers as reachable the target that was solved, not where the target has since moved', () => {
    const arm = new ArmTarget()
    arm.set(seed)
    hold(arm, { ...idle, reach: 1 }, 300)
    const solved = { ...arm.target! }
    hold(arm, { ...idle, reach: 1 }, 300)
    arm.accept(solved)
    hold(arm, { ...idle, reach: 1 }, 100)
    arm.reject()
    expect(arm.target).toEqual(solved)
  })
})
