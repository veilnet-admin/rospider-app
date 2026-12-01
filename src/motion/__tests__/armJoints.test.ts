import {
  angleOf,
  armPoints,
  furthestSafe,
  HOME_ANGLES,
  isSafe,
  JOINTS,
  JointFollower,
  MAX_DEG_PER_S,
  pulseOf,
  type JointAngles,
} from '../armJoints'

// servo pulses (ids 19-23) to angles from each servo's centre
const fromPulses = (p: number[]): JointAngles => ({
  base: angleOf(p[0]),
  shoulder: angleOf(p[1]),
  elbow: angleOf(p[2]),
  wrist: angleOf(p[3]),
  roll: angleOf(p[4]),
})

describe('arm joints', () => {
  it('turns pulses into degrees from the servo centre and back, 0.24 deg a pulse', () => {
    expect(angleOf(500)).toBe(0)
    expect(angleOf(700)).toBeCloseTo(48)
    expect(pulseOf(-82.8)).toBe(155)
    expect(pulseOf(48)).toBe(700)
  })

  it('names each joint with its servo and the range the arm allows it', () => {
    expect(JOINTS.map((j) => [j.key, j.servo])).toEqual([
      ['base', 19],
      ['shoulder', 20],
      ['elbow', 21],
      ['wrist', 22],
      ['roll', 23],
    ])
    // the arm's own limits: shoulder pulses 125-875, wrist 42-958
    const shoulder = JOINTS.find((j) => j.key === 'shoulder')!
    expect(pulseOf(shoulder.min)).toBeGreaterThanOrEqual(125)
    expect(pulseOf(shoulder.max)).toBeLessThanOrEqual(875)
    const wrist = JOINTS.find((j) => j.key === 'wrist')!
    expect(pulseOf(wrist.min)).toBeGreaterThanOrEqual(42)
    expect(pulseOf(wrist.max)).toBeLessThanOrEqual(958)
  })

  // reference tips from the Spider's own forward kinematics (arm_kinematics get_fk), in its frame
  it.each([
    [[500, 700, 155, 70, 500], [0.0979, 0, 0.1902]],
    [[500, 500, 500, 500, 500], [0, 0, 0.5219]],
    [[300, 600, 300, 400, 500], [0.083, -0.0922, 0.4528]],
    [[700, 400, 700, 600, 200], [-0.083, -0.0922, 0.4528]],
    [[500, 875, 0, 958, 500], [-0.2043, 0, 0.2935]],
    [[150, 650, 250, 250, 500], [0.0158, -0.1506, 0.3502]],
    [[850, 550, 800, 700, 500], [-0.023, -0.219, 0.17]],
  ])('places the gripper tip where the robot does for pulses %j', (pulses, tip) => {
    const { tip: at } = armPoints(fromPulses(pulses), 'kinematics')
    at.forEach((v, i) => expect(v).toBeCloseTo(tip[i], 3))
  })

  it('calls the stowed pose and an arm held up safe', () => {
    expect(isSafe(HOME_ANGLES)).toBe(true)
    expect(isSafe(fromPulses([500, 500, 500, 500, 500]))).toBe(true)
  })

  it('refuses a pose that puts the gripper into the body, beside it at leg height, or into the floor', () => {
    // folded back and down over the body
    expect(isSafe(fromPulses([500, 875, 900, 800, 500]))).toBe(false)
    // swung to the side and reaching down among the legs
    expect(isSafe(fromPulses([125, 300, 250, 250, 500]))).toBe(false)
    // reaching forward and down as far as it goes, past the floor
    expect(armPoints(fromPulses([500, 125, 100, 550, 500])).tip[2]).toBeLessThan(-0.116)
    expect(isSafe(fromPulses([500, 125, 100, 550, 500]))).toBe(false)
  })

  it('lets the gripper reach down straight ahead, between the front legs', () => {
    const reach = fromPulses([500, 300, 250, 250, 500])
    expect(armPoints(reach).tip[2]).toBeLessThan(0)
    expect(isSafe(reach)).toBe(true)
  })

  it('stops a joint at the last safe angle on its way to an unsafe one', () => {
    // reaching down ahead, then swung to the right: it stops before the legs
    const from = fromPulses([500, 300, 250, 250, 500])
    const stop = furthestSafe(from, 'base', -90)
    expect(stop).toBeGreaterThan(-90)
    expect(stop).toBeLessThan(0)
    expect(isSafe({ ...from, base: stop })).toBe(true)
    expect(isSafe({ ...from, base: stop - 1 })).toBe(false)
    // held straight up, a safe target is reached, clamped to the joint's range
    expect(furthestSafe({ ...HOME_ANGLES, shoulder: 0, elbow: 0, wrist: 0 }, 'base', 200)).toBe(120)
  })
})

describe('JointFollower', () => {
  const at = { ...HOME_ANGLES }

  it('sends nothing until it knows where the arm is, and nothing while the wheels rest', () => {
    const f = new JointFollower()
    expect(f.setTarget('base', 30)).toBeNull()
    expect(f.tick(100)).toBeNull()
    f.seed(at)
    expect(f.tick(100)).toBeNull()
  })

  it('moves a joint to its wheel, no faster than the cap, and stops there', () => {
    const f = new JointFollower()
    f.seed(at)
    expect(f.setTarget('base', 60)).toBe(60)
    const step = (MAX_DEG_PER_S * 100) / 1000
    expect(f.tick(100)).toEqual([[19, pulseOf(step)]])
    expect(f.tick(100)).toEqual([[19, pulseOf(2 * step)]])
    f.tick(100)
    f.tick(100)
    expect(f.tick(100)).toBeNull()
    expect(f.commanded?.base).toBe(60)
  })

  it('follows a slow turn exactly, sending only the joints that moved', () => {
    const f = new JointFollower()
    f.seed(at)
    f.setTarget('roll', 4.8)
    expect(f.tick(100)).toEqual([[23, pulseOf(4.8)]])
    f.setTarget('roll', 4.9)
    // under a pulse's worth: nothing to send
    expect(f.tick(100)).toBeNull()
  })

  it('holds a wheel at the last safe angle', () => {
    const f = new JointFollower()
    const reach = fromPulses([500, 300, 250, 250, 500])
    f.seed(reach)
    const got = f.setTarget('base', -90)!
    expect(got).toBeGreaterThan(-90)
    expect(isSafe({ ...reach, base: got })).toBe(true)
  })

  it('stops where it is when told to hold, and forgets the arm when cleared', () => {
    const f = new JointFollower()
    f.seed(at)
    f.setTarget('base', 90)
    f.tick(100)
    f.hold()
    expect(f.tick(100)).toBeNull()
    expect(f.target?.base).toBe(f.commanded?.base)
    f.clear()
    expect(f.target).toBeNull()
    expect(f.tick(100)).toBeNull()
  })
})
