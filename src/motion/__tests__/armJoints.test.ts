import {
  angleOf,
  armPoints,
  depths,
  furthestSafe,
  HOME_ANGLES,
  intrusion,
  isSafe,
  JOINTS,
  JointFollower,
  MAX_DEG_PER_S,
  MOVE_S,
  pathSafe,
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

  it('keeps the tip off the floor even straight ahead, between the front legs', () => {
    // everything else of this pose is clear: only the tip, 0.12 m down, is past the floor
    const low = fromPulses([500, 125, 175, 450, 500])
    const tip = armPoints(low).tip
    expect(tip[0]).toBeGreaterThan(0.16)
    expect(tip[2]).toBeLessThan(-0.116)
    expect(isSafe(low)).toBe(false)
  })

  it('keeps the wrist, not only the gripper, out of the body', () => {
    // the gripper and tip are clear; the wrist, folded down, is inside the body
    expect(isSafe(fromPulses([500, 125, 0, 50, 500]))).toBe(false)
  })

  it('keeps the gripper centre out too, where the wrist and tip are clear', () => {
    const pose = fromPulses([0, 475, 0, 450, 500])
    const d = depths(pose)
    expect(d.grip.body).toBeGreaterThan(0)
    expect([d.wrist, d.tip].every((p) => p.body === 0 && p.legs === 0 && p.floor === 0)).toBe(true)
    expect(isSafe(pose)).toBe(false)
  })

  it('measures how far each point is in each place, zero when safe', () => {
    expect(intrusion(HOME_ANGLES)).toBe(0)
    // only the floor: the tip, straight ahead and 0.12 m down
    const floor = depths(fromPulses([500, 125, 175, 450, 500]))
    expect(floor.tip.floor).toBeGreaterThan(0)
    expect(floor.tip.body + floor.tip.legs + floor.grip.floor + floor.wrist.floor).toBe(0)
    // only the body: the wrist, folded down
    const body = depths(fromPulses([500, 125, 0, 50, 500]))
    expect(body.wrist.body).toBeGreaterThan(0)
    expect(body.wrist.floor).toBe(0)
    // only the legs: reaching down to the side
    const legs = depths(fromPulses([125, 300, 250, 250, 500]))
    expect(legs.tip.legs).toBeGreaterThan(0)
    expect(legs.tip.floor + legs.tip.body).toBe(0)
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
    // from a pose already too far in, a joint may only back out
    const down = fromPulses([500, 125, 100, 550, 500])
    expect(furthestSafe(down, 'elbow', -120)).toBe(down.elbow)
    const out = furthestSafe(down, 'shoulder', 0)
    expect(out).toBeGreaterThan(down.shoulder)
    expect(intrusion({ ...down, shoulder: out })).toBeLessThan(intrusion(down))
    // backing one point out never lets another go in further, or a clear one in
    const tangle = { base: 28.36, shoulder: 45.55, elbow: 117.64, wrist: 98.27, roll: 0 }
    const before = depths(tangle)
    const got = furthestSafe(tangle, 'shoulder', 53.56)
    const after = depths({ ...tangle, shoulder: got })
    for (const point of ['wrist', 'grip', 'tip'] as const)
      for (const zone of ['body', 'legs', 'floor'] as const) expect(after[point][zone]).toBeLessThanOrEqual(before[point][zone] + 1e-9)
    // held straight up, a safe target is reached, clamped to the joint's range
    expect(furthestSafe({ ...HOME_ANGLES, shoulder: 0, elbow: 0, wrist: 0 }, 'base', 200)).toBe(120)
  })
})

describe('pathSafe', () => {
  it('checks a move all along its way, not only where it ends', () => {
    const from = { base: -32.5, shoulder: -43.2, elbow: -41.5, wrist: -57.8, roll: 0 }
    const to = { ...from, shoulder: -61.2, elbow: -59.5 }
    expect(isSafe(from)).toBe(true)
    expect(isSafe(to)).toBe(true)
    expect(pathSafe(from, to)).toBe(false)
    expect(pathSafe(HOME_ANGLES, { ...HOME_ANGLES, base: 30 })).toBe(true)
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
    expect(f.tick(100)).toEqual({ moves: [[19, pulseOf(step)]], duration: MOVE_S })
    expect(f.tick(100)?.moves).toEqual([[19, pulseOf(2 * step)]])
    f.tick(100)
    f.tick(100)
    expect(f.tick(100)).toBeNull()
    expect(f.commanded?.base).toBe(60)
  })

  it('follows a slow turn exactly, sending only the joints that moved', () => {
    const f = new JointFollower()
    f.seed(at)
    f.setTarget('roll', 4.8)
    expect(f.tick(100)?.moves).toEqual([[23, pulseOf(4.8)]])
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

  it('keeps under the cap when a tick comes late, and on the tick after it', () => {
    const f = new JointFollower()
    f.seed(at)
    f.setTarget('base', 90)
    const late = f.tick(200)!
    const first = angleOf(late.moves[0][1])
    expect(first / late.duration).toBeLessThanOrEqual(MAX_DEG_PER_S + 1)
    // 100 ms on, the servo is part way along that move: the next one starts from there
    const next = f.tick(100)!
    const there = first * Math.min(1, 0.1 / late.duration)
    expect((angleOf(next.moves[0][1]) - there) / next.duration).toBeLessThanOrEqual(MAX_DEG_PER_S + 1)
  })

  it('holds before two joints moving together pass through an unsafe pose', () => {
    const from = { base: -32.5, shoulder: -43.2, elbow: -41.5, wrist: -57.8, roll: 0 }
    const f = new JointFollower()
    f.seed(from)
    f.target = { ...from, shoulder: -61.2, elbow: -59.5 }
    f.tick(100)
    expect(isSafe(f.commanded!)).toBe(true)
    expect(pathSafe(from, f.commanded!)).toBe(true)
    // held: the wheels are told where the arm stopped
    expect(f.target).toEqual(f.commanded)
    expect(f.version).toBe(1)
    expect(f.tick(100)).toBeNull()
  })

  it('leaves the wheels off while a long move, like Rest, runs', () => {
    const f = new JointFollower()
    f.settle(HOME_ANGLES, 1500)
    expect(f.setTarget('base', 30)).toBeNull()
    for (let t = 0; t < 1500; t += 100) f.tick(100)
    expect(f.setTarget('base', 30)).toBe(30)
  })

  it('keeps waiting for Rest when the arm is read again meanwhile', () => {
    const f = new JointFollower()
    f.seed(at)
    f.settle(HOME_ANGLES, 1500)
    f.tick(100)
    // the wheels go off and on: the arm is read afresh, reporting where Rest sent it
    f.clear()
    f.seed(HOME_ANGLES)
    expect(f.setTarget('base', 30)).toBeNull()
    for (let t = 100; t < 1500; t += 100) f.tick(100)
    expect(f.setTarget('base', 30)).toBe(30)
  })

  it('stops a Rest where the arm has got to', () => {
    const f = new JointFollower()
    f.seed({ ...HOME_ANGLES, base: 60 })
    f.settle(HOME_ANGLES, 1500)
    for (let t = 0; t < 750; t += 150) f.tick(150)
    // half way: the base is at 30
    const out = f.halt(0)!
    expect(out.moves).toContainEqual([19, pulseOf(30)])
    expect(f.commanded?.base).toBeCloseTo(30)
    expect(f.target?.base).toBeCloseTo(30)
    // and nothing to stop once the arm is still
    for (let t = 0; t < 300; t += 100) f.tick(100)
    expect(f.halt(0)).toBeNull()
  })

  it('has nothing to stop once a Rest has run its course', () => {
    const f = new JointFollower()
    f.seed({ ...HOME_ANGLES, base: 60 })
    f.settle(HOME_ANGLES, 1500)
    for (let t = 0; t < 1500; t += 100) f.tick(100)
    expect(f.halt(0)).toBeNull()
  })

  it('stops a Rest while the arm is being read afresh', () => {
    const f = new JointFollower()
    f.seed({ ...HOME_ANGLES, base: 60 })
    f.settle(HOME_ANGLES, 1500)
    for (let t = 0; t < 750; t += 150) f.tick(150)
    f.clear()
    const out = f.halt(0)!
    expect(out.moves).toContainEqual([19, pulseOf(30)])
    expect(f.commanded?.base).toBeCloseTo(30)
  })

  it('keeps time while the wheels are off, so a finished move is not stopped half way', () => {
    const f = new JointFollower()
    f.seed({ ...HOME_ANGLES, base: 60 })
    f.settle(HOME_ANGLES, 1500)
    f.tick(200)
    // off for a while: the servos finish the Rest meanwhile
    f.clear()
    f.elapse(3000)
    f.seed(HOME_ANGLES)
    expect(f.halt(0)).toBeNull()
    expect(f.setTarget('base', 10)).toBe(10)
  })

  it('keeps the move it remembers when a fresh reading agrees with it, so STOP can still stop it', () => {
    const f = new JointFollower()
    f.seed({ ...HOME_ANGLES, base: 60 })
    f.settle(HOME_ANGLES, 1500)
    for (let t = 0; t < 300; t += 100) f.tick(100)
    // the wheels go off and on; the robot reports where Rest is sending the arm
    f.clear()
    f.seed(HOME_ANGLES)
    const out = f.halt(0)!
    expect(out.moves).toContainEqual([19, pulseOf(48)])
  })

  it('stops every joint, quickly, where a halted move has got to', () => {
    const from = { base: 60, shoulder: 20, elbow: -60, wrist: -40, roll: 30 }
    const f = new JointFollower()
    f.seed(from)
    f.settle(HOME_ANGLES, 1000)
    f.tick(500)
    const out = f.halt(0)!
    expect(out.duration).toBe(MOVE_S)
    const half = Object.fromEntries(JOINTS.map((j) => [j.key, (from[j.key] + HOME_ANGLES[j.key]) / 2])) as JointAngles
    expect(out.moves).toEqual(JOINTS.map((j) => [j.servo, pulseOf(half[j.key])]))
  })

  it('believes a fresh reading over a move it remembers going elsewhere', () => {
    const f = new JointFollower()
    f.seed(at)
    f.setTarget('base', 60)
    f.tick(100)
    // the robot moved the arm while the wheels were off (its stop routine sets a pose)
    f.clear()
    f.seed({ ...at, base: -30 })
    expect(f.halt(0)).toBeNull()
    expect(f.position().base).toBe(-30)
  })

  it('starts a Rest from where the servos are the moment it is pressed', () => {
    const f = new JointFollower()
    f.since(1000)
    f.seed(at)
    f.setTarget('base', 36)
    f.tick(f.since(1200))
    // pressed 100 ms after that tick: the base is half way along its 36 deg move
    expect(f.rest(1300, 1500)).toBe(true)
    // the wheels wait for it
    expect(f.setTarget('base', 10)).toBeNull()
    // and stopping it at once leaves the base where the Rest started from
    const out = f.halt(0)!
    expect(out.moves).toContainEqual([19, pulseOf(18)])
  })

  it('checks the way home from where the servos are, not where they were sent', () => {
    const f = new JointFollower()
    f.since(1000)
    f.seed({ base: angleOf(93), shoulder: angleOf(378), elbow: angleOf(283), wrist: angleOf(90), roll: angleOf(244) })
    f.setTarget('shoulder', 6)
    f.setTarget('wrist', -109)
    f.tick(f.since(1200))
    // from where they were sent the way home is clear; from where they have got to, it is not
    expect(pathSafe(f.commanded!, HOME_ANGLES)).toBe(true)
    expect(f.rest(1300, 1500)).toBe(false)
  })

  it('has no Rest before the arm has been read', () => {
    expect(new JointFollower().rest(0, 1500)).toBe(false)
  })

  it('refuses a Rest whose way home passes through the body or legs', () => {
    const f = new JointFollower()
    f.since(1)
    // swung right round and folded: safe here, but the straight way home cuts through the body
    const folded = fromPulses([0, 325, 0, 50, 500])
    expect(isSafe(folded)).toBe(true)
    f.seed(folded)
    const before = f.commanded
    expect(f.rest(100, 1500)).toBe(false)
    expect(f.commanded).toEqual(before)
  })

  it('measures the wall time between asks, nothing before the first', () => {
    const f = new JointFollower()
    expect(f.since(1000)).toBe(0)
    expect(f.since(1250)).toBe(250)
  })

  it('tells where the servos are part way along a move', () => {
    const f = new JointFollower()
    f.seed(at)
    f.setTarget('base', 36)
    f.tick(200)
    f.elapse(100)
    expect(f.position().base).toBeCloseTo(18)
  })

  it('moves every servo still on its way with the one move it checked, under the cap', () => {
    const up = { ...HOME_ANGLES, shoulder: 0, elbow: 0, wrist: 0 }
    const f = new JointFollower()
    f.seed(up)
    f.setTarget('base', 36)
    const a = f.tick(200)!
    // 20 ms on, only the roll wheel turns: the base, still on its way, is sent again with it
    f.setTarget('roll', 3)
    const b = f.tick(20)!
    expect(b.moves.map(([servo]) => servo)).toContain(19)
    const baseAtB = 36 * (0.02 / a.duration)
    const baseB = angleOf(b.moves.find(([servo]) => servo === 19)![1])
    expect((baseB - baseAtB) / b.duration).toBeLessThanOrEqual(MAX_DEG_PER_S + 1)
    // 100 ms later the base wheel moves on: timed from where the base really is
    f.setTarget('base', 72)
    const c = f.tick(100)!
    const baseAtC = baseAtB + (baseB - baseAtB) * Math.min(1, 0.1 / b.duration)
    const baseC = angleOf(c.moves.find(([servo]) => servo === 19)![1])
    expect((baseC - baseAtC) / c.duration).toBeLessThanOrEqual(MAX_DEG_PER_S + 1)
  })

  it('stops where it is when told to hold, and forgets the arm when cleared', () => {
    const f = new JointFollower()
    f.seed(at)
    f.setTarget('base', 90)
    f.tick(100)
    const version = f.version
    f.hold()
    expect(f.version).toBe(version + 1)
    expect(f.tick(100)).toBeNull()
    expect(f.target?.base).toBe(f.commanded?.base)
    f.clear()
    expect(f.target).toBeNull()
    expect(f.tick(100)).toBeNull()
  })
})
