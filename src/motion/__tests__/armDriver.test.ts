import { ArmDriver, SERVO_MOVE_S, type ArmRobot } from '../armDriver'

type Deferred<T> = { promise: Promise<T>; resolve: (v: T) => void; reject: (e: Error) => void }
const deferred = <T,>(): Deferred<T> => {
  let resolve!: (v: T) => void
  let reject!: (e: Error) => void
  const promise = new Promise<T>((res, rej) => {
    resolve = res
    reject = rej
  })
  return { promise, resolve, reject }
}

const flush = () => new Promise((r) => setTimeout(r, 0))

function fakeRobot() {
  const poses: Deferred<any>[] = []
  const solves: { position: [number, number, number]; pitch: number; answer: Deferred<any> }[] = []
  const servos: { positions: [number, number][]; duration: number }[] = []
  const robot: ArmRobot = {
    getArmPose: () => {
      const d = deferred<any>()
      poses.push(d)
      return d.promise
    },
    solveArmPose: (position, pitch) => {
      const d = deferred<any>()
      solves.push({ position, pitch, answer: d })
      return d.promise
    },
    setServos: (positions, duration) => {
      servos.push({ positions, duration })
      return true
    },
  }
  return { robot, poses, solves, servos }
}

const POSE = { success: true, solution: true, pose: { position: { x: 0.15, y: 0, z: 0.1 }, orientation: { x: 0, y: 0, z: 0, w: 1 } } }
const reach = { reach: 1, turn: 0, lift: 0, wrist: 0 } as const
const idle = { reach: 0, turn: 0, lift: 0, wrist: 0 } as const

describe('ArmDriver', () => {
  it('reads the arm pose once, on the first move, and not while idle', async () => {
    const { robot, poses } = fakeRobot()
    const driver = new ArmDriver(robot)
    driver.tick(idle, 'normal', 100)
    expect(poses).toHaveLength(0)
    driver.tick(reach, 'normal', 100)
    driver.tick(reach, 'normal', 100)
    expect(poses).toHaveLength(1)
    poses[0].resolve(POSE)
    await flush()
    driver.tick(reach, 'normal', 100)
    expect(poses).toHaveLength(1)
  })

  it('asks the solver for one target at a time and moves the servos to its answer', async () => {
    const { robot, poses, solves, servos } = fakeRobot()
    const driver = new ArmDriver(robot)
    driver.tick(reach, 'normal', 100)
    poses[0].resolve(POSE)
    await flush()
    driver.tick(reach, 'normal', 100)
    driver.tick(reach, 'normal', 100)
    driver.tick(reach, 'normal', 100)
    expect(solves).toHaveLength(1)
    solves[0].answer.resolve({ success: true, pulse: [510, 690, 160, 75] })
    await flush()
    expect(servos).toEqual([{ positions: [[19, 510], [20, 690], [21, 160], [22, 75]], duration: SERVO_MOVE_S }])
    // the next tick sends the newest target, not each one it missed
    driver.tick(reach, 'normal', 100)
    expect(solves).toHaveLength(2)
    expect(solves[1].position[0]).toBeGreaterThan(solves[0].position[0])
  })

  it('stays put when the target is out of reach', async () => {
    const { robot, poses, solves, servos } = fakeRobot()
    const driver = new ArmDriver(robot)
    driver.tick(reach, 'normal', 100)
    poses[0].resolve(POSE)
    await flush()
    driver.tick(reach, 'normal', 100)
    solves[0].answer.resolve({ success: false, pulse: [] })
    await flush()
    expect(servos).toEqual([])
    expect(driver.target()?.r).toBe(0.15)
  })

  it('sends nothing once the controls are let go', async () => {
    const { robot, poses, solves } = fakeRobot()
    const driver = new ArmDriver(robot)
    driver.tick(reach, 'normal', 100)
    poses[0].resolve(POSE)
    await flush()
    driver.tick(reach, 'normal', 100)
    solves[0].answer.resolve({ success: true, pulse: [500, 700, 155, 70] })
    await flush()
    for (let i = 0; i < 5; i++) {
      driver.tick(idle, 'normal', 100)
      solves.forEach((s) => s.answer.resolve({ success: true, pulse: [500, 700, 155, 70] }))
      await flush()
    }
    const asked = solves.length
    for (let i = 0; i < 10; i++) driver.tick(idle, 'normal', 100)
    expect(solves).toHaveLength(asked)
  })

  it('rests: stows the arm, drops an answer that was on its way, and reads the pose again once it has stowed', async () => {
    const { robot, poses, solves, servos } = fakeRobot()
    const driver = new ArmDriver(robot)
    driver.tick(reach, 'normal', 100)
    poses[0].resolve(POSE)
    await flush()
    driver.tick(reach, 'normal', 100)
    driver.rest()
    solves[0].answer.resolve({ success: true, pulse: [510, 690, 160, 75] })
    await flush()
    expect(servos).toHaveLength(1)
    expect(servos[0].positions.map(([id]) => id)).toEqual([19, 20, 21, 22, 23])
    // while it stows, reading it would catch it mid-move
    driver.tick(reach, 'normal', 100)
    expect(poses).toHaveLength(1)
    for (let i = 0; i < 15; i++) driver.tick(reach, 'normal', 100)
    expect(poses).toHaveLength(2)
  })

  it('drops an answer that arrives after it was switched off, and reads the arm afresh', async () => {
    const { robot, poses, solves, servos } = fakeRobot()
    const driver = new ArmDriver(robot)
    driver.tick(reach, 'normal', 100)
    poses[0].resolve(POSE)
    await flush()
    driver.tick(reach, 'normal', 100)
    driver.deactivate()
    solves[0].answer.resolve({ success: true, pulse: [510, 690, 160, 75] })
    await flush()
    expect(servos).toEqual([])
    driver.tick(reach, 'normal', 100)
    expect(poses).toHaveLength(2)
  })

  it('stretches a servo move over the time since the last one, so a lag never speeds the arm up', async () => {
    const { robot, poses, solves, servos } = fakeRobot()
    const driver = new ArmDriver(robot)
    driver.tick(reach, 'normal', 100)
    poses[0].resolve(POSE)
    await flush()
    driver.tick(reach, 'normal', 100)
    solves[0].answer.resolve({ success: true, pulse: [500, 700, 155, 70] })
    await flush()
    // a slow answer: eight ticks go by while the target keeps moving
    driver.tick(reach, 'normal', 100)
    for (let i = 0; i < 7; i++) driver.tick(reach, 'normal', 100)
    solves[1].answer.resolve({ success: true, pulse: [505, 700, 155, 70] })
    await flush()
    // the next request carries those eight ticks of movement, and takes that long to make
    driver.tick(reach, 'normal', 100)
    solves[2].answer.resolve({ success: true, pulse: [510, 700, 155, 70] })
    await flush()
    expect(servos[2].duration).toBeGreaterThan(0.7)
  })

  it('treats a move it could not send as not made', async () => {
    const { robot, poses, solves } = fakeRobot()
    robot.setServos = () => false
    const driver = new ArmDriver(robot)
    driver.tick(reach, 'normal', 100)
    poses[0].resolve(POSE)
    await flush()
    driver.tick(reach, 'normal', 100)
    solves[0].answer.resolve({ success: true, pulse: [510, 690, 160, 75] })
    await flush()
    expect(driver.target()?.r).toBe(0.15)
  })

  it('makes the first move after a pause a short one: idle time is not movement', async () => {
    const { robot, poses, solves, servos } = fakeRobot()
    const driver = new ArmDriver(robot)
    driver.tick(reach, 'normal', 100)
    poses[0].resolve(POSE)
    await flush()
    driver.tick(reach, 'normal', 100)
    solves[0].answer.resolve({ success: true, pulse: [500, 700, 155, 70] })
    await flush()
    for (let i = 0; i < 30; i++) driver.tick(idle, 'normal', 100)
    solves.slice(1).forEach((s) => s.answer.resolve({ success: true, pulse: [500, 700, 155, 70] }))
    await flush()
    const before = servos.length
    driver.tick(reach, 'normal', 100)
    solves.at(-1)!.answer.resolve({ success: true, pulse: [502, 700, 155, 70] })
    await flush()
    expect(servos.length).toBe(before + 1)
    expect(servos.at(-1)!.duration).toBe(SERVO_MOVE_S)
  })

  it('sends no move once the controls are blocked, even for an answer already on its way', async () => {
    const { robot, poses, solves, servos } = fakeRobot()
    let blocked = false
    const driver = new ArmDriver(robot, () => blocked)
    driver.tick(reach, 'normal', 100)
    poses[0].resolve(POSE)
    await flush()
    driver.tick(reach, 'normal', 100)
    blocked = true
    solves[0].answer.resolve({ success: true, pulse: [510, 690, 160, 75] })
    await flush()
    driver.tick(reach, 'normal', 100)
    expect(servos).toEqual([])
    expect(solves).toHaveLength(1)
  })
})
