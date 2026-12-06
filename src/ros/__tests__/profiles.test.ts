import { readFileSync, readdirSync, statSync } from 'fs'
import { join } from 'path'

import { PROFILES, ROBOT_TYPES, detectType } from '../profiles'
import { RosBridge } from '../rosbridge'

describe('robot profiles', () => {
  it('has a profile for every type', () => {
    expect(ROBOT_TYPES.map((t) => PROFILES[t].type)).toEqual(ROBOT_TYPES)
  })

  it('tells a Spider from a ROSOrin by its topics', () => {
    expect(detectType(['/controller/cmd_vel', '/controller/traveling', '/imu'])).toBe('spider')
    expect(detectType(['/controller/cmd_vel', '/cmd_vel', '/odom_raw'])).toBe('rosorin-mecanum')
  })

  it('gives the arm, gait and actions to the Spider only', () => {
    expect(PROFILES.spider).toMatchObject({ arm: true, gait: true, actions: true })
    expect(PROFILES['rosorin-mecanum']).toMatchObject({ arm: false, gait: false, actions: false })
  })

  it('drives the ROSOrin through the topic its chassis clamps, within that clamp', () => {
    const rover = PROFILES['rosorin-mecanum']
    expect(rover.cmdVelTopic).toBe('/cmd_vel')
    expect(rover.limits.vx).toBeLessThanOrEqual(0.2)
    expect(rover.limits.vy).toBeLessThanOrEqual(0.2)
    expect(rover.limits.wz).toBeLessThanOrEqual(0.5)
  })

  it('reads the ROSOrin LiDAR where its startup publishes it', () => {
    // the robot's startup renames the driver's /scan to /scan_raw; nothing publishes /scan
    expect(PROFILES['rosorin-mecanum'].scanTopic).toBe('/scan_raw')
  })

  it('gives each mode of a type its own id and service namespace', () => {
    for (const type of ROBOT_TYPES) {
      const { modes } = PROFILES[type]
      expect(new Set(modes.map((m) => m.id)).size).toBe(modes.length)
      expect(new Set(modes.map((m) => m.ns)).size).toBe(modes.length)
    }
  })

  it('provides RGB-D camera info, odometry, IMU and mounting metadata for VSLAM on every type', () => {
    for (const type of ROBOT_TYPES) {
      const { vslam } = PROFILES[type]
      expect(vslam.rgbInfoTopic).toMatch(/\/camera_info$/)
      expect(vslam.depthInfoTopic).toMatch(/\/camera_info$/)
      expect(vslam.odomTopic).toBe('/odom')
      expect(vslam.imuTopic).toBe('/imu')
      expect(vslam.depthRangeM.min).toBeGreaterThan(0)
      expect(vslam.depthRangeM.max).toBeGreaterThan(vslam.depthRangeM.min)
      expect(vslam.cameraMount.z).toBeGreaterThan(0)
      expect(vslam.lidarRangeM.min).toBeGreaterThan(0)
      expect(vslam.lidarRangeM.max).toBeGreaterThan(vslam.lidarRangeM.min)
      expect(vslam.lidarMount.z).toBeGreaterThan(0)
    }
    expect(PROFILES['rosorin-mecanum'].vslam.rgbInfoTopic).toBe('/depth_cam/rgb0/camera_info')
    expect(PROFILES['rosorin-mecanum'].vslam.depthInfoTopic).toBe('/depth_cam/depth0/camera_info')
    expect(PROFILES.spider.vslam.rgbInfoTopic).toBe('/depth_cam/rgb/camera_info')
    expect(PROFILES.spider.vslam.depthInfoTopic).toBe('/depth_cam/depth/camera_info')
  })
})

// An unanswered bus-servo read hangs the motor driver until the robot is rebooted.
describe('source', () => {
  const files = (dir: string): string[] =>
    readdirSync(dir).flatMap((name) => {
      const path = join(dir, name)
      if (statSync(path).isDirectory()) return name === '__tests__' || name === 'build' || name === '.cxx' ? [] : files(path)
      return /\.(tsx?|kt|cpp|hpp)$/.test(name) ? [path] : []
    })

  // rosbridge.ts names it once, to refuse it
  it('never calls the bus-servo state service anywhere in src or native modules', () => {
    const root = join(__dirname, '..', '..', '..')
    const offenders = [...files(join(root, 'src')), ...files(join(root, 'modules'))]
      .filter((f) => !f.endsWith(join('ros', 'rosbridge.ts')))
      .filter((f) => readFileSync(f, 'utf8').includes('bus_servo/get_state'))
    expect(offenders).toEqual([])
  })

  it('has the bridge refuse it, however its name was built', async () => {
    const ns = '/ros_robot_controller/bus_servo'
    for (const name of [`${ns}/get_state`, 'ros_robot_controller/bus_servo/get_state', `/${ns}//get_state/`]) {
      await expect(new RosBridge().callService(name)).rejects.toThrow(/never called/)
    }
  })
})
