import type { ModeDef, Profile } from './profiles'
import type { BridgeLike } from './session'

// Commands and services one robot answers. Spider-only calls are only offered
// where its profile says it has an arm, gaits or actions.

export type Gait = 'tripod' | 'ripple'
export type Stance = 'low' | 'middle' | 'high'

const GAIT_ID: Record<Gait, number> = { ripple: 1, tripod: 2 }
const STANCE_POSE: Record<Stance, string> = {
  low: 'DEFAULT_POSE',
  middle: 'DEFAULT_POSE_M',
  high: 'SLAM_POSE',
}

// the Spider's arm: servo ids and pulses
export const ARM = {
  joints: [19, 20, 21, 22, 23],
  gripperId: 24,
  gripperOpen: 700,
  gripperClosed: 450,
  // stowed pose used by the robot's own pick-and-place routines
  home: [
    [19, 500],
    [20, 700],
    [21, 155],
    [22, 70],
    [23, 500],
  ] as [number, number][],
} as const

export type LidarBehavior = 1 | 2 | 3

export type Twist = {
  linear: { x: number; y: number; z: number }
  angular: { x: number; y: number; z: number }
}

export type LaserScan = {
  angle_min: number
  angle_increment: number
  range_min: number
  range_max: number
  ranges: (number | null)[]
}

export type Quaternion = { x: number; y: number; z: number; w: number }
export type Imu = { orientation: Quaternion }
export type Odometry = { pose: { pose: { position: { x: number; y: number }; orientation: Quaternion } } }
export type ServoState = { id: number; goal: number; position: number; error: number; voltage: number }
export type ServoStateList = { servo_state: ServoState[] }
export type ArmPose = {
  success: boolean
  solution: boolean
  pose: { position: { x: number; y: number; z: number }; orientation: Quaternion }
}
export type ArmSolution = { success: boolean; pulse: number[] }

export function createRobot(bridge: BridgeLike, profile: Profile) {
  const call = <T = any>(service: string, args: object = {}) => bridge.callService<T>(service, args)

  const drive = (vx: number, vy: number, wz: number) =>
    bridge.publish(profile.cmdVelTopic, 'geometry_msgs/msg/Twist', {
      linear: { x: vx, y: vy, z: 0 },
      angular: { x: 0, y: 0, z: wz },
    } satisfies Twist)

  // a walker marches in place on a zero cmd_vel: traveling with gait 0 is its real
  // stop. A rover's chassis holds its last velocity, so it is told zero.
  const stopMotion = () =>
    profile.driveStyle === 'changes'
      ? bridge.publish('/controller/traveling', 'kinematics_msgs/msg/Traveling', {
          gait: 0,
          stride: 0,
          height: 0,
          direction: 0,
          rotation: 0,
          time: 0.5,
          steps: 0,
          relative_height: false,
          interrupt: true,
        })
      : drive(0, 0, 0)

  const runAction = (name: string) =>
    bridge.publish('/controller/run_actionset', 'interfaces/msg/RunActionSet', {
      action_path: name,
      interrupt: true,
    })

  return {
    drive,
    stopMotion,
    runAction,

    // stop moving, and on a Spider end any running action group
    stopAll() {
      stopMotion()
      if (profile.actions) runAction('stop')
    },

    setGaitAndStance(gait: Gait, stance: Stance) {
      // step height (mm) and period (s) match the robot's own joystick defaults
      return bridge.publish('/step_controller/cmd_param', 'interfaces/msg/CmdParam', {
        pose: STANCE_POSE[stance],
        gait: GAIT_ID[gait],
        height: 20,
        period: 1.0,
      })
    },

    setServos(positions: [number, number][], duration: number) {
      return bridge.publish('/servo_controller', 'servo_controller_msgs/msg/ServosPosition', {
        duration,
        position_unit: 'pulse',
        position: positions.map(([id, position]) => ({ id, position })),
      })
    },

    enterMode: (mode: ModeDef) => call(`${mode.ns}/enter`),
    exitMode: (mode: ModeDef) => call(`${mode.ns}/exit`),
    heartbeat: (mode: ModeDef) => call(`${mode.ns}/heartbeat`, { data: true }),
    setModeRunning: (mode: ModeDef, running: boolean) => call(`${mode.ns}/set_running`, { data: running }),
    setLidarBehavior: (mode: ModeDef, behavior: LidarBehavior | 0) => call(`${mode.ns}/set_running`, { data: behavior }),
    setTargetPoint: (mode: ModeDef, x: number, y: number) => call(`${mode.ns}/set_target_color`, { data: { x, y, z: 0 } }),
    getTargetColor: (mode: ModeDef) => call<{ success: boolean; message: string }>(`${mode.ns}/get_target_color`),
    setColorThreshold: (mode: ModeDef, value: number) => call(`${mode.ns}/set_threshold`, { data: value }),
    startTrajectory: () => call('/hand_trajectory/start'),
    stopTrajectory: () => call('/hand_trajectory/stop'),

    rosVersion: () => call<{ version: number; distro: string }>('/rosapi/get_ros_version'),
    topics: () => call<{ topics: string[]; types: string[] }>('/rosapi/topics'),
    // cheapest round trip through rosbridge, for latency
    ping: (timeoutMs: number) => bridge.callService('/rosapi/get_time', {}, timeoutMs),

    // the arm's IK only computes joint pulses; the caller drives the servos
    getArmPose: () => call<ArmPose>('/arm_kinematics/get_current_pose'),
    solveArmPose: (position: [number, number, number], pitchDeg: number) =>
      call<ArmSolution>('/arm_kinematics/set_pose_target', {
        position,
        pitch: pitchDeg,
        pitch_range: [-50, 50],
        resolution: 1,
        duration: 1,
      }),
  }
}

export type Robot = ReturnType<typeof createRobot>

export function yawFromQuaternion(q: Quaternion) {
  return Math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
}

export function pitchDegrees(q: Quaternion) {
  const sinp = Math.max(-1, Math.min(1, 2 * (q.w * q.y - q.z * q.x)))
  return (Math.asin(sinp) * 180) / Math.PI
}

export function rollPitchYaw(q: Quaternion) {
  const roll = Math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
  const sinp = 2 * (q.w * q.y - q.z * q.x)
  const pitch = Math.abs(sinp) >= 1 ? (Math.sign(sinp) * Math.PI) / 2 : Math.asin(sinp)
  return { roll, pitch, yaw: yawFromQuaternion(q) }
}
