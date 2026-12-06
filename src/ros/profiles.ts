// What each robot type exposes over rosbridge and what the app offers for it.
// Checked against the robots' own ROS graphs; nothing here runs on a robot.

export type RobotType = 'spider' | 'rosorin-mecanum'

export const ROBOT_TYPES: RobotType[] = ['spider', 'rosorin-mecanum']

export type ModeKind = 'color' | 'lidar' | 'plain' | 'trajectory'

export type ModeDef = {
  id: string
  // service namespace: <ns>/enter, /exit, /heartbeat, /set_running, and for colour
  // modes /set_target_color, /get_target_color and /set_threshold
  ns: string
  name: string
  description: string
  uses: string
  kind: ModeKind
  // processed camera stream the mode publishes, shown while it runs
  feed?: string
  hint?: string
}

export type VslamProfile = {
  rgbInfoTopic: string
  depthInfoTopic: string
  odomTopic: string
  imuTopic: string
  // valid depth range in metres (Aurora 930 filters 0.15 m – 4.0 m)
  depthRangeM: { min: number; max: number }
  // static transform from base_footprint to camera_link (x forward, y left, z up in m; rpy in rad)
  cameraMount: { x: number; y: number; z: number; roll: number; pitch: number; yaw: number }
  // valid 2D LiDAR range in metres (filters self-hits and max range noise)
  lidarRangeM: { min: number; max: number }
  // static transform from base_footprint to lidar_frame (x forward, y left, z up in m; rpy in rad)
  lidarMount: { x: number; y: number; z: number; roll: number; pitch: number; yaw: number }
}

export type Profile = {
  type: RobotType
  label: string
  // one line on the add-robot card
  blurb: string
  // walker or rover, for the icon
  body: 'walker' | 'rover'
  // the topic the drive controls publish to, and the speeds full stick maps to
  cmdVelTopic: string
  limits: { vx: number; vy: number; wz: number }
  // 'changes': each new command restarts the gait, so only meaningful changes are sent;
  // 'stream': the chassis holds the last command, so commands stream while moving
  driveStyle: 'changes' | 'stream'
  feeds: { rgb: string; ir: string; depth: string }
  // the camera's frame, so a scaled-down stream keeps its shape
  camera: { width: number; height: number }
  vslam: VslamProfile
  scanTopic: string
  batteryTopic: string
  modes: ModeDef[]
  arm: boolean
  gait: boolean
  actions: boolean
}

const LINE_MODE: ModeDef = {
  id: 'line',
  ns: '/line_following',
  name: 'Line following',
  description: 'Follows a colored line on the floor. You pick the line’s color on the camera image.',
  uses: 'Camera',
  kind: 'color',
  feed: '/line_following/image_result',
  hint: 'Tap the line to set its color',
}

const LIDAR_MODE: Omit<ModeDef, 'description'> = {
  id: 'lidar',
  ns: '/lidar_app',
  name: 'LiDAR',
  uses: 'LiDAR',
  kind: 'lidar',
}

export const PROFILES: Record<RobotType, Profile> = {
  spider: {
    type: 'spider',
    label: 'Spider',
    blurb: 'ROSpider hexapod with arm and gripper',
    body: 'walker',
    cmdVelTopic: '/controller/cmd_vel',
    // move_controller clamps cmd_vel to these
    limits: { vx: 0.12, vy: 0.1, wz: 0.6 },
    driveStyle: 'changes',
    feeds: {
      rgb: '/depth_cam/rgb/image_raw',
      ir: '/depth_cam/ir/image',
      depth: '/depth_cam/depth/image_raw',
    },
    camera: { width: 640, height: 400 },
    vslam: {
      rgbInfoTopic: '/depth_cam/rgb/camera_info',
      depthInfoTopic: '/depth_cam/depth/camera_info',
      odomTopic: '/odom',
      imuTopic: '/imu',
      depthRangeM: { min: 0.15, max: 4.0 },
      cameraMount: { x: 0.09, y: 0, z: 0.14, roll: 0, pitch: 0, yaw: 0 },
      lidarRangeM: { min: 0.15, max: 10.0 },
      lidarMount: { x: 0, y: 0, z: 0.19, roll: 0, pitch: 0, yaw: 0 },
    },
    scanTopic: '/scan',
    batteryTopic: '/ros_robot_controller/battery',
    arm: true,
    gait: true,
    actions: true,
    modes: [
      LINE_MODE,
      {
        id: 'kick',
        ns: '/intelligent_kick',
        name: 'Intelligent kick',
        description: 'Walks up to a colored ball and kicks it. You pick the ball’s color on the camera image.',
        uses: 'Camera',
        kind: 'color',
        feed: '/intelligent_kick/image_result',
        hint: 'Tap the ball to set its color',
      },
      { ...LIDAR_MODE, description: 'Avoids obstacles, follows the nearest object or guards its spot, using the LD19.' },
      {
        id: 'balance',
        ns: '/self_balancing',
        name: 'Self-balancing',
        description: 'Keeps the body level as the ground tilts. Tilt the surface under the robot to see it work.',
        uses: 'IMU',
        kind: 'plain',
        hint: 'Tilt the surface under the robot. The body stays level.',
      },
      {
        id: 'gesture',
        ns: '/hand_gesture',
        name: 'Hand gesture',
        description: 'Reacts to hand gestures shown to the depth camera.',
        uses: 'Depth camera',
        kind: 'plain',
        hint: 'Show a hand gesture to the depth camera.',
      },
      {
        id: 'trajectory',
        ns: '/hand_trajectory',
        name: 'Hand trajectory',
        description: 'Draw a path with your hand in front of the camera, and the robot walks it.',
        uses: 'Camera',
        kind: 'trajectory',
        feed: '/hand_trajectory/image_result',
      },
    ],
  },
  'rosorin-mecanum': {
    type: 'rosorin-mecanum',
    label: 'ROSOrin Mecanum',
    blurb: 'Wheeled rover that drives sideways',
    body: 'rover',
    // the chassis clamps this topic to ±0.2 m/s and ±0.5 rad/s before driving the wheels
    cmdVelTopic: '/cmd_vel',
    limits: { vx: 0.2, vy: 0.2, wz: 0.5 },
    driveStyle: 'stream',
    feeds: {
      rgb: '/depth_cam/rgb0/image_raw',
      ir: '/depth_cam/ir0/image_raw',
      depth: '/depth_cam/depth0/image_raw',
    },
    camera: { width: 640, height: 400 },
    vslam: {
      rgbInfoTopic: '/depth_cam/rgb0/camera_info',
      depthInfoTopic: '/depth_cam/depth0/camera_info',
      odomTopic: '/odom',
      imuTopic: '/imu',
      depthRangeM: { min: 0.15, max: 4.0 },
      // base_footprint -> base_link (0, 0, 0.028) + base_link -> camera_link0 (0.0574, 0.0001, 0.0919)
      cameraMount: { x: 0.0574, y: 0.0001, z: 0.1199, roll: 0, pitch: 0, yaw: 0 },
      lidarRangeM: { min: 0.15, max: 10.0 },
      // base_footprint -> base_link (0, 0, 0.028) + base_link -> lidar_frame (0.0115, 0.0001, 0.1364)
      lidarMount: { x: 0.0115, y: 0.0001, z: 0.1644, roll: 0, pitch: 0, yaw: 0 },
    },
    // its startup renames the LiDAR driver's /scan to /scan_raw
    scanTopic: '/scan_raw',
    batteryTopic: '/ros_robot_controller/battery',
    arm: false,
    gait: false,
    actions: false,
    modes: [
      LINE_MODE,
      {
        id: 'tracking',
        ns: '/object_tracking',
        name: 'Object tracking',
        description: 'Drives after a colored object. You pick the object’s color on the camera image.',
        uses: 'Camera',
        kind: 'color',
        feed: '/object_tracking/image_result',
        hint: 'Tap the object to set its color',
      },
      { ...LIDAR_MODE, description: 'Avoids obstacles, follows the nearest object or guards its spot, using the MS200.' },
      {
        id: 'selfdriving',
        ns: '/self_driving',
        name: 'Self-driving',
        description: 'Follows lanes and reacts to road signs on a road map.',
        uses: 'Camera',
        kind: 'plain',
        feed: '/self_driving/image_result',
        hint: 'Place the robot on the road map.',
      },
    ],
  },
}

// A topic only the Spider's motion controller has: it tells a Spider from a ROSOrin.
const SPIDER_SIGNATURE = '/controller/traveling'

// which type a robot looks like, from its topic list
export function detectType(topics: string[]): RobotType {
  return topics.includes(SPIDER_SIGNATURE) ? 'spider' : 'rosorin-mecanum'
}
