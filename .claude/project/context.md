# ROSpider fleet controller: context

## What it is

A landscape tablet app (Expo, React Native, Tamagui, expo-router) that controls Hiwonder robots
over the local Wi-Fi. It talks to each robot through two servers the robot already runs:

- **rosbridge** (WebSocket, default port 9090): topics and services of the robot's ROS 2 Humble graph;
- **web_video_server** (HTTP MJPEG, default port 8080): camera streams.

Nothing runs on the robots for this app; the app adapts to the robots' stock ROS graph.

## Robot types

| Type | Robot | Notes |
|---|---|---|
| Spider | ROSpider hexapod, Jetson Orin Nano, 5-DOF arm and gripper (servos 19-24) | A new `cmd_vel` restarts the step generator; stop is `/controller/traveling` with gait 0 |
| ROSOrin Mecanum | ROSOrin, Jetson Orin Nano, mecanum chassis, Aurora depth camera, MS200 LiDAR | `MACHINE_TYPE=ROSOrin_Mecanum` |

Each type's topics, limits, feeds and modes live in its profile in the code; adding a type means
writing a profile.

## Owner's decisions

- The app is a fleet controller: several robots are added by address and type, remembered on the
  tablet, and auto-connected on launch. A dashboard shows every robot; each robot opens into its
  own control screens. One robot is driven at a time.
- Dashboard tiles stream live, low-resolution video.
- Motion is smooth: driving is shaped and rate-limited in the app.
- The Spider's arm is driven in Arm mode by one thumbwheel per joint (base, shoulder, elbow on
  the left; wrist, roll, Grip and Rest on the right). A wheel sets its joint's angle and the
  joint follows, at most 180 deg/s; there is no arm speed. The arm is read from
  `/controller_manager/servo_states` (the pulses last sent, no bus read) each time the wheels
  come on. No move goes further into the body, the legs or the floor anywhere on its way: from
  a safe pose it stops short of them, from an unsafe one it may only back out
  (`src/motion/armJoints.ts`, zones from the robot description; tuned on the robot). Rest
  returns the arm to the robot's own stowed pose (no saved rest pose), is refused when the way
  there passes through them, and the wheels wait for it.
- The battery warning starts at 10.5 V.
- Theme colours come from src/theme/palettes.ts through Tamagui's theme builder
  (`themes.input.ts` generates `themes.ts`).
- The UI is designed as an Artifact mock-up and approved before it is built.
- Tablet-side 3D RGB-D + LiDAR VSLAM runs natively on Android (`modules/vslam/`) using each robot's
  stock RGB-D, 2D LiDAR (`/scan_raw` / `/scan`), `/odom`, `/imu` and `camera_info` topics over a
  dedicated rosbridge CBOR WebSocket so control traffic is never blocked. It is accessed as a `Map`
  option in Drive's `Feed` selector (alongside `RGB` and `IR`), continues mapping in the background
  when switching feeds, always uses a top-down 3rd-person chase camera with a live 360° LiDAR scan
  ring over the true-color 3D voxel map, and supports saving/reloading maps and `.ply` export.

## Invariants (verify every run)

1. Never call `/ros_robot_controller/bus_servo/get_state` on any robot. An unanswered read hangs the
   motor driver until the robot is rebooted.
2. Never leave a robot moving: leaving a control screen, backgrounding the app, a failing link
   and STOP all end walking or driving. The ROSOrin keeps its last velocity until told otherwise
   and has no timeout of its own, so the app tells it to stop on the first missed link probe.
3. STOP is reachable on every screen; STOP ALL on the dashboard stops every connected robot.
4. A mode the app enters is kept alive by heartbeats only while the app is connected; the robot
   exits it on its own when they stop.

## Threat model

A trusted local network with the owner's own robots. rosbridge and web_video_server have no
authentication; the app adds none. Findings that hold only against an attacker on the LAN are not
raised.

## Performance priorities

Control latency and smoothness first, then video. Battery: 3S packs, recharge below 10 V; a low
battery can look like an app regression.
