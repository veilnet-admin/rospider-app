import { useEffect, useRef, useState } from "react";
import Svg, { Circle, Path } from "react-native-svg";
import { Text, View, XStack, YStack } from "tamagui";

import { ARM_LEFT_W, ARM_RIGHT_W, ArmWheelsLeft, ArmWheelsRight } from "@/components/drive/ArmControls";
import { DepthSwitch } from "@/components/drive/DepthSwitch";
import { LidarMini } from "@/components/drive/LidarMini";
import { OtherCamera } from "@/components/drive/OtherCamera";
import { SavedMapsDrawer } from "@/components/drive/SavedMapsDrawer";
import {
  CameraSwitch,
  LidarSwitch,
  MapRecenterButton,
  MapsManagerButton,
  VslamBackgroundBadge,
  VslamCameraPip,
  VslamMetricsStrip,
  VslamTrackingControls,
} from "@/components/drive/VslamControls";
import { Joystick } from "@/components/Joystick";
import { MjpegView } from "@/components/MjpegView";
import { ChipGroup, Glass, GLASS, GLASS_BORDER, GLASS_LIGHT } from "@/components/Overlay";
import { PanelTitle } from "@/components/Panel";
import { RobotGlyph } from "@/components/icons";
import { useArmJoints } from "@/hooks/useArmJoints";
import type { Gait, Stance } from "@/ros/commands";
import { useRobot, useSessionState, useVslamState } from "@/ros/FleetProvider";
import { controlsBlocked, type RobotSession } from "@/ros/session";
import { NativeVslamMapView, type VslamStats } from "../../../../modules/vslam";
import { colorTokens } from "@/theme/palettes";
import { DriveShaper, sameCommand, ZERO, type Command } from "@/motion/shaping";

type Speed = "slow" | "normal" | "fast";
type Feed = "rgb" | "ir" | "map";
// what the sticks drive on a robot with an arm
type Controls = "walk" | "arm";

const SPEED_SCALE: Record<Speed, number> = { slow: 0.25, normal: 0.5, fast: 1 };

// the control loop: about 15 times a second
const TICK_MS = 66;
// a walker's gait restarts on each new command: about four a second at most
const WALK_MIN_INTERVAL_MS = 200;
// a rover's ramp: m/s² and rad/s²
const ROVER_ACCEL = { linear: 0.5, angular: 1.5 };

const EDGE = 16;
const MOVE_CARD_W = 228;
const TURN_CARD_W = 268;
const LIDAR_W = 228;

// Keying DriveScreen by robot id guarantees clean local UI state (follow, confirmReset, drawer) on A -> B -> A switches
export default function Drive() {
  const session = useRobot();
  return <DriveScreen key={session.entry.id} session={session} />;
}

function DriveScreen({ session }: { session: RobotSession }) {
  const { robot, profile } = session;
  const state = useSessionState(session);
  const vslam = useVslamState(session);
  const [feed, setFeed] = useState<Feed>("rgb");
  const [depth, setDepth] = useState(false);
  // the depth stream failed to load: the switch says so until it is tried again
  const [depthMissing, setDepthMissing] = useState(false);
  const [follow, setFollow] = useState(true);
  const [showPip, setShowPip] = useState(true);
  const [showLidar, setShowLidar] = useState(true);
  const [mapsOpen, setMapsOpen] = useState(false);
  const [speed, setSpeed] = useState<Speed>("normal");
  const [gait, setGait] = useState<Gait>("tripod");
  const [stance, setStance] = useState<Stance>("middle");
  const [command, setCommand] = useState<Command>(ZERO);
  const [controls, setControls] = useState<Controls>("walk");

  const stick = useRef({ x: 0, y: 0, turn: 0 });
  const blocked = controlsBlocked(state);
  const armMode = profile.arm && controls === "arm";
  const locked = blocked || armMode;
  const arm = useArmJoints(session, armMode && !blocked);

  const switchControls = (next: Controls) => {
    if (next === controls) return;
    // the sticks change meaning: stop walking first
    stick.current = { x: 0, y: 0, turn: 0 };
    session.halt();
    setControls(next);
  };
  // what the loop needs from this render; the session's own state it reads directly, so a
  // STOP or a failing link locks the sticks on the very next tick
  const live = useRef({ armMode, scale: SPEED_SCALE[speed] });
  useEffect(() => {
    live.current = { armMode, scale: SPEED_SCALE[speed] };
  }, [armMode, speed]);

  // the drive loop: shapes the sticks into commands and sends them
  useEffect(() => {
    const shaper =
      profile.driveStyle === "stream"
        ? new DriveShaper({ limits: profile.limits, style: "stream", accel: ROVER_ACCEL })
        : new DriveShaper({ limits: profile.limits, style: "changes", minIntervalMs: WALK_MIN_INTERVAL_MS });
    let last = performance.now();
    let wasLocked = false;
    let shown = ZERO;
    const show = (cmd: Command) => {
      if (sameCommand(cmd, shown)) return;
      shown = cmd;
      setCommand(cmd);
    };
    const timer = setInterval(() => {
      const now = performance.now();
      const dt = now - last;
      last = now;
      if (live.current.armMode || controlsBlocked(session.getState())) {
        if (!wasLocked) {
          shaper.reset();
          show(ZERO);
        }
        wasLocked = true;
        return;
      }
      wasLocked = false;
      const out = shaper.tick(stick.current, live.current.scale, dt);
      if (!out) return;
      const sent = out.kind === "stop" ? robot.stopMotion() : robot.drive(out.cmd.vx, out.cmd.vy, out.cmd.wz);
      // a walker's command that could not be sent is tried again on the next tick (it would
      // otherwise count as sent); a rover streams anyway, and a lost link's reconnect stops it
      if (!sent && profile.driveStyle === "changes") shaper.reset();
      show(shaper.current);
    }, TICK_MS);
    // leaving the screen must never leave the robot moving
    return () => {
      clearInterval(timer);
      session.halt();
    };
  }, [session, robot, profile]);

  const changeGait = (next: Gait) => {
    setGait(next);
    robot.setGaitAndStance(next, stance);
  };
  const changeStance = (next: Stance) => {
    setStance(next);
    robot.setGaitAndStance(gait, next);
  };

  // Auto-start VSLAM when entering Map feed while idle & connected
  const switchFeed = (next: Feed) => {
    setFeed(next);
    if (next === "map") {
      if (vslam.available && !vslam.running && !vslam.busy && vslam.stats.status === "idle" && state.status === "connected") {
        session.vslam.start();
      }
    } else {
      setMapsOpen(false);
    }
  };

  // Controller auto-clears lastLoopClosedAt after 3.5 s so render stays pure and robot switches never flash stale toasts
  const loopToast = vslam.lastLoopClosedAt !== null;

  const rgb = feed === "rgb";
  const isMap = feed === "map";

  return (
    <View flex={1} bg="video" overflow="hidden">
      {isMap ? (
        NativeVslamMapView ? (
          <NativeVslamMapView
            style={{ flex: 1 }}
            robotId={session.entry.id}
            follow={follow}
            showLidar={showLidar}
            onFollowChange={(e) => setFollow(e.nativeEvent.follow)}
          />
        ) : (
          <YStack flex={1} items="center" justify="center" bg="video">
            <Text fontSize="base" color="white" opacity={0.75}>
              3D VSLAM Map requires the Android tablet build
            </Text>
          </YStack>
        )
      ) : (
        <MjpegView
          url={session.videoUrl(rgb ? profile.feeds.rgb : profile.feeds.ir)}
          overlayUrl={rgb && depth ? session.videoUrl(profile.feeds.depth) : undefined}
          onOverlayError={() => {
            setDepth(false);
            setDepthMissing(true);
          }}
          reloadKey={state.status}
        />
      )}

      <YStack position="absolute" t={EDGE} l={EDGE} r={mapsOpen ? EDGE * 2 + 348 : EDGE * 2 + LIDAR_W} gap="2.5" items="flex-start" pointerEvents="box-none">
        <XStack flexWrap="wrap" gap="2.5" pointerEvents="box-none">
          <ChipGroup
            label="Feed"
            value={feed}
            onChange={switchFeed}
            options={[
              { value: "rgb", label: "RGB" },
              { value: "ir", label: "IR" },
              { value: "map", label: "Map" },
            ]}
          />
          <ChipGroup
            label="Speed"
            value={speed}
            onChange={setSpeed}
            // the arm's wheels set angles, not speeds
            disabled={armMode}
            options={[
              { value: "slow", label: "Slow" },
              { value: "normal", label: "Normal" },
              { value: "fast", label: "Fast" },
            ]}
          />
          {profile.gait ? (
            <>
              <ChipGroup
                label="Gait"
                value={gait}
                onChange={changeGait}
                disabled={locked}
                options={[
                  { value: "tripod", label: "Tripod" },
                  { value: "ripple", label: "Ripple" },
                ]}
              />
              <ChipGroup
                label="Height"
                value={stance}
                onChange={changeStance}
                disabled={locked}
                options={[
                  { value: "low", label: "Low" },
                  { value: "middle", label: "Mid" },
                  { value: "high", label: "High" },
                ]}
              />
            </>
          ) : null}
          {isMap ? (
            <>
              <CameraSwitch on={showPip} onChange={setShowPip} />
              <LidarSwitch on={showLidar} onChange={setShowLidar} />
              <VslamTrackingControls
                vslam={vslam}
                onToggleRun={() => (vslam.running ? session.vslam.pause() : session.vslam.start())}
                onReset={() => session.vslam.reset()}
              />
              <MapsManagerButton open={mapsOpen} disabled={!vslam.available} onPress={() => setMapsOpen((o) => !o)} />
            </>
          ) : (
            <>
              <DepthSwitch
                on={depth}
                missing={depthMissing}
                onChange={(on) => {
                  setDepth(on);
                  setDepthMissing(false);
                }}
                disabled={!rgb}
              />
              <VslamBackgroundBadge vslam={vslam} onOpenMap={() => switchFeed("map")} />
            </>
          )}
        </XStack>
        {!isMap ? <OtherCamera current={session} /> : null}
        {isMap && loopToast ? (
          <XStack theme="dark" items="center" gap="2" px="3.5" py="2" rounded="xl" bg={GLASS} borderWidth={1} borderColor="ok-600">
            <View w={8} h={8} rounded="full" bg="ok-400" />
            <Text fontSize="xs" fontWeight="600" color="ok-200">
              Loop closure detected — 3D pose graph optimized
            </Text>
          </XStack>
        ) : null}
      </YStack>

      <YStack position="absolute" t={EDGE} r={EDGE} gap="2.5" items="flex-end" pointerEvents="box-none">
        <LidarMini session={session} />
        {isMap && showPip && !mapsOpen ? <VslamCameraPip session={session} /> : null}
      </YStack>

      {isMap && mapsOpen ? <SavedMapsDrawer session={session} onClose={() => setMapsOpen(false)} /> : null}

      {armMode ? (
        <ArmWheelsLeft arm={arm} disabled={blocked} />
      ) : (
        <Glass position="absolute" l={EDGE} b={EDGE} w={MOVE_CARD_W} px="4" pt="3" pb="4" gap="2" items="center" rounded="2xl" bg={GLASS_LIGHT}>
          <XStack self="stretch" items="baseline" justify="space-between">
            <PanelTitle>Move</PanelTitle>
            {profile.driveStyle === "stream" ? (
              <Text fontSize="xs" opacity={0.7}>
                sideways strafes
              </Text>
            ) : null}
          </XStack>
          <Joystick
            width={188}
            height={188}
            knob={64}
            axis="both"
            label="Move joystick"
            disabled={locked}
            onMove={(x, y) => {
              stick.current.x = x;
              stick.current.y = y;
            }}
          />
        </Glass>
      )}

      <YStack
        position="absolute"
        r={EDGE}
        b={EDGE}
        flexDirection={armMode ? "row" : "column"}
        gap="2.5"
        items="flex-end"
        pointerEvents="box-none"
      >
        {isMap && !mapsOpen ? <MapRecenterButton active={follow} onPress={() => setFollow(true)} /> : null}
        {armMode ? (
          <ArmWheelsRight arm={arm} disabled={blocked} />
        ) : (
          <Glass w={TURN_CARD_W} px="4" pt="3" pb="4" gap="2" rounded="2xl" bg={GLASS_LIGHT}>
            <PanelTitle>Turn</PanelTitle>
            <Joystick
              width={TURN_CARD_W - 32}
              height={88}
              knob={64}
              axis="x"
              label="Turn control"
              disabled={locked}
              onMove={(x) => {
                stick.current.turn = x;
              }}
            />
          </Glass>
        )}
      </YStack>

      <YStack position="absolute" b={EDGE} l={EDGE * 2 + (armMode ? ARM_LEFT_W : MOVE_CARD_W)} r={EDGE * 2 + (armMode ? ARM_RIGHT_W : TURN_CARD_W)} items="center" gap="2" pointerEvents="box-none">
        {isMap ? <VslamMetricsStrip vslam={vslam} /> : null}
        <StatusStrip command={command} showSpeeds={!armMode} pose={isMap ? vslam.stats : undefined} />
        {profile.arm ? <ControlsSwitch value={controls} onChange={switchControls} body={profile.body} /> : null}
      </YStack>
    </View>
  );
}

// what the robot is doing: a mode driving it, a failing link, or the speeds it was sent
function StatusStrip({ command, showSpeeds, pose }: { command: Command; showSpeeds: boolean; pose?: VslamStats }) {
  const session = useRobot();
  const { activeMode, linkOk, status } = useSessionState(session);

  if (activeMode) {
    return (
      <XStack theme="dark" items="center" gap="3" h={52} pl="4" pr="1.5" rounded="xl" bg={GLASS} borderWidth={1} borderColor={GLASS_BORDER}>
        <Text fontSize="sm" color="color">
          {activeMode.name} is driving
        </Text>
        <View h={40} px="3" justify="center" rounded="lg" bg="color-3" role="button" onPress={() => session.exitMode()}>
          <Text fontSize="sm" fontWeight="600" color="color">
            Exit mode
          </Text>
        </View>
      </XStack>
    );
  }

  if (status !== "connected" || !linkOk) {
    return (
      <XStack theme="dark" items="center" gap="2.5" h={44} px="4" rounded="xl" bg={GLASS} borderWidth={1} borderColor="warn-600" role="alert">
        <View w={8} h={8} rounded="full" bg="warn-400" />
        <Text fontSize="sm" color="color">
          {status === "connected" ? "Link unstable: the robot was told to stop" : "Reconnecting…"}
        </Text>
      </XStack>
    );
  }

  if (!showSpeeds) return null;

  return (
    <XStack theme="dark" items="center" gap={pose ? "2.5" : "3.5"} h={40} px="3" rounded="lg" bg={GLASS} borderWidth={1} borderColor={GLASS_BORDER}>
      <Readout label="vx" value={command.vx.toFixed(2)} />
      <Readout label="vy" value={command.vy.toFixed(2)} />
      <Readout label="ωz" value={command.wz.toFixed(2)} />
      {pose ? (
        <>
          <View w={1} h={14} bg="rgba(255,255,255,0.16)" />
          <Readout label="x" value={`${pose.x.toFixed(2)}m`} />
          <Readout label="y" value={`${pose.y.toFixed(2)}m`} />
          <Readout label="yaw" value={`${Math.round((pose.yaw * 180) / Math.PI)}°`} />
        </>
      ) : null}
    </XStack>
  );
}

function Readout({ label, value }: { label: string; value: string }) {
  return (
    <XStack gap="1.5">
      <Text fontFamily="mono" fontSize="sm" opacity={0.6}>
        {label}
      </Text>
      <Text fontFamily="mono" fontSize="sm">
        {value}
      </Text>
    </XStack>
  );
}

// Walk or Arm: what the two sticks drive
function ControlsSwitch({ value, onChange, body }: { value: Controls; onChange: (next: Controls) => void; body: "walker" | "rover" }) {
  const options: { value: Controls; label: string }[] = [
    { value: "walk", label: "Walk" },
    { value: "arm", label: "Arm" },
  ];
  return (
    <XStack theme="dark" gap="1" p="1" rounded="xl" bg="rgba(13,15,19,0.85)" borderWidth={1} borderColor="rgba(255,255,255,0.14)" role="radiogroup" aria-label="What the sticks control">
      {options.map((o) => {
        const selected = o.value === value;
        return (
          <XStack
            key={o.value}
            w={140}
            h={52}
            items="center"
            justify="center"
            gap="2"
            rounded="lg"
            bg={selected ? "brand-600" : "transparent"}
            role="radio"
            aria-checked={selected}
            onPress={() => onChange(o.value)}
          >
            {o.value === "walk" ? <RobotGlyph body={body} size={22} color={colorTokens["surface-50"]} strokeWidth={3} /> : <ArmGlyph />}
            <Text fontSize="base" fontWeight="600" color="white">
              {o.label}
            </Text>
          </XStack>
        );
      })}
    </XStack>
  );
}

function ArmGlyph() {
  return (
    <Svg width={22} height={22} viewBox="0 0 24 24" fill="none" stroke={colorTokens["surface-50"]} strokeWidth={1.9} strokeLinecap="round" strokeLinejoin="round">
      <Path d="M3 20h8M7 20v-5l6-6 4 2M17 11l3-3M17 11l3 3" />
      <Circle cx={7} cy={15} r={1.8} />
      <Circle cx={13} cy={9} r={1.8} />
    </Svg>
  );
}
