import { useState } from "react";
import { Text, View, XStack, YStack } from "tamagui";

import { PrimaryButton, SecondaryButton } from "@/components/Buttons";
import { ModeIcon, TargetIcon, isModeIconKind } from "@/components/icons";
import { MjpegView } from "@/components/MjpegView";
import { GLASS, GLASS_BORDER, OVERLAY_INK } from "@/components/Overlay";
import { Mono, Muted, Panel, PanelTitle } from "@/components/Panel";
import { ValueSlider } from "@/components/ValueSlider";
import { usePalette } from "@/hooks/usePalette";
import { useThrottled } from "@/hooks/useThrottled";
import type { LidarBehavior } from "@/ros/commands";
import { useRobot, useSessionState } from "@/ros/FleetProvider";
import type { ModeDef } from "@/ros/profiles";

const DEFAULT_TOLERANCE = 0.5;

const LIDAR_BEHAVIORS: { value: LidarBehavior; label: string; caption: string }[] = [
  { value: 1, label: "Avoid", caption: "Walks and steers around obstacles" },
  { value: 2, label: "Follow", caption: "Keeps its distance behind the nearest object" },
  { value: 3, label: "Guard", caption: "Stays put and turns to face what approaches" },
];

export default function Modes() {
  const session = useRobot();
  const { robot, profile } = session;
  const { activeMode, stopped, status, linkOk } = useSessionState(session);
  // what this screen started, keyed to the mode it belongs to, so a mode that ends takes it along
  const [runningFor, setRunningFor] = useState<string | null>(null);
  const [busy, setBusy] = useState<string | null>(null);
  const [error, setError] = useState<string | null>(null);
  const [behavior, setBehavior] = useState<LidarBehavior>(1);
  const [tolerance, setTolerance] = useState(DEFAULT_TOLERANCE);
  const [target, setTarget] = useState<{ mode: string; rgb: string } | null>(null);

  const modes = profile.modes;
  const mode = activeMode;
  const running = mode !== null && runningFor === mode.id;
  const targetRgb = mode && target?.mode === mode.id ? target.rgb : null;
  const setRunning = (on: boolean) => setRunningFor(on && mode ? mode.id : null);
  const columns = Math.ceil(modes.length / 2);

  const start = async (next: ModeDef) => {
    setBusy(next.id);
    setError(null);
    // each mode starts from the robot's own colour tolerance
    setTolerance(DEFAULT_TOLERANCE);
    try {
      await session.enterMode(next);
      if (next.kind === "lidar") await robot.setLidarBehavior(next, behavior);
      else if (next.kind !== "trajectory") await robot.setModeRunning(next, true);
      setRunningFor(next.kind !== "trajectory" ? next.id : null);
      // the slider shows the default: make the robot's node agree, best-effort. It goes
      // through the slider's own throttle, which delivers its latest value last, so a value
      // still queued from before cannot land after it
      if (next.kind === "color") {
        setTolerance(DEFAULT_TOLERANCE);
        sendTolerance(next, DEFAULT_TOLERANCE);
      }
    } catch (e) {
      setError(`${next.name} did not start: ${e instanceof Error ? e.message : "unknown error"}`);
    } finally {
      setBusy(null);
    }
  };

  const togglePause = async () => {
    if (!mode) return;
    const next = !running;
    try {
      if (mode.kind === "lidar") await robot.setLidarBehavior(mode, next ? behavior : 0);
      else await robot.setModeRunning(mode, next);
      setRunning(next);
    } catch (e) {
      setError(e instanceof Error ? e.message : "Request failed");
    }
  };

  const pickBehavior = async (value: LidarBehavior) => {
    setBehavior(value);
    if (running && mode) await robot.setLidarBehavior(mode, value).catch(() => {});
  };

  const sendTolerance = useThrottled((target: ModeDef, value: number) => {
    robot.setColorThreshold(target, value).catch(() => {});
  }, 200);

  const pickColor = (x: number, y: number) => {
    if (!mode || mode.kind !== "color") return;
    const picked = mode;
    robot
      .setTargetPoint(picked, x, y)
      .then(() => new Promise((resolve) => setTimeout(resolve, 1200)))
      .then(() => robot.getTargetColor(picked))
      .then((res) => {
        if (res.success) setTarget({ mode: picked.id, rgb: `rgb(${res.message})` });
      })
      .catch(() => {});
  };

  if (!mode) {
    return (
      <YStack flex={1} p="6" gap="4">
        <XStack h={44} items="center" gap="4">
          <Text fontSize="xl" fontWeight="600">
            Pick a mode
          </Text>
          <Muted flex={1} fontSize="base">
            One runs at a time. Drive controls lock while it runs, and STOP ends it.
          </Muted>
          {error ? (
            <Text fontSize="sm" color="stop-400">
              {error}
            </Text>
          ) : null}
        </XStack>
        {[0, 1].map((row) => (
          <XStack key={row} flex={1} gap="4">
            {modes.slice(row * columns, row * columns + columns).map((m) => (
              <ModeCard key={m.id} mode={m} busy={busy === m.id} disabled={stopped || busy !== null || status !== "connected" || !linkOk} onStart={() => start(m)} />
            ))}
          </XStack>
        ))}
      </YStack>
    );
  }

  // connected: the app keeps beating; with a failing link the robot may not hear the beats
  const beating = status === "connected";
  const statusLabel = running ? "Running" : mode.kind === "trajectory" ? "Ready" : "Paused";

  return (
    <YStack flex={1} p="6" gap="5">
      <XStack h={56} items="center" gap="3.5">
        <IconTile kind={mode.id} />
        <Text fontSize="2xl" fontWeight="600">
          {mode.name}
        </Text>
        <StatusPill label={statusLabel} active={running || mode.kind === "trajectory"} />
        <View flex={1} />
        {error ? (
          <Text maxW={360} fontSize="sm" color="stop-400" numberOfLines={2}>
            {error}
          </Text>
        ) : null}
        {mode.kind !== "trajectory" ? <SecondaryButton size="md" label={running ? "Pause" : "Resume"} onPress={togglePause} /> : null}
        <SecondaryButton size="md" label="Exit mode" onPress={() => session.exitMode()} />
      </XStack>

      <XStack flex={1} minH={0} gap="5">
        <YStack flex={1} minW={0} rounded="2xl" overflow="hidden" borderWidth={1} borderColor="border-color" bg="video" items="center" justify="center">
          {mode.feed ? (
            <MjpegView url={session.videoUrl(mode.feed)} onTap={mode.kind === "color" ? pickColor : undefined} reloadKey={status} />
          ) : (
            <Text theme="dark" maxW={360} p="6" fontSize="lg" lineHeight={1.5} text="center" color="color" opacity={0.85}>
              {mode.kind === "lidar" ? "The robot is using its LiDAR. Watch the scan on the Sensors tab." : mode.hint}
            </Text>
          )}
          {mode.feed ? (
            <View theme="dark" position="absolute" l={14} t={14} h={32} px="3" justify="center" rounded="lg" bg={GLASS} borderWidth={1} borderColor={GLASS_BORDER}>
              <Mono fontSize="xs" opacity={0.85}>
                {mode.feed}
              </Mono>
            </View>
          ) : null}
          {mode.feed && mode.hint ? (
            <XStack theme="dark" position="absolute" l={14} b={14} h={40} px="3.5" gap="2.5" items="center" rounded="lg" bg={GLASS} borderWidth={1} borderColor={GLASS_BORDER} pointerEvents="none">
              {mode.kind === "color" ? <TargetIcon color={OVERLAY_INK} /> : null}
              <Text fontSize="sm" color="color">
                {mode.hint}
              </Text>
            </XStack>
          ) : null}
        </YStack>

        <YStack w={320} gap="4">
          {mode.kind === "color" ? (
            <>
              <Panel p="5" gap="3.5">
                <PanelTitle>Target color</PanelTitle>
                <XStack items="center" gap="3.5">
                  <View
                    w={56}
                    h={56}
                    rounded="xl"
                    borderWidth={2}
                    borderColor="border-color"
                    bg="color-1"
                    style={targetRgb ? { backgroundColor: targetRgb } : undefined}
                  />
                  <YStack flex={1} gap="1">
                    <Text fontSize="base" fontWeight="500">
                      {targetRgb ? "Picked from the image" : "Not picked yet"}
                    </Text>
                    <Mono fontSize="sm" opacity={0.68}>
                      {targetRgb ?? "Tap the image to pick"}
                    </Mono>
                  </YStack>
                </XStack>
              </Panel>
              <Panel p="5">
                <ValueSlider
                  label="Color tolerance"
                  value={tolerance}
                  min={0}
                  max={1}
                  step={0.05}
                  display={tolerance.toFixed(2)}
                  rangeLabels={["0.00", "1.00"]}
                  // locked while a mode starts, so the default it ends on is what the robot runs
                  disabled={busy !== null}
                  onChange={(v) => {
                    setTolerance(v);
                    sendTolerance(mode, v);
                  }}
                />
              </Panel>
            </>
          ) : null}

          {mode.kind === "lidar" ? (
            <Panel p="5" gap="2.5">
              <PanelTitle>Behavior</PanelTitle>
              {LIDAR_BEHAVIORS.map((b) => {
                const selected = b.value === behavior;
                return (
                  <YStack
                    key={b.value}
                    minH={64}
                    justify="center"
                    gap="0.5"
                    px="3.5"
                    py="2.5"
                    rounded="xl"
                    bg="color-1"
                    borderWidth={selected ? 2 : 1}
                    borderColor={selected ? "accent-background" : "border-color"}
                    role="radio"
                    aria-checked={selected}
                    onPress={() => pickBehavior(b.value)}
                  >
                    <Text fontSize="base" fontWeight="600">
                      {b.label}
                    </Text>
                    <Muted>{b.caption}</Muted>
                  </YStack>
                );
              })}
            </Panel>
          ) : null}

          {mode.kind === "trajectory" ? (
            <Panel p="5" gap="3">
              <PanelTitle>Drawing</PanelTitle>
              <Muted>Start drawing, move your hand along the path in front of the camera, then stop.</Muted>
              <PrimaryButton size="md" label="Start drawing" onPress={() => robot.startTrajectory().then(() => setRunning(true)).catch(() => {})} />
              <SecondaryButton size="md" label="Stop" onPress={() => robot.stopTrajectory().then(() => setRunning(false)).catch(() => {})} />
            </Panel>
          ) : null}

          <View flex={1} />

          <YStack gap="1.5" px="5" py="4" rounded="2xl" bg="color-1" borderWidth={1} borderColor="border-color">
            <XStack items="center" gap="2.5">
              <View w={8} h={8} rounded="full" bg={beating && linkOk ? "accent-background" : "warn-500"} />
              <Text fontSize="sm" fontWeight="600">
                {!beating ? "Heartbeat paused" : linkOk ? "Heartbeat active" : "Link unsteady"}
              </Text>
            </XStack>
            <Muted>
              {!beating
                ? "The link to the robot is down. Unless it comes back, the mode exits on its own within 5 s."
                : linkOk
                  ? "The app checks in every 2 s. If the tablet drops off the network, the mode exits on its own within 5 s."
                  : "The robot may not be hearing the app's check-ins. If it misses them for 5 s, the mode exits on its own."}
            </Muted>
          </YStack>
        </YStack>
      </XStack>
    </YStack>
  );
}

function IconTile({ kind }: { kind: string }) {
  const { accent } = usePalette();
  return (
    <View w={48} h={48} rounded="lg" items="center" justify="center" bg="color-1" borderWidth={1} borderColor="border-color">
      <ModeIcon kind={isModeIconKind(kind) ? kind : "line"} color={accent} />
    </View>
  );
}

function StatusPill({ label, active }: { label: string; active: boolean }) {
  return (
    <XStack h={32} items="center" gap="2" px="3.5" rounded="full" borderWidth={1} borderColor={active ? "accent-background" : "stop-400"} role="status">
      <View w={8} h={8} rounded="full" bg={active ? "accent-background" : "stop-400"} />
      <Text fontSize="sm" fontWeight="600" color={active ? "accent-background" : "stop-400"}>
        {label}
      </Text>
    </XStack>
  );
}

function ModeCard({ mode, busy, disabled, onStart }: { mode: ModeDef; busy: boolean; disabled: boolean; onStart: () => void }) {
  return (
    <Panel flex={1} p="5" gap="3.5" rounded="3xl">
      <XStack items="center" justify="space-between">
        <IconTile kind={mode.id} />
        <XStack h={28} items="center" px="3" rounded="full" borderWidth={1} borderColor="border-color">
          <Text fontSize="xs" color="color" opacity={0.85}>
            {mode.uses}
          </Text>
        </XStack>
      </XStack>
      <YStack gap="1.5">
        <Text fontSize="xl" fontWeight="600">
          {mode.name}
        </Text>
        <Muted fontSize="base">{mode.description}</Muted>
      </YStack>
      <View flex={1} />
      <PrimaryButton size="md" label={busy ? "Starting…" : "Start"} disabled={disabled} onPress={onStart} />
    </Panel>
  );
}
