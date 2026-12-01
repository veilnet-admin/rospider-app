import { Slot, useGlobalSearchParams } from "expo-router";
import { useEffect, useState } from "react";
import { Text, View, YStack } from "tamagui";

import { PrimaryButton } from "@/components/Buttons";
import { StopIcon } from "@/components/icons";
import { RobotSwitcher, RobotTopBar } from "@/components/RobotTopBar";
import { colorTokens } from "@/theme/palettes";
import { backToFleet } from "@/navigation";
import { RobotProvider, useRobot, useRobots, useSession, useSessionState } from "@/ros/FleetProvider";

export default function RobotLayout() {
  // the focused robot route's id: replacing one robot's screens with another's keeps this layout
  const { id } = useGlobalSearchParams<{ id: string }>();
  // the robot's current session: an edit replaces it, removing the robot ends it
  const session = useSession(id);
  const known = useRobots().some((r) => r.id === id);
  const [switching, setSwitching] = useState(false);

  // a robot removed from the fleet takes its screens with it; one whose session is still
  // opening is waited for
  useEffect(() => {
    if (!known) backToFleet();
  }, [known]);

  if (!session) return null;

  return (
    <RobotProvider value={session}>
      <YStack flex={1} bg="background">
        <RobotTopBar switching={switching} onSwitch={setSwitching} />
        <YStack flex={1} minH={0}>
          <Slot />
          <StoppedOverlay />
        </YStack>
        {switching ? <RobotSwitcher current={session} onClose={() => setSwitching(false)} /> : null}
      </YStack>
    </RobotProvider>
  );
}

function StoppedOverlay() {
  const session = useRobot();
  const { stopped } = useSessionState(session);
  if (!stopped) return null;
  return (
    <YStack theme="dark" position="absolute" t={0} l={0} r={0} b={0} items="center" justify="center" bg="rgba(5, 6, 8, 0.86)" z={4} role="alert">
      <YStack w={460} items="center" gap="3.5" p="8" rounded="3xl" bg="color-2" borderWidth={1} borderColor="border-color">
        <View w={64} h={64} rounded="full" items="center" justify="center" bg="color-1">
          <StopIcon size={32} color={colorTokens["stop-400"]} />
        </View>
        <Text fontSize="2xl" fontWeight="600">
          {session.entry.name} stopped
        </Text>
        <Text fontSize="base" lineHeight={1.5} text="center" color="color" opacity={0.85}>
          Motion, actions and modes are halted. Controls stay locked until you resume.
        </Text>
        <YStack self="stretch" mt="2">
          <PrimaryButton label="Resume control" onPress={() => session.resume()} />
        </YStack>
      </YStack>
    </YStack>
  );
}
