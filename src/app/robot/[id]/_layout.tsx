import { Redirect, Slot, useLocalSearchParams } from "expo-router";
import { Text, View, YStack } from "tamagui";

import { PrimaryButton } from "@/components/Buttons";
import { StopIcon } from "@/components/icons";
import { RobotTopBar } from "@/components/RobotTopBar";
import { usePalette } from "@/hooks/usePalette";
import { RobotProvider, useFleet, useRobot, useRobots, useSessionState } from "@/ros/FleetProvider";

export default function RobotLayout() {
  const { id } = useLocalSearchParams<{ id: string }>();
  const fleet = useFleet();
  // re-render when the fleet changes, so a removed robot leaves its screens
  useRobots();
  const session = fleet.session(id);

  if (!session) return <Redirect href="/" />;

  return (
    <RobotProvider value={session}>
      <YStack flex={1} bg="background">
        <RobotTopBar />
        <YStack flex={1} minH={0}>
          <Slot />
          <StoppedOverlay />
        </YStack>
      </YStack>
    </RobotProvider>
  );
}

function StoppedOverlay() {
  const session = useRobot();
  const { stopped } = useSessionState(session);
  const { stop } = usePalette();
  if (!stopped) return null;
  return (
    <YStack theme="dark" position="absolute" t={0} l={0} r={0} b={0} items="center" justify="center" bg="rgba(5, 6, 8, 0.86)" z={4} role="alert">
      <YStack w={460} items="center" gap="3.5" p="8" rounded="3xl" bg="color-2" borderWidth={1} borderColor="border-color">
        <View w={64} h={64} rounded="full" items="center" justify="center" bg="color-1">
          <StopIcon size={32} color={stop} />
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
