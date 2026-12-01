import { useRef, useState } from "react";
import { ScrollView, useWindowDimensions } from "react-native";
import { Text, View, XStack, YStack } from "tamagui";

import { AddCard } from "@/components/fleet/AddCard";
import { FleetCard } from "@/components/fleet/FleetCard";
import { FleetIcon, PlusIcon, StopIcon } from "@/components/icons";
import { Muted } from "@/components/Panel";
import { usePalette } from "@/hooks/usePalette";
import { useFleet, useRobots } from "@/ros/FleetProvider";
import { useAllSessionStates } from "@/hooks/useAllSessionStates";

const PAD = 24;
const GAP = 20;
const CARD_MAX = 440;

export default function FleetScreen() {
  const fleet = useFleet();
  const robots = useRobots();
  const states = useAllSessionStates();
  const { accent, ink } = usePalette();
  const { width } = useWindowDimensions();
  const [adding, setAdding] = useState(false);
  const scroller = useRef<ScrollView>(null);

  // a little of the next card always shows, so the row reads as scrollable
  const cardWidth = Math.min(CARD_MAX, Math.floor((width - PAD * 2 - GAP * 2) / 2.6));
  const online = states.filter((s) => s.status === "connected").length;
  const empty = robots.length === 0;
  const summary = empty ? "No robots yet" : `${robots.length} ${robots.length === 1 ? "robot" : "robots"} · ${online} online`;

  const openAdd = () => {
    setAdding(true);
    requestAnimationFrame(() => scroller.current?.scrollToEnd({ animated: true }));
  };

  return (
    <YStack flex={1} bg="background">
      <XStack h={72} items="center" gap="4" px="6" borderBottomWidth={1} borderColor="border-color">
        <FleetIcon color={accent} />
        <YStack gap="0.5">
          <Text fontSize="xl" fontWeight="600">
            Fleet
          </Text>
          <Muted>{summary}</Muted>
        </YStack>
        <View flex={1} />
        {!empty ? (
          <XStack h={48} items="center" gap="2" px="4" rounded="xl" bg="color-2" borderWidth={1} borderColor="border-color" role="button" onPress={openAdd}>
            <PlusIcon color={ink} />
            <Text fontSize="base" fontWeight="600">
              Add robot
            </Text>
          </XStack>
        ) : null}
        <XStack
          h={52}
          items="center"
          gap="2.5"
          px="5"
          rounded="xl"
          bg="stop-700"
          opacity={online > 0 ? 1 : 0.5}
          scale="press:0.97"
          role="button"
          aria-label="Stop every connected robot"
          onPress={() => fleet.stopAll()}
        >
          <StopIcon color="#ffffff" />
          <Text fontSize="base" fontWeight="700" letterSpacing={1} color="white">
            STOP ALL
          </Text>
        </XStack>
      </XStack>

      <ScrollView
        ref={scroller}
        horizontal
        snapToInterval={cardWidth + GAP}
        decelerationRate="fast"
        showsHorizontalScrollIndicator={false}
        contentContainerStyle={{ padding: PAD, gap: GAP, flexGrow: 1, justifyContent: empty ? "center" : "flex-start" }}
        keyboardShouldPersistTaps="handled"
      >
        {robots.map((entry) => (
          <View key={entry.id} w={cardWidth}>
            <FleetCard entry={entry} />
          </View>
        ))}
        <View w={cardWidth}>
          <AddCard open={adding || empty} onOpen={openAdd} onClose={() => setAdding(false)} canCancel={!empty} />
        </View>
      </ScrollView>
    </YStack>
  );
}
