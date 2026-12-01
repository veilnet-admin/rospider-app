import { router, usePathname } from 'expo-router'
import { Text, View, XStack, YStack } from 'tamagui'

import { usePalette } from '@/hooks/usePalette'
import { backToFleet, robotHref, switchRobot, type RobotTab } from '@/navigation'
import { useRobot, useRobots, useSession, useSessionState } from '@/ros/FleetProvider'
import type { RobotSession } from '@/ros/session'
import { batteryReading } from '@/ros/telemetry'

import { StopButton } from './Buttons'
import { BackIcon, BatteryIcon, CaretIcon, RobotGlyph } from './icons'
import { Mono } from './Panel'

const TAB_LABEL: Record<RobotTab, string> = { drive: 'Drive', actions: 'Actions', modes: 'Modes', sensors: 'Sensors' }

// the bar above a robot's screens; the robot switcher it opens is drawn by the layout,
// over the whole screen, since Android gives a view no touches outside its parent
const TOP_BAR_H = 64

export function RobotTopBar({ switching, onSwitch }: { switching: boolean; onSwitch: (open: boolean) => void }) {
  const session = useRobot()
  const state = useSessionState(session)
  const pathname = usePathname()
  const { ink, warnInk } = usePalette()
  const { entry, profile } = session
  const tabs: RobotTab[] = profile.actions ? ['drive', 'actions', 'modes', 'sensors'] : ['drive', 'modes', 'sensors']
  const online = state.status === 'connected'
  const battery = batteryReading(state.batteryMv)
  const link = online ? (state.rtt !== null ? `${state.rtt} ms` : '…') : state.status === 'connecting' ? 'Connecting' : 'Reconnecting'

  return (
    <View z={10}>
      <XStack h={TOP_BAR_H} items="center" gap="3" pl="2" pr="3" bg="background" borderBottomWidth={1} borderColor="border-color">
        <XStack h={48} items="center" gap="1.5" pl="2" pr="3" rounded="lg" role="button" aria-label="Back to the fleet" onPress={() => {
            session.halt()
            onSwitch(false)
            backToFleet()
          }}>
          <BackIcon color={ink} />
          <Text fontSize="base" fontWeight="600">
            Fleet
          </Text>
        </XStack>

        <XStack
          h={48}
          items="center"
          gap="2.5"
          px="3"
          rounded="xl"
          bg="color-2"
          borderWidth={1}
          borderColor="border-color"
          role="button"
          aria-label={`Switch robot. Current: ${entry.name}`}
          aria-expanded={switching}
          onPress={() => onSwitch(!switching)}
        >
          <RobotGlyph body={profile.body} size={28} color={ink} strokeWidth={2.8} />
          <YStack>
            <Text fontSize="base" fontWeight="600">
              {entry.name}
            </Text>
            <Mono fontSize="xs" opacity={0.7}>
              {entry.host}
            </Mono>
          </YStack>
          <CaretIcon size={16} color={ink} up={switching} />
        </XStack>

        <XStack gap="1" p="1" bg="color-2" borderWidth={1} borderColor="border-color" rounded="xl" role="tablist">
          {tabs.map((tab) => {
            const active = pathname === `/robot/${entry.id}/${tab}`
            return (
              <View
                key={tab}
                h={44}
                minW={80}
                px="4"
                items="center"
                justify="center"
                rounded="lg"
                bg={active ? 'accent-background' : 'transparent'}
                role="tab"
                aria-selected={active}
                onPress={() => {
                  onSwitch(false)
                  router.replace(robotHref(entry.id, tab))
                }}
              >
                <Text fontSize="sm" fontWeight={active ? '600' : '500'} color={active ? 'accent-color' : 'color'} opacity={active ? 1 : 0.8}>
                  {TAB_LABEL[tab]}
                </Text>
              </View>
            )
          })}
        </XStack>

        <View flex={1} />

        <XStack h={44} items="center" gap="2" px="3.5" rounded="full" borderWidth={1} borderColor="border-color" role="status" aria-label={`Link ${link}`}>
          <View w={8} h={8} rounded="full" bg={online && state.linkOk ? 'ok-400' : online ? 'warn-400' : 'stop-500'} />
          <Mono fontSize="sm">{link}</Mono>
        </XStack>

        <XStack
          h={44}
          items="center"
          gap="2"
          px="3.5"
          rounded="full"
          borderWidth={1}
          borderColor={battery.low ? 'warn-600' : 'border-color'}
          role="status"
          aria-label={`Battery ${battery.label}${battery.low ? ', low' : ''}`}
        >
          <BatteryIcon color={battery.low ? warnInk : ink} />
          <Mono fontSize="sm" fontWeight={battery.low ? '600' : '400'} style={battery.low ? { color: warnInk } : undefined}>
            {battery.label}
          </Mono>
        </XStack>

        <StopButton
          a11yLabel={`Stop ${entry.name}`}
          onPress={() => {
            onSwitch(false)
            session.stop()
          }}
        />
      </XStack>

    </View>
  )
}

// the robot switcher, drawn by the layout over the screen below the top bar; a tap on
// the scrim closes it
export function RobotSwitcher({ current, onClose }: { current: RobotSession; onClose: () => void }) {
  const robots = useRobots()
  return (
    <>
      {/* below the top bar, so STOP and the tabs act on the first tap; the scrim's background
          also stops a joystick under it from taking a drag */}
      <View position="absolute" t={TOP_BAR_H} l={0} r={0} b={0} z={20} bg="rgba(0,0,0,0.25)" aria-label="Close the robot list" onPress={onClose} />
      <YStack position="absolute" t={60} l={110} w={320} p="2" gap="1" z={21} rounded="xl" bg="color-2" borderWidth={1} borderColor="border-color" role="menu">
        {robots.map((entry) => (
          <SwitcherRow
            key={entry.id}
            id={entry.id}
            current={entry.id === current.entry.id}
            onPick={() => {
              onClose()
              if (entry.id !== current.entry.id) {
                current.halt()
                switchRobot(entry.id)
              }
            }}
          />
        ))}
      </YStack>
    </>
  )
}

function SwitcherRow({ id, current, onPick }: { id: string; current: boolean; onPick: () => void }) {
  const session = useSession(id)
  const state = useSessionState(session)
  const { ink } = usePalette()
  if (!session) return null
  const online = state.status === 'connected'
  return (
    <XStack
      h={56}
      items="center"
      gap="3"
      px="3"
      rounded="lg"
      bg={current ? 'color-3' : 'transparent'}
      opacity={online || current ? 1 : 0.55}
      role="menuitem"
      aria-current={current ? 'true' : undefined}
      aria-disabled={!online && !current}
      aria-label={`${session.entry.name}, ${online ? 'online' : 'offline'}`}
      onPress={online || current ? onPick : undefined}
    >
      <RobotGlyph body={session.profile.body} size={26} color={ink} strokeWidth={2.8} />
      <YStack flex={1}>
        <Text fontSize="base" fontWeight="600">
          {session.entry.name}
        </Text>
        <Mono fontSize="xs" opacity={0.7}>
          {session.entry.host}
        </Mono>
      </YStack>
      <View w={8} h={8} rounded="full" bg={online ? 'ok-400' : 'surface-500'} />
    </XStack>
  )
}
