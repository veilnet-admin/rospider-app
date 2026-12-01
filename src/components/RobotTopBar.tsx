import { router, usePathname, type Href } from 'expo-router'
import { useState } from 'react'
import { Text, View, XStack, YStack } from 'tamagui'

import { usePalette } from '@/hooks/usePalette'
import { useFleet, useRobot, useRobots, useSessionState } from '@/ros/FleetProvider'
import { PROFILES } from '@/ros/profiles'
import type { RobotSession } from '@/ros/session'
import { batteryReading } from '@/ros/telemetry'

import { BackIcon, BatteryIcon, CaretIcon, RobotGlyph, StopIcon } from './icons'
import { Mono } from './Panel'

type Tab = 'drive' | 'actions' | 'modes' | 'sensors'

const TAB_LABEL: Record<Tab, string> = { drive: 'Drive', actions: 'Actions', modes: 'Modes', sensors: 'Sensors' }

export const robotHref = (id: string, tab: Tab = 'drive') => `/robot/${id}/${tab}` as Href

export function RobotTopBar() {
  const session = useRobot()
  const state = useSessionState(session)
  const pathname = usePathname()
  const { ink } = usePalette()
  const [switching, setSwitching] = useState(false)
  const { entry, profile } = session
  const tabs: Tab[] = profile.actions ? ['drive', 'actions', 'modes', 'sensors'] : ['drive', 'modes', 'sensors']
  const online = state.status === 'connected'
  const battery = batteryReading(state.batteryMv)

  return (
    <View z={10}>
      <XStack h={64} items="center" gap="3" pl="2" pr="3" bg="background" borderBottomWidth={1} borderColor="border-color">
        <XStack h={48} items="center" gap="1.5" pl="2" pr="3" rounded="lg" role="button" aria-label="Back to the fleet" onPress={() => router.replace('/')}>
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
          onPress={() => setSwitching((s) => !s)}
        >
          <RobotGlyph body={profile.body} size={28} color={ink} strokeWidth={2.8} />
          <YStack>
            <Text fontSize="base" fontWeight="600" lineHeight={18}>
              {entry.name}
            </Text>
            <Mono fontSize="xs" opacity={0.7} lineHeight={14}>
              {entry.host}
            </Mono>
          </YStack>
          <CaretIcon size={16} color={ink} up={switching} />
        </XStack>

        <XStack gap="1" p="1" bg="color-2" borderWidth={1} borderColor="border-color" rounded="xl" role="tablist">
          {tabs.map((tab) => {
            const href = robotHref(entry.id, tab)
            const active = pathname === href
            return (
              <View
                key={tab}
                theme={active ? 'accent' : undefined}
                h={44}
                minW={80}
                px="4"
                items="center"
                justify="center"
                rounded="lg"
                bg={active ? 'accent-background' : 'transparent'}
                role="tab"
                aria-selected={active}
                onPress={() => router.replace(href)}
              >
                <Text fontSize="sm" fontWeight={active ? '600' : '500'} color={active ? 'accent-color' : 'color'} opacity={active ? 1 : 0.8}>
                  {TAB_LABEL[tab]}
                </Text>
              </View>
            )
          })}
        </XStack>

        <View flex={1} />

        <XStack h={44} items="center" gap="2" px="3.5" rounded="full" borderWidth={1} borderColor="border-color" role="status" aria-label="Link">
          <View w={8} h={8} rounded="full" bg={online && state.linkOk ? 'ok-400' : online ? 'warn-400' : 'stop-500'} />
          <Mono fontSize="sm">{online ? (state.rtt !== null ? `${state.rtt} ms` : '…') : state.status === 'connecting' ? 'Connecting' : 'Reconnecting'}</Mono>
        </XStack>

        <XStack h={44} items="center" gap="2" px="3.5" rounded="full" borderWidth={1} borderColor={battery.low ? 'warn-600' : 'border-color'} role="status" aria-label="Battery">
          <BatteryIcon color={battery.low ? '#fbbf24' : ink} />
          <Mono fontSize="sm" fontWeight={battery.low ? '600' : '400'} color={battery.low ? 'warn-400' : 'color'}>
            {battery.label}
          </Mono>
        </XStack>

        <XStack h={48} items="center" gap="2" px="5" rounded="xl" bg="stop-700" scale="press:0.97" role="button" aria-label={`Stop ${entry.name}`} onPress={() => session.stop()}>
          <StopIcon color="#ffffff" />
          <Text fontSize="base" fontWeight="700" letterSpacing={1} color="white">
            STOP
          </Text>
        </XStack>
      </XStack>

      {switching ? <RobotSwitcher current={session} onClose={() => setSwitching(false)} /> : null}
    </View>
  )
}

function RobotSwitcher({ current, onClose }: { current: RobotSession; onClose: () => void }) {
  const fleet = useFleet()
  const robots = useRobots()
  return (
    <YStack position="absolute" t={60} l={110} w={320} p="2" gap="1" rounded="xl" bg="color-2" borderWidth={1} borderColor="border-color" role="menu">
      {robots.map((entry) => (
        <SwitcherRow
          key={entry.id}
          session={fleet.session(entry.id)}
          current={entry.id === current.entry.id}
          onPick={() => {
            onClose()
            if (entry.id !== current.entry.id) {
              current.halt()
              router.replace(robotHref(entry.id))
            }
          }}
        />
      ))}
    </YStack>
  )
}

function SwitcherRow({ session, current, onPick }: { session: RobotSession | undefined; current: boolean; onPick: () => void }) {
  const state = useSessionState(session)
  const { ink } = usePalette()
  if (!session) return null
  const online = state.status === 'connected'
  return (
    <XStack h={56} items="center" gap="3" px="3" rounded="lg" bg={current ? 'color-3' : 'transparent'} opacity={online || current ? 1 : 0.55} role="menuitem" onPress={online || current ? onPick : undefined}>
      <RobotGlyph body={PROFILES[session.entry.type].body} size={26} color={ink} strokeWidth={2.8} />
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
