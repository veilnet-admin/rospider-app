import { router } from 'expo-router'
import { useState } from 'react'
import { Text, View, XStack, YStack } from 'tamagui'

import { useFleet, useRobots, useSessionState } from '@/ros/FleetProvider'
import type { RobotSession } from '@/ros/session'

import { CARD_LOW_RES } from '../fleet/FleetCard'
import { CameraIcon, CaretIcon, CloseIcon } from '../icons'
import { MjpegView } from '../MjpegView'
import { GLASS, GLASS_BORDER } from '../Overlay'
import { robotHref } from '../RobotTopBar'

// another robot's camera in a small window; tapping it takes control of that robot
export function OtherCamera({ current }: { current: RobotSession }) {
  const fleet = useFleet()
  const robots = useRobots()
  const others = robots.filter((r) => r.id !== current.entry.id).map((r) => fleet.session(r.id)).filter((s): s is RobotSession => s !== undefined)
  const [shown, setShown] = useState(true)
  const [pickedId, setPickedId] = useState<string | null>(null)
  const [picking, setPicking] = useState(false)

  if (others.length === 0) return null
  const picked = others.find((s) => s.entry.id === pickedId) ?? others[0]

  if (!shown) {
    return (
      <XStack theme="dark" h={48} items="center" gap="2" px="3.5" rounded="xl" bg={GLASS} borderWidth={1} borderColor={GLASS_BORDER} role="button" onPress={() => setShown(true)}>
        <CameraIcon size={18} color="#f7f8fa" />
        <Text fontSize="sm" fontWeight="600">
          Other cameras
        </Text>
      </XStack>
    )
  }

  return (
    <YStack theme="dark" w={288} rounded="xl" overflow="hidden" bg="rgba(13,15,19,0.88)" borderWidth={1} borderColor="rgba(255,255,255,0.14)" aria-label={`${picked.entry.name} camera`}>
      <XStack items="center" gap="1" pl="3" pr="0.5" py="0.5">
        <LinkDot session={picked} />
        <XStack h={44} items="center" gap="1.5" px="2" rounded="md" role="button" aria-label={`Choose which robot's camera to show. Showing ${picked.entry.name}`} onPress={() => setPicking((p) => !p)}>
          <Text fontSize="sm" fontWeight="600">
            {picked.entry.name}
          </Text>
          {others.length > 1 ? <CaretIcon size={14} color="#a3aab7" up={picking} /> : null}
        </XStack>
        <View flex={1} />
        <View w={44} h={44} items="center" justify="center" rounded="md" role="button" aria-label="Hide the other camera" onPress={() => setShown(false)}>
          <CloseIcon color="#c8cdd6" />
        </View>
      </XStack>
      {picking && others.length > 1 ? (
        <YStack px="1.5" pb="1.5" gap="0.5">
          {others.map((s) => (
            <XStack key={s.entry.id} h={44} items="center" gap="2" px="2.5" rounded="md" bg={s === picked ? 'color-3' : 'transparent'} role="menuitem" onPress={() => {
              setPickedId(s.entry.id)
              setPicking(false)
            }}>
              <LinkDot session={s} />
              <Text fontSize="sm">{s.entry.name}</Text>
            </XStack>
          ))}
        </YStack>
      ) : null}
      <PickedVideo session={picked} onTake={() => {
        current.halt()
        router.replace(robotHref(picked.entry.id))
      }} />
    </YStack>
  )
}

function LinkDot({ session }: { session: RobotSession }) {
  const { status } = useSessionState(session)
  return <View w={8} h={8} rounded="full" bg={status === 'connected' ? 'ok-400' : 'surface-500'} />
}

function PickedVideo({ session, onTake }: { session: RobotSession; onTake: () => void }) {
  const { status } = useSessionState(session)
  const online = status === 'connected'
  return (
    <View h={162} bg="video">
      {online ? (
        <MjpegView key={status} url={session.videoUrl(session.profile.feeds.rgb, CARD_LOW_RES)} compact fit="cover" />
      ) : (
        <YStack flex={1} items="center" justify="center">
          <Text fontSize="sm" opacity={0.7}>
            Offline
          </Text>
        </YStack>
      )}
      {online ? (
        <XStack position="absolute" t={0} l={0} r={0} b={0} items="flex-end" p="2.5" role="button" aria-label={`Take control of ${session.entry.name}`} onPress={onTake}>
          <Text fontSize="xs" color="#c8cdd6">
            Tap to take control
          </Text>
        </XStack>
      ) : null}
    </View>
  )
}
