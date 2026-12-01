import { router } from 'expo-router'
import { useState } from 'react'
import { Text, View, XStack, YStack } from 'tamagui'

import { PrimaryButton, SecondaryButton } from '@/components/Buttons'
import { MoreIcon, OfflineIcon, RobotGlyph } from '@/components/icons'
import { MjpegView } from '@/components/MjpegView'
import { Mono, Muted } from '@/components/Panel'
import { usePalette } from '@/hooks/usePalette'
import { validateDraft, type FormErrors, type RobotEntry, type RobotForm } from '@/ros/fleetStore'
import { useFleet, useRobots, useSessionState } from '@/ros/FleetProvider'
import { PROFILES } from '@/ros/profiles'
import { batteryReading } from '@/ros/telemetry'

import { robotHref } from '@/components/RobotTopBar'

import { RobotFields, TypePicker } from './RobotFormView'

// the fleet row and the other-camera window stream small and light
export const CARD_LOW_RES = { width: 320, quality: 40 }

type View_ = 'card' | 'menu' | 'edit' | 'confirm-remove'

export function FleetCard({ entry }: { entry: RobotEntry }) {
  const fleet = useFleet()
  const session = fleet.session(entry.id)
  const state = useSessionState(session)
  const [view, setView] = useState<View_>('card')

  if (!session) return null
  const profile = PROFILES[entry.type]
  const online = state.status === 'connected'

  if (view === 'edit') return <EditCard entry={entry} onDone={() => setView('card')} />

  const battery = batteryReading(state.batteryMv)
  const link = online ? (state.rtt !== null ? `${state.rtt} ms` : '…') : state.status === 'connecting' ? 'Connecting' : 'Offline'
  const mode = state.stopped ? 'Stopped' : state.activeMode ? state.activeMode.name : online ? 'Manual' : '—'
  const lastSeen = state.lastSeenAt ? new Date(state.lastSeenAt).toLocaleTimeString([], { hour: '2-digit', minute: '2-digit' }) : null

  return (
    <YStack flex={1} rounded="2xl" overflow="hidden" bg="color-2" borderWidth={1} borderColor="border-color">
      <View flex={1} minH={190} bg={online ? 'video' : 'color-1'}>
        {online ? (
          <>
            <MjpegView key={`${state.status}`} url={session.videoUrl(profile.feeds.rgb, CARD_LOW_RES)} compact />
            <Badge position="left">
              <View w={7} h={7} rounded="full" bg="ok-400" />
              <Text fontSize="xs" fontWeight="600" color="white">
                LIVE · RGB
              </Text>
            </Badge>
            {battery.low ? (
              <XStack position="absolute" r={12} t={12} h={26} px="2.5" items="center" rounded="full" bg="warn-400">
                <Text fontSize="xs" fontWeight="700" color="black">
                  Battery low
                </Text>
              </XStack>
            ) : null}
          </>
        ) : (
          <YStack flex={1} items="center" justify="center" gap="2">
            <OfflineIcon color="#7c8494" />
            <Text fontSize="base" fontWeight="600">
              {state.status === 'connecting' ? 'Connecting…' : 'Offline'}
            </Text>
            <Muted>{lastSeen ? `Last seen ${lastSeen} · retrying` : 'Retrying'}</Muted>
          </YStack>
        )}
      </View>

      <YStack p="4" gap="3.5">
        <XStack items="center" gap="3">
          <View w={46} h={46} rounded="lg" items="center" justify="center" bg="color-1">
            <Glyph body={profile.body} />
          </View>
          <YStack flex={1} minW={0} gap="0.5">
            <Text fontSize="lg" fontWeight="600" numberOfLines={1}>
              {entry.name}
            </Text>
            <Muted numberOfLines={1}>
              {profile.label} · <Mono fontSize="sm">{entry.host}</Mono>
            </Muted>
          </YStack>
          <View w={44} h={44} rounded="lg" items="center" justify="center" role="button" aria-label={`More options for ${entry.name}`} onPress={() => setView(view === 'menu' ? 'card' : 'menu')}>
            <MoreIcon color="#a3aab7" />
          </View>
        </XStack>

        {view === 'menu' ? (
          <XStack gap="2.5">
            <SecondaryButton flex size="md" label="Edit" onPress={() => setView('edit')} />
            <SecondaryButton flex size="md" label="Remove" onPress={() => setView('confirm-remove')} />
          </XStack>
        ) : view === 'confirm-remove' ? (
          <YStack gap="2">
            <Text fontSize="sm">Remove {entry.name} from the fleet? It is stopped and disconnected.</Text>
            <XStack gap="2.5">
              <SecondaryButton size="md" label="Cancel" onPress={() => setView('card')} />
              <XStack flex={1} h={48} items="center" justify="center" rounded="xl" bg="stop-700" role="button" onPress={() => {
                session.stop()
                fleet.remove(entry.id)
              }}>
                <Text fontSize="base" fontWeight="600" color="white">
                  Remove
                </Text>
              </XStack>
            </XStack>
          </YStack>
        ) : (
          <XStack gap="2">
            <Stat label="Link" value={link} dot={online && state.linkOk ? 'ok-400' : online ? 'warn-400' : 'surface-500'} mono />
            <Stat label="Battery" value={battery.label} tone={battery.low ? 'warn' : undefined} mono />
            <Stat label="Mode" value={mode} />
          </XStack>
        )}

        <XStack gap="2.5">
          <PrimaryButton flex size="md" label="Open controls" disabled={!online} onPress={() => router.push(robotHref(entry.id))} />
          <XStack
            h={48}
            px="5"
            items="center"
            justify="center"
            rounded="xl"
            borderWidth={1.5}
            borderColor="stop-500"
            opacity={online ? 1 : 0.4}
            role="button"
            aria-label={`Stop ${entry.name}`}
            onPress={online ? () => session.stop() : undefined}
          >
            <Text fontSize="base" fontWeight="700" letterSpacing={0.5} color="stop-500">
              STOP
            </Text>
          </XStack>
        </XStack>
      </YStack>
    </YStack>
  )
}

function Glyph({ body }: { body: 'walker' | 'rover' }) {
  const { ink } = usePalette()
  return <RobotGlyph body={body} size={32} color={ink} />
}

function Badge({ children }: { children: React.ReactNode; position: 'left' }) {
  return (
    <XStack position="absolute" l={12} t={12} h={26} px="2.5" gap="1.5" items="center" rounded="full" bg="rgba(13,15,19,0.72)">
      {children}
    </XStack>
  )
}

function Stat({ label, value, dot, tone, mono }: { label: string; value: string; dot?: 'ok-400' | 'warn-400' | 'surface-500'; tone?: 'warn'; mono?: boolean }) {
  return (
    <YStack flex={1} minW={0} gap="1" px="3" py="2.5" rounded="lg" bg="color-1">
      <Text fontSize="xs" opacity={0.7}>
        {label}
      </Text>
      <XStack items="center" gap="1.5">
        {dot ? <View w={8} h={8} rounded="full" bg={dot} /> : null}
        <Text fontSize="sm" fontWeight="600" numberOfLines={1} fontFamily={mono ? 'mono' : undefined} color={tone === 'warn' ? 'warn-500' : 'color'}>
          {value}
        </Text>
      </XStack>
    </YStack>
  )
}

function EditCard({ entry, onDone }: { entry: RobotEntry; onDone: () => void }) {
  const fleet = useFleet()
  const robots = useRobots()
  const [form, setForm] = useState<RobotForm>({
    name: entry.name,
    type: entry.type,
    host: entry.host,
    bridgePort: String(entry.bridgePort),
    videoPort: String(entry.videoPort),
  })
  const [errors, setErrors] = useState<FormErrors>({})

  const save = () => {
    const result = validateDraft(form, robots, entry.id)
    if (!result.ok) {
      setErrors(result.errors)
      return
    }
    fleet.update(entry.id, result.draft)
    onDone()
  }

  return (
    <YStack flex={1} rounded="2xl" overflow="hidden" bg="color-2" borderWidth={1} borderColor="border-color">
      <TypePicker value={form.type} onChange={(type) => setForm((f) => ({ ...f, type }))} />
      <YStack p="4" gap="3">
        <RobotFields form={form} errors={errors} onChange={(patch) => setForm((f) => ({ ...f, ...patch }))} />
        <XStack gap="2.5">
          <SecondaryButton size="md" label="Cancel" onPress={onDone} />
          <PrimaryButton flex size="md" label="Save" onPress={save} />
        </XStack>
      </YStack>
    </YStack>
  )
}
