import { useState, type ReactNode } from 'react'
import { Keyboard } from 'react-native'
import { Text, View, XStack, YStack } from 'tamagui'

import { PrimaryButton, SecondaryButton, StopButton } from '@/components/Buttons'
import { MoreIcon, OfflineIcon, RobotGlyph } from '@/components/icons'
import { MjpegView } from '@/components/MjpegView'
import { Mono, Muted } from '@/components/Panel'
import { usePalette } from '@/hooks/usePalette'
import { openRobot } from '@/navigation'
import { validateDraft, type FormErrors, type RobotEntry, type RobotForm } from '@/ros/fleetStore'
import { useFleet, useRobots, useSession, useSessionState } from '@/ros/FleetProvider'
import { SMALL_STREAM } from '@/ros/session'
import { batteryReading } from '@/ros/telemetry'
import { colorTokens } from '@/theme/palettes'

import { changeType, RobotFields, TypePicker } from './RobotFormView'

type CardView = 'card' | 'menu' | 'edit' | 'confirm-remove'

// one robot in the fleet row; `live` streams its camera, off while the fleet screen is hidden
export function FleetCard({ entry, live }: { entry: RobotEntry; live: boolean }) {
  const fleet = useFleet()
  // the robot's current session: an edit that relinks it replaces the session
  const session = useSession(entry.id)
  const state = useSessionState(session)
  const { ink, muted, warnInk } = usePalette()
  const [view, setView] = useState<CardView>('card')

  if (!session) return null
  const { profile } = session
  const online = state.status === 'connected'

  if (view === 'edit') return <EditCard entry={entry} onDone={() => setView('card')} />

  const battery = batteryReading(state.batteryMv)
  const link = online ? (state.rtt !== null ? `${state.rtt} ms` : '…') : 'Offline'
  const mode = state.stopped ? 'Stopped' : state.activeMode ? state.activeMode.name : online ? 'Manual' : '—'
  const lastSeen = state.lastSeenAt ? new Date(state.lastSeenAt).toLocaleTimeString([], { hour: '2-digit', minute: '2-digit' }) : null

  return (
    <YStack flex={1} rounded="2xl" overflow="hidden" bg="color-2" borderWidth={1} borderColor="border-color">
      <View flex={1} minH={190} bg={online ? 'video' : 'color-1'}>
        {online ? (
          <>
            {live ? <MjpegView url={session.videoUrl(profile.feeds.rgb, SMALL_STREAM)} compact fit="cover" /> : null}
            <Badge>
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
            <OfflineIcon color={colorTokens['surface-500']} />
            <Text fontSize="base" fontWeight="600">
              Offline
            </Text>
            <Muted>{lastSeen ? `Last seen ${lastSeen} · retrying` : 'Retrying'}</Muted>
          </YStack>
        )}
      </View>

      <YStack p="4" gap="3.5">
        <XStack items="center" gap="3">
          <View w={46} h={46} rounded="lg" items="center" justify="center" bg="color-1">
            <RobotGlyph body={profile.body} size={32} color={ink} />
          </View>
          <YStack flex={1} minW={0} gap="0.5">
            <Text fontSize="lg" fontWeight="600" numberOfLines={1}>
              {entry.name}
            </Text>
            <Muted numberOfLines={1}>
              {profile.label} · <Mono fontSize="sm">{entry.host}</Mono>
            </Muted>
          </YStack>
          <View
            w={44}
            h={44}
            rounded="lg"
            items="center"
            justify="center"
            role="button"
            aria-label={`More options for ${entry.name}`}
            aria-expanded={view === 'menu'}
            onPress={() => setView(view === 'menu' ? 'card' : 'menu')}
          >
            <MoreIcon color={muted} />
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
              <XStack flex={1} h={48} items="center" justify="center" rounded="xl" bg="stop-700" role="button" onPress={() => fleet.remove(entry.id)}>
                <Text fontSize="base" fontWeight="600" color="white">
                  Remove
                </Text>
              </XStack>
            </XStack>
          </YStack>
        ) : (
          <XStack gap="2">
            <Stat label="Link" value={link} dot={online && state.linkOk ? 'ok-400' : online ? 'warn-400' : 'surface-500'} mono />
            <Stat label="Battery" value={battery.label} color={battery.low ? warnInk : undefined} mono />
            <Stat label="Mode" value={mode} />
          </XStack>
        )}

        <XStack gap="2.5">
          <PrimaryButton flex size="md" label="Open controls" disabled={!online} onPress={() => openRobot(entry.id)} />
          <StopButton size="md" variant="outline" a11yLabel={`Stop ${entry.name}`} onPress={() => session.stop()} />
        </XStack>
      </YStack>
    </YStack>
  )
}

function Badge({ children }: { children: ReactNode }) {
  return (
    <XStack position="absolute" l={12} t={12} h={26} px="2.5" gap="1.5" items="center" rounded="full" bg="rgba(13,15,19,0.72)">
      {children}
    </XStack>
  )
}

function Stat({ label, value, dot, color, mono }: { label: string; value: string; dot?: 'ok-400' | 'warn-400' | 'surface-500'; color?: string; mono?: boolean }) {
  return (
    <YStack flex={1} minW={0} gap="1" px="3" py="2.5" rounded="lg" bg="color-1">
      <Text fontSize="xs" opacity={0.7}>
        {label}
      </Text>
      <XStack items="center" gap="1.5">
        {dot ? <View w={8} h={8} rounded="full" bg={dot} /> : null}
        <Text fontSize="sm" fontWeight="600" numberOfLines={1} fontFamily={mono ? 'mono' : undefined} style={color ? { color } : undefined}>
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
    Keyboard.dismiss()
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
      <TypePicker value={form.type} onChange={(type) => setForm((f) => changeType(f, type))} />
      <YStack p="4" gap="3">
        <RobotFields form={form} errors={errors} onChange={(patch) => setForm((f) => ({ ...f, ...patch }))} onSubmit={save} />
        <XStack gap="2.5">
          <SecondaryButton size="md" label="Cancel" onPress={onDone} />
          <PrimaryButton flex size="md" label="Save" onPress={save} />
        </XStack>
      </YStack>
    </YStack>
  )
}
