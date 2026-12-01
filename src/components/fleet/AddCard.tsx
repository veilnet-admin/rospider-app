import { useState } from 'react'
import { ActivityIndicator } from 'react-native'
import { Text, View, XStack, YStack } from 'tamagui'

import { PrimaryButton, SecondaryButton } from '@/components/Buttons'
import { CameraIcon, PlusIcon, RobotGlyph } from '@/components/icons'
import { MjpegView } from '@/components/MjpegView'
import { Muted } from '@/components/Panel'
import { usePalette } from '@/hooks/usePalette'
import { validateDraft, type FormErrors, type RobotDraft, type RobotForm } from '@/ros/fleetStore'
import { makeBridge, useFleet, useRobots } from '@/ros/FleetProvider'
import { probeRobot, type ProbeResult } from '@/ros/probe'
import { PROFILES, type RobotType } from '@/ros/profiles'

import { RobotFields, TypePicker } from './RobotFormView'
import { CARD_LOW_RES } from './FleetCard'

type Step = { kind: 'form' } | { kind: 'checking'; draft: RobotDraft } | { kind: 'checked'; draft: RobotDraft; result: ProbeResult }

// a new robot is named after its type until the name is changed
const typeName = (type: RobotType) => PROFILES[type].label.split(' ')[0]
const BLANK: RobotForm = { name: typeName('spider'), type: 'spider', host: '', bridgePort: '9090', videoPort: '8080' }

// The last card in the fleet row. At rest it invites; opened, it becomes the form, then the checks.
export function AddCard({ open, onOpen, onClose, canCancel }: { open: boolean; onOpen: () => void; onClose: () => void; canCancel: boolean }) {
  return (
    <YStack flex={1} rounded="2xl" overflow="hidden" bg="color-2" borderWidth={1} borderColor="border-color" aria-label="Add a robot">
      {open ? <AddFlow onClose={onClose} canCancel={canCancel} /> : <Invitation onOpen={onOpen} />}
    </YStack>
  )
}

function Invitation({ onOpen }: { onOpen: () => void }) {
  return (
    <>
      <XStack flex={1} items="center" justify="center" gap="5" bg="color-1">
        <RobotGlyph body="walker" size={80} color="#7c8494" strokeWidth={1.8} />
        <View theme="accent" w={64} h={64} rounded="full" items="center" justify="center" bg="accent-background">
          <PlusIcon size={28} color="#ffffff" />
        </View>
        <RobotGlyph body="rover" size={80} color="#7c8494" strokeWidth={1.8} />
      </XStack>
      <YStack p="4" gap="1.5">
        <Text fontSize="lg" fontWeight="600">
          Add a robot
        </Text>
        <Muted>A Spider or a ROSOrin Mecanum on this Wi-Fi. You need its address; the ports are usually the defaults.</Muted>
        <View h={8} />
        <PrimaryButton size="md" label="Add robot" onPress={onOpen} />
      </YStack>
    </>
  )
}

function AddFlow({ onClose, canCancel }: { onClose: () => void; canCancel: boolean }) {
  const fleet = useFleet()
  const robots = useRobots()
  const [form, setForm] = useState<RobotForm>(BLANK)
  const [errors, setErrors] = useState<FormErrors>({})
  const [step, setStep] = useState<Step>({ kind: 'form' })

  const connect = () => {
    const result = validateDraft(form, robots)
    if (!result.ok) {
      setErrors(result.errors)
      return
    }
    setErrors({})
    const draft = result.draft
    setStep({ kind: 'checking', draft })
    probeRobot(draft, makeBridge).then((probe) => setStep({ kind: 'checked', draft, result: probe }))
  }

  const add = (draft: RobotDraft) => {
    fleet.add(draft)
    setForm(BLANK)
    setStep({ kind: 'form' })
    onClose()
  }

  if (step.kind === 'form') {
    return (
      <>
        <TypePicker
          value={form.type}
          onChange={(type) => setForm((f) => ({ ...f, type, name: !f.name || f.name === typeName(f.type) ? typeName(type) : f.name }))}
        />
        <YStack p="4" gap="3">
          <RobotFields form={form} errors={errors} onChange={(patch) => setForm((f) => ({ ...f, ...patch }))} />
          <XStack gap="2.5">
            {canCancel ? <SecondaryButton size="md" label="Cancel" onPress={onClose} /> : null}
            <PrimaryButton flex size="md" label="Connect" onPress={connect} />
          </XStack>
        </YStack>
      </>
    )
  }

  const { draft } = step
  const result = step.kind === 'checked' ? step.result : null
  const allOk = result !== null && result.bridge.ok && result.video.ok && result.type.ok
  const { camera, feeds } = PROFILES[draft.type]
  const url = `http://${draft.host}:${draft.videoPort}/stream?topic=${feeds.rgb}&width=${CARD_LOW_RES.width}&height=${Math.round((CARD_LOW_RES.width * camera.height) / camera.width)}&quality=${CARD_LOW_RES.quality}`

  return (
    <>
      <View flex={1} minH={190} bg="video">
        {allOk ? (
          <MjpegView url={url} compact fit="cover" />
        ) : (
          <YStack flex={1} items="center" justify="center">
            <CameraIcon size={40} color="#5d6574" />
          </YStack>
        )}
      </View>
      <YStack p="4" gap="1">
        <XStack items="baseline" gap="2" mb="1">
          <Text fontSize="lg" fontWeight="600">
            {draft.name}
          </Text>
          <Muted>
            {PROFILES[draft.type].label} · {draft.host}
          </Muted>
        </XStack>
        <CheckRow label="rosbridge reachable" check={result?.bridge} />
        <CheckRow label="Video server reachable" check={result?.video} />
        <CheckRow label={`Looks like a ${PROFILES[draft.type].label}`} check={result?.type} />
        <XStack gap="2.5" mt="2">
          {result && !allOk ? (
            <>
              <SecondaryButton size="md" label="Back" onPress={() => setStep({ kind: 'form' })} />
              <SecondaryButton flex size="md" label="Add anyway" onPress={() => add(draft)} />
            </>
          ) : (
            <PrimaryButton flex size="md" label={result ? 'Add to fleet' : 'Checking…'} disabled={!result} onPress={() => add(draft)} />
          )}
        </XStack>
      </YStack>
    </>
  )
}

function CheckRow({ label, check }: { label: string; check: { ok: boolean; detail: string } | undefined }) {
  const { accent } = usePalette()
  return (
    <XStack items="center" gap="2.5" minH={34}>
      {check === undefined ? (
        <ActivityIndicator size="small" color={accent} />
      ) : (
        <View
          w={20}
          h={20}
          rounded="full"
          items="center"
          justify="center"
          bg={check.ok ? 'ok-400' : 'transparent'}
          borderWidth={check.ok ? 0 : 2}
          borderColor="stop-500"
        >
          {check.ok ? (
            <Text fontSize="xs" fontWeight="800" color="black">
              ✓
            </Text>
          ) : null}
        </View>
      )}
      <Text flex={1} fontSize="sm">
        {label}
      </Text>
      <Text fontFamily="mono" fontSize="xs" opacity={0.7} color={check && !check.ok ? 'stop-500' : 'color'}>
        {check ? check.detail : 'Checking…'}
      </Text>
    </XStack>
  )
}
