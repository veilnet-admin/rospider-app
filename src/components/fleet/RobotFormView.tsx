import { useState } from 'react'
import { Input, Text, View, XStack, YStack } from 'tamagui'

import { RobotGlyph } from '@/components/icons'
import { usePalette } from '@/hooks/usePalette'
import type { FormErrors, RobotForm } from '@/ros/fleetStore'
import { PROFILES, ROBOT_TYPES, type RobotType } from '@/ros/profiles'
import { colorTokens } from '@/theme/palettes'

// The robot's type, name, address and ports, as the add card and a card's edit
// view show them. The type picker fills the card's top half; the fields sit below.

// a robot is named after its type until its name is changed
export const typeName = (type: RobotType) => PROFILES[type].label.split(' ')[0]

export const changeType = (form: RobotForm, type: RobotType): RobotForm => ({
  ...form,
  type,
  name: !form.name || form.name === typeName(form.type) ? typeName(type) : form.name,
})

export function TypePicker({ value, onChange }: { value: RobotType; onChange: (type: RobotType) => void }) {
  const { ink } = usePalette()
  return (
    <XStack flex={1} minH={190} gap="2.5" p="3.5" bg="color-1" role="radiogroup" aria-label="Robot type">
      {ROBOT_TYPES.map((type) => {
        const selected = type === value
        const profile = PROFILES[type]
        return (
          <YStack
            key={type}
            flex={1}
            items="center"
            justify="center"
            gap="2"
            rounded="xl"
            bg={selected ? 'brand-900' : 'background'}
            borderWidth={2}
            borderColor={selected ? 'brand-500' : 'border-color'}
            role="radio"
            aria-checked={selected}
            aria-label={profile.label}
            onPress={() => onChange(type)}
          >
            <RobotGlyph body={profile.body} size={64} color={selected ? colorTokens.white : ink} strokeWidth={1.9} />
            <Text fontSize="base" fontWeight="600" text="center" color={selected ? 'white' : 'color'}>
              {profile.label}
            </Text>
            <Text fontSize="xs" opacity={0.75} text="center" px="2" color={selected ? 'white' : 'color'}>
              {profile.body === 'walker' ? 'Hexapod, arm' : 'Wheeled rover'}
            </Text>
          </YStack>
        )
      })}
    </XStack>
  )
}

export function RobotFields({
  form,
  errors,
  onChange,
  onSubmit,
}: {
  form: RobotForm
  errors: FormErrors
  onChange: (patch: Partial<RobotForm>) => void
  // the keyboard's Go key: Connect or Save, as the button below the fields would
  onSubmit: () => void
}) {
  const [portsOpen, setPortsOpen] = useState(false)
  const portError = errors.bridgePort ?? errors.videoPort
  return (
    <YStack gap="2.5">
      <XStack gap="2.5">
        <Field id="robot-name" label="Name" value={form.name} error={errors.name} onChange={(name) => onChange({ name })} onSubmit={onSubmit} />
        <Field
          id="robot-address"
          label="Address"
          value={form.host}
          error={errors.host}
          mono
          keyboard="url"
          onSubmit={onSubmit}
          onChange={(host) => onChange({ host })}
        />
      </XStack>
      {portsOpen || portError ? (
        <XStack gap="2.5">
          <Field
            id="bridge-port"
            label="rosbridge port"
            value={form.bridgePort}
            error={errors.bridgePort}
            mono
            keyboard="number-pad"
            onSubmit={onSubmit}
            onChange={(bridgePort) => onChange({ bridgePort })}
          />
          <Field
            id="video-port"
            label="Video port"
            value={form.videoPort}
            error={errors.videoPort}
            mono
            keyboard="number-pad"
            onSubmit={onSubmit}
            onChange={(videoPort) => onChange({ videoPort })}
          />
        </XStack>
      ) : (
        <XStack items="center" gap="2">
          <Text flex={1} fontFamily="mono" fontSize="xs" opacity={0.7}>
            rosbridge {form.bridgePort} · video {form.videoPort}
          </Text>
          <View h={44} px="2" justify="center" rounded="md" role="button" aria-label="Edit ports" onPress={() => setPortsOpen(true)}>
            <Text fontSize="sm" fontWeight="600" color="accent-background">
              Edit ports
            </Text>
          </View>
        </XStack>
      )}
    </YStack>
  )
}

function Field(props: {
  id: string
  label: string
  value: string
  error?: string
  mono?: boolean
  keyboard?: 'url' | 'number-pad'
  onChange: (value: string) => void
  onSubmit: () => void
}) {
  return (
    <YStack flex={1} minW={0} gap="1">
      <Text fontSize="xs" fontWeight="500" opacity={0.75}>
        {props.label}
      </Text>
      <Input
        id={props.id}
        aria-label={props.label}
        value={props.value}
        onChangeText={props.onChange}
        returnKeyType="go"
        onSubmitEditing={props.onSubmit}
        autoCapitalize="none"
        autoCorrect={false}
        keyboardType={props.keyboard ?? 'default'}
        h={48}
        fontFamily={props.mono ? 'mono' : undefined}
        fontSize="base"
        borderColor={props.error ? 'stop-500' : 'border-color'}
        aria-invalid={props.error ? true : undefined}
      />
      {props.error ? (
        <Text fontSize="xs" color="stop-500">
          {props.error}
        </Text>
      ) : null}
    </YStack>
  )
}
