import { Text, View, XStack } from 'tamagui'

import { colorTokens } from '@/theme/palettes'

import { usePalette } from '@/hooks/usePalette'

import { StopIcon } from './icons'

type Props = {
  label: string
  onPress: () => void
  flex?: boolean
  size?: 'md' | 'lg'
  disabled?: boolean
}

export function PrimaryButton({ label, onPress, flex, size = 'lg', disabled }: Props) {
  return (
    <View
      flex={flex ? 1 : undefined}
      h={size === 'lg' ? 56 : 48}
      px="6"
      items="center"
      justify="center"
      rounded={size === 'lg' ? '2xl' : 'xl'}
      bg="accent-background"
      opacity={disabled ? 0.5 : 1}
      scale="press:0.98"
      role="button"
      aria-disabled={disabled}
      onPress={disabled ? undefined : onPress}
    >
      <Text fontSize={size === 'lg' ? 'lg' : 'base'} fontWeight="600" color="accent-color">
        {label}
      </Text>
    </View>
  )
}

export function SecondaryButton({ label, onPress, flex, size = 'lg', disabled }: Props) {
  return (
    <View
      flex={flex ? 1 : undefined}
      h={size === 'lg' ? 56 : 48}
      px={size === 'lg' ? '5' : '3'}
      items="center"
      justify="center"
      rounded={size === 'lg' ? '2xl' : 'xl'}
      bg="color-1"
      borderWidth={1}
      borderColor="border-color"
      opacity={disabled ? 0.5 : 1}
      scale="press:0.98"
      role="button"
      aria-disabled={disabled}
      onPress={disabled ? undefined : onPress}
    >
      <Text fontSize={size === 'lg' ? 'base' : 'sm'} fontWeight="500" color="color">
        {label}
      </Text>
    </View>
  )
}

type StopProps = {
  // read out in full, e.g. "Stop Spider"
  a11yLabel: string
  onPress: () => void
  label?: string
  size?: 'md' | 'lg'
  // a solid button for the bar above the controls; an outline one inside a card
  variant?: 'solid' | 'outline'
}

// STOP, wherever it appears: never disabled, so it always reaches the robot or waits for it
export function StopButton({ a11yLabel, onPress, label = 'STOP', size = 'lg', variant = 'solid' }: StopProps) {
  const solid = variant === 'solid'
  const { stop } = usePalette()
  return (
    <XStack
      h={size === 'lg' ? 52 : 48}
      items="center"
      justify="center"
      gap="2.5"
      px="5"
      rounded="xl"
      bg={solid ? 'stop-700' : 'transparent'}
      borderWidth={solid ? 0 : 1.5}
      style={solid ? undefined : { borderColor: stop }}
      scale="press:0.97"
      role="button"
      aria-label={a11yLabel}
      onPress={onPress}
    >
      {solid ? <StopIcon color={colorTokens.white} /> : null}
      <Text fontSize="base" fontWeight="700" letterSpacing={1} color="white" style={solid ? undefined : { color: stop }}>
        {label}
      </Text>
    </XStack>
  )
}
