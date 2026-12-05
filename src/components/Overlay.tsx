import type { ReactNode } from 'react'
import { Text, View, XStack, YStack, type YStackProps } from 'tamagui'

import { PanelTitle } from './Panel'

// controls that float over the camera stay dark and see-through in either theme
export const GLASS = 'rgba(8, 9, 12, 0.74)'
export const GLASS_LIGHT = 'rgba(8, 9, 12, 0.62)'
export const GLASS_BORDER = 'rgba(255, 255, 255, 0.10)'
export const OVERLAY_INK = '#E7E9ED'

export function Glass(props: YStackProps) {
  return <YStack theme="dark" bg={GLASS} borderWidth={1} borderColor={GLASS_BORDER} rounded="xl" {...props} />
}

type Option<T extends string> = { value: T; label: string }

type ChipGroupProps<T extends string> = {
  options: Option<T>[]
  value: T
  onChange: (value: T) => void
  // shown as a small caption in front of the options, and read out
  label: string
  disabled?: boolean
}

// a compact segmented control for the camera overlay
export function ChipGroup<T extends string>({ options, value, onChange, label, disabled }: ChipGroupProps<T>) {
  return (
    <XStack
      theme="dark"
      items="center"
      gap="0.5"
      p="1"
      rounded="xl"
      bg={GLASS}
      borderWidth={1}
      borderColor={GLASS_BORDER}
      opacity={disabled ? 0.5 : 1}
      role="radiogroup"
      aria-label={label}
    >
      <View pl="2.5" pr="2">
        <PanelTitle>{label}</PanelTitle>
      </View>
      {options.map((option) => {
        const selected = option.value === value
        return (
          <View
            key={option.value}
            h={44}
            minW={56}
            px="3"
            items="center"
            justify="center"
            rounded="lg"
            bg={selected ? 'accent-background' : 'transparent'}
            role="radio"
            aria-checked={selected}
            aria-disabled={disabled}
            onPress={disabled ? undefined : () => onChange(option.value)}
          >
            <Text fontSize="sm" fontWeight={selected ? '600' : '500'} color="color" opacity={selected ? 1 : 0.8}>
              {option.label}
            </Text>
          </View>
        )
      })}
    </XStack>
  )
}

type OverlaySwitchProps = {
  label: string
  on: boolean
  onChange: (on: boolean) => void
  disabled?: boolean
  a11yLabel?: string
  children?: ReactNode
}

// a glass toggle pill for the camera/map overlay (shared by Depth and Camera PiP)
export function OverlaySwitch({ label, on, onChange, disabled, a11yLabel, children }: OverlaySwitchProps) {
  return (
    <XStack
      theme="dark"
      h={54}
      items="center"
      gap="2.5"
      pl="2.5"
      pr="3.5"
      rounded="xl"
      bg={GLASS}
      borderWidth={1}
      borderColor={on ? 'rgba(96,165,250,0.6)' : GLASS_BORDER}
      opacity={disabled ? 0.5 : 1}
      role="switch"
      aria-checked={on}
      aria-disabled={disabled}
      aria-label={a11yLabel ?? label}
      onPress={disabled ? undefined : () => onChange(!on)}
    >
      <XStack w={38} h={24} p={3} rounded="full" bg={on ? 'brand-600' : 'surface-700'} justify={on ? 'flex-end' : 'flex-start'}>
        <View w={18} h={18} rounded="full" bg="white" />
      </XStack>
      <Text fontSize="sm" fontWeight="600">
        {label}
      </Text>
      {children}
    </XStack>
  )
}
