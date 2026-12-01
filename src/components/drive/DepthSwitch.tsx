import { Text, View, XStack } from 'tamagui'

import { DEPTH_BAND_MM, DEPTH_COLORS } from '../MjpegView'
import { GLASS, GLASS_BORDER } from '../Overlay'

const near = (DEPTH_BAND_MM / 1000).toFixed(1)
const far = ((DEPTH_BAND_MM * DEPTH_COLORS.length) / 1000).toFixed(1)

// lays the depth camera over the picture; shows its colour key while on
export function DepthSwitch({ on, missing, onChange, disabled }: { on: boolean; missing?: boolean; onChange: (on: boolean) => void; disabled?: boolean }) {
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
      aria-label={missing ? 'Depth overlay, no depth from the robot' : 'Depth overlay'}
      onPress={disabled ? undefined : () => onChange(!on)}
    >
      <XStack w={38} h={24} p={3} rounded="full" bg={on ? 'brand-600' : 'surface-700'} justify={on ? 'flex-end' : 'flex-start'}>
        <View w={18} h={18} rounded="full" bg="white" />
      </XStack>
      <Text fontSize="sm" fontWeight="600">
        Depth
      </Text>
      {missing ? (
        <Text fontSize="xs" color="warn-400">
          not available
        </Text>
      ) : null}
      {on ? (
        <XStack items="center" gap="1.5">
          <Text fontFamily="mono" fontSize="xs" opacity={0.8}>
            {near}
          </Text>
          <XStack h={8} rounded="xs" overflow="hidden">
            {DEPTH_COLORS.filter((_, i) => i % 2 === 1).map((color) => (
              <View key={color} w={8} h={8} style={{ backgroundColor: color }} />
            ))}
          </XStack>
          <Text fontFamily="mono" fontSize="xs" opacity={0.8}>
            {far} m
          </Text>
        </XStack>
      ) : null}
    </XStack>
  )
}
