import { Text, View, XStack } from 'tamagui'

import { DEPTH_BAND_MM, DEPTH_COLORS } from '../MjpegView'
import { OverlaySwitch } from '../Overlay'

const near = (DEPTH_BAND_MM / 1000).toFixed(1)
const far = ((DEPTH_BAND_MM * DEPTH_COLORS.length) / 1000).toFixed(1)

// lays the depth camera over the picture; shows its colour key while on
export function DepthSwitch({ on, missing, onChange, disabled }: { on: boolean; missing?: boolean; onChange: (on: boolean) => void; disabled?: boolean }) {
  return (
    <OverlaySwitch
      label="Depth"
      on={on}
      onChange={onChange}
      disabled={disabled}
      a11yLabel={missing ? 'Depth overlay, no depth from the robot' : 'Depth overlay'}
    >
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
    </OverlaySwitch>
  )
}
