import { Gesture, GestureDetector } from 'react-native-gesture-handler'
import { useSharedValue } from 'react-native-reanimated'
import Svg, { Defs, Line, LinearGradient, Path, Rect, Stop } from 'react-native-svg'
import { Text, View, YStack } from 'tamagui'

import { colorTokens } from '@/theme/palettes'

export const WHEEL_W = 60
const WHEEL_H = 168
// how far a wheel turns for a finger's travel: two pixels a degree
const DEG_PER_PX = 0.5
// the wheel's ridges, one every 10 deg of its own turning, seen on a drum
const RIDGE_DEG = 10
const DRUM_R = 78

type Props = {
  label: string
  // degrees; null while the arm has not been read
  value: number | null
  min: number
  max: number
  // what rolling the wheel up does, e.g. "up" or "left"
  upMeans: string
  disabled: boolean
  onChange: (deg: number) => void
}

const signed = (v: number) => `${v > 0 ? '+' : ''}${Math.round(v)}°`

// a drum seen edge-on: roll it up or down and the joint follows, degree for degree
export function ThumbWheel({ label, value, min, max, upMeans, disabled, onChange }: Props) {
  // the angle the wheel showed when the finger came down
  const start = useSharedValue(0)

  const off = disabled || value === null
  const pan = Gesture.Pan()
    .runOnJS(true)
    .enabled(!off)
    .minDistance(0)
    .shouldCancelWhenOutside(false)
    .onBegin(() => start.set(value ?? 0))
    .onUpdate((e) => onChange(start.get() - e.translationY * DEG_PER_PX))

  const cy = WHEEL_H / 2
  const turn = value ?? 0
  const offset = ((turn % RIDGE_DEG) + RIDGE_DEG) % RIDGE_DEG
  const ridges: { y: number; o: number }[] = []
  for (let k = -9; k <= 9; k++) {
    // rolling up turns the drum's face upwards
    const phi = k * RIDGE_DEG + offset
    if (Math.abs(phi) >= 86) continue
    ridges.push({ y: cy - DRUM_R * Math.sin((phi * Math.PI) / 180), o: Math.cos((phi * Math.PI) / 180) })
  }
  const accent = colorTokens['brand-400']

  return (
    <YStack items="center" gap="1.5" w={WHEEL_W + 8} opacity={off ? 0.45 : 1}>
      <Text fontSize="xs" fontWeight="600" letterSpacing={1} textTransform="uppercase" color="brand-300">
        {label}
      </Text>
      <Text fontSize="base" fontWeight="500" fontFamily="mono" color="white">
        {value === null ? '—' : signed(value)}
      </Text>
      <GestureDetector gesture={pan}>
        <View
          role="slider"
          aria-label={`${label}: roll up to turn ${upMeans}`}
          aria-valuenow={value === null ? undefined : Math.round(value)}
          aria-valuemin={min}
          aria-valuemax={max}
          aria-disabled={off}
        >
          <Svg width={WHEEL_W + 8} height={WHEEL_H} viewBox={`-4 0 ${WHEEL_W + 8} ${WHEEL_H}`}>
            <Defs>
              <LinearGradient id="drum" x1="0" y1="0" x2="0" y2="1">
                <Stop offset="0" stopColor={colorTokens['surface-950']} />
                <Stop offset="0.5" stopColor={colorTokens['surface-700']} />
                <Stop offset="1" stopColor={colorTokens['surface-950']} />
              </LinearGradient>
            </Defs>
            <Rect x={0} y={0} width={WHEEL_W} height={WHEEL_H} rx={14} fill="url(#drum)" stroke="rgba(255,255,255,0.16)" />
            {ridges.map(({ y, o }, i) => (
              <Line key={i} x1={8} y1={y} x2={WHEEL_W - 8} y2={y} stroke={colorTokens['surface-200']} strokeOpacity={0.15 + 0.55 * o} strokeWidth={1 + 1.2 * o} />
            ))}
            <Rect x={0} y={cy - 15} width={WHEEL_W} height={30} rx={6} fill="rgba(31,116,224,0.28)" stroke={accent} strokeWidth={2} />
            <Path d={`M-4 ${cy - 6}L3 ${cy}L-4 ${cy + 6}Z`} fill={accent} />
            <Path d={`M${WHEEL_W + 4} ${cy - 6}L${WHEEL_W - 3} ${cy}L${WHEEL_W + 4} ${cy + 6}Z`} fill={accent} />
          </Svg>
        </View>
      </GestureDetector>
      <Text fontSize={11} color="surface-300">
        ↑ {upMeans}
      </Text>
    </YStack>
  )
}
