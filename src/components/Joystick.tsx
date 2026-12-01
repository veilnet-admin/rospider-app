import { Gesture, GestureDetector } from 'react-native-gesture-handler'
import Animated, { useAnimatedStyle, useSharedValue, withSpring } from 'react-native-reanimated'
import { View } from 'tamagui'

type Props = {
  width: number
  height: number
  knob: number
  // 'x' locks the knob to a horizontal track, 'y' to a vertical one
  axis: 'both' | 'x' | 'y'
  label: string
  disabled?: boolean
  // x right-positive, y up-positive, each in [-1, 1]
  onMove: (x: number, y: number) => void
}

// a stick floating over the camera: the knob follows the finger and springs back on release
export function Joystick({ width, height, knob, axis, label, disabled, onMove }: Props) {
  const tx = useSharedValue(0)
  const ty = useSharedValue(0)
  const reach = axis === 'y' ? 0 : (width - knob) / 2
  const reachY = axis === 'x' ? 0 : (height - knob) / 2
  const move = (px: number, py: number) => {
    let dx = axis === 'y' ? 0 : px - width / 2
    let dy = axis === 'x' ? 0 : py - height / 2
    if (axis === 'both') {
      const distance = Math.hypot(dx, dy)
      if (distance > reach) {
        dx = (dx / distance) * reach
        dy = (dy / distance) * reach
      }
    } else {
      dx = Math.max(-reach, Math.min(reach, dx))
      dy = Math.max(-reachY, Math.min(reachY, dy))
    }
    tx.set(dx)
    ty.set(dy)
    onMove(reach ? dx / reach : 0, reachY ? -dy / reachY : 0)
  }
  const release = () => {
    tx.set(withSpring(0))
    ty.set(withSpring(0))
    onMove(0, 0)
  }
  // the React Compiler keeps this gesture until its inputs change
  const pan = Gesture.Pan()
    .runOnJS(true)
    .enabled(!disabled)
    .minDistance(0)
    .shouldCancelWhenOutside(false)
    .onBegin((e) => move(e.x, e.y))
    .onUpdate((e) => move(e.x, e.y))
    .onFinalize(release)

  const knobStyle = useAnimatedStyle(() => ({
    transform: [{ translateX: tx.get() }, { translateY: ty.get() }],
  }))

  return (
    <GestureDetector gesture={pan}>
      <View
        w={width}
        h={height}
        rounded="full"
        bg="rgba(0, 0, 0, 0.35)"
        borderWidth={1}
        borderColor="rgba(255, 255, 255, 0.16)"
        items="center"
        justify="center"
        opacity={disabled ? 0.4 : 1}
        role="slider"
        aria-label={label}
        aria-disabled={disabled}
      >
        {axis === 'both' ? (
          <>
            <View position="absolute" w={1} h={height - 24} bg="border-color" />
            <View position="absolute" h={1} w={width - 24} bg="border-color" />
            <View position="absolute" w={reach * 1.3} h={reach * 1.3} rounded="full" borderWidth={1} borderColor="border-color" />
          </>
        ) : axis === 'y' ? (
          <View position="absolute" h={1} w={width - 20} bg="border-color" />
        ) : (
          <View position="absolute" w={1} h={height - 20} bg="border-color" />
        )}
        <Animated.View style={[{ width: knob, height: knob }, knobStyle]}>
          <View flex={1} rounded="full" bg="accent-background" borderWidth={3} borderColor="brand-300" items="center" justify="center">
            <View w={knob * 0.36} h={knob * 0.36} rounded="full" borderWidth={2} borderColor="white" opacity={0.5} />
          </View>
        </Animated.View>
      </View>
    </GestureDetector>
  )
}
