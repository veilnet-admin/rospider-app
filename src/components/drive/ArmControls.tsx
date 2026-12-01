import { Text, View, XStack, YStack } from 'tamagui'

import { Joystick } from '../Joystick'
import { Glass, GLASS_LIGHT } from '../Overlay'
import { PanelTitle } from '../Panel'
import { CaretIcon } from '../icons'

type Arm = {
  grip: 'open' | 'closed'
  setStick: (x: number, y: number) => void
  setLift: (y: number) => void
  setWrist: (direction: -1 | 0 | 1) => void
  toggleGrip: () => void
  rest: () => void
}

const ARM_BORDER = 'rgba(96,165,250,0.5)'

// the gripper stick: up pushes out, down pulls in, sideways swings it
export function GripperStick({ arm, disabled, width }: { arm: Arm; disabled: boolean; width: number }) {
  return (
    <Glass position="absolute" l={16} b={16} w={width} px="4" pt="3" pb="4" gap="2" items="center" rounded="2xl" bg={GLASS_LIGHT} borderColor={ARM_BORDER}>
      <View self="flex-start">
        <Text fontSize="xs" fontWeight="600" letterSpacing={1} textTransform="uppercase" color="brand-300">
          Gripper
        </Text>
      </View>
      <View w={188} h={188}>
        <Joystick overlay width={188} height={188} knob={64} axis="both" label="Move the gripper: up pushes it out, down pulls it in, sideways swings it" disabled={disabled} onMove={arm.setStick} />
        <EdgeLabel t={8} l={0} r={0}>
          OUT
        </EdgeLabel>
        <EdgeLabel b={8} l={0} r={0}>
          IN
        </EdgeLabel>
        <EdgeLabel l={10} t={86}>
          L
        </EdgeLabel>
        <EdgeLabel r={10} t={86}>
          R
        </EdgeLabel>
      </View>
    </Glass>
  )
}

// lift, grip, wrist and rest
export function ArmSide({ arm, disabled, width }: { arm: Arm; disabled: boolean; width: number }) {
  const closed = arm.grip === 'closed'
  return (
    <Glass position="absolute" r={16} b={16} w={width} px="4" pt="3" pb="4" gap="3" rounded="2xl" bg={GLASS_LIGHT} borderColor={ARM_BORDER} flexDirection="row" opacity={disabled ? 0.5 : 1}>
      <YStack items="center" gap="2">
        <Text fontSize="xs" fontWeight="600" letterSpacing={1} textTransform="uppercase" color="brand-300">
          Lift
        </Text>
        <View w={76} h={188}>
          <Joystick overlay width={76} height={188} knob={60} axis="y" label="Lift the gripper" disabled={disabled} onMove={(_, y) => arm.setLift(y)} />
          <EdgeLabel t={8} l={0} r={0}>
            UP
          </EdgeLabel>
          <EdgeLabel b={8} l={0} r={0}>
            DOWN
          </EdgeLabel>
        </View>
      </YStack>
      <YStack flex={1} gap="2" pt="5">
        <YStack
          h={64}
          items="center"
          justify="center"
          gap="0.5"
          rounded="xl"
          bg={closed ? 'brand-700' : 'surface-800'}
          role="button"
          aria-label={closed ? 'Gripper closed. Tap to open' : 'Gripper open. Tap to close'}
          onPress={disabled ? undefined : arm.toggleGrip}
        >
          <Text fontSize="base" fontWeight="700" color="white">
            {closed ? 'Closed' : 'Open'}
          </Text>
          <Text fontSize="xs" color="white" opacity={0.8}>
            {closed ? 'tap to open' : 'tap to grab'}
          </Text>
        </YStack>
        <PanelTitle>Wrist</PanelTitle>
        <XStack gap="1.5">
          <HoldButton label="Hold to tilt the wrist up" disabled={disabled} onHold={(held) => arm.setWrist(held ? 1 : 0)} up />
          <HoldButton label="Hold to tilt the wrist down" disabled={disabled} onHold={(held) => arm.setWrist(held ? -1 : 0)} />
        </XStack>
        <XStack h={44} items="center" justify="center" rounded="lg" borderWidth={1} borderColor="surface-700" role="button" onPress={disabled ? undefined : arm.rest}>
          <Text fontSize="sm" fontWeight="600" color="white">
            Rest
          </Text>
        </XStack>
      </YStack>
    </Glass>
  )
}

function HoldButton({ label, onHold, disabled, up }: { label: string; onHold: (held: boolean) => void; disabled: boolean; up?: boolean }) {
  return (
    <View
      flex={1}
      h={44}
      items="center"
      justify="center"
      rounded="lg"
      bg="surface-800 press:brand-700"
      role="button"
      aria-label={label}
      onPressIn={disabled ? undefined : () => onHold(true)}
      onPressOut={() => onHold(false)}
    >
      <CaretIcon color="#f7f8fa" up={up} />
    </View>
  )
}

function EdgeLabel({ children, ...pos }: { children: string; t?: number; b?: number; l?: number; r?: number }) {
  return (
    <Text position="absolute" {...pos} text={pos.l !== undefined && pos.r !== undefined ? 'center' : undefined} fontSize={11} fontWeight="600" color="#c8cdd6" pointerEvents="none">
      {children}
    </Text>
  )
}
