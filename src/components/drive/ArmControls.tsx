import { Text, XStack, YStack } from 'tamagui'

import type { useArmJoints } from '@/hooks/useArmJoints'
import { JOINTS, type JointKey } from '@/motion/armJoints'

import { Glass, GLASS_LIGHT } from '../Overlay'
import { ThumbWheel, WHEEL_W } from './ThumbWheel'

type Arm = ReturnType<typeof useArmJoints>

const ARM_BORDER = 'rgba(96,165,250,0.5)'
const GAP = 10
const PAD = 14
const SIDE_COLUMN_W = 128

// what rolling each wheel up does
const UP_MEANS: Record<JointKey, string> = { base: 'left', shoulder: 'up', elbow: 'up', wrist: 'up', roll: 'twist' }

const NOTES: Record<NonNullable<Arm['note']> | 'ready', string> = {
  ready: 'Roll a wheel: the joint follows it, and stops short of the body and floor.',
  reading: 'Reading where the arm is…',
  'no-reading': 'No reading of the arm from the robot: the wheels stay off.',
  'rest-blocked': 'Rest would pass through the body or legs: raise the arm first.',
}

const LEFT: JointKey[] = ['base', 'shoulder', 'elbow']
const RIGHT: JointKey[] = ['wrist', 'roll']
const cardWidth = (wheels: number, extra = 0) => wheels * (WHEEL_W + 8) + (wheels - 1) * GAP + extra + PAD * 2
export const ARM_LEFT_W = cardWidth(LEFT.length)
export const ARM_RIGHT_W = cardWidth(RIGHT.length, GAP + SIDE_COLUMN_W)

function Wheels({ arm, keys, disabled }: { arm: Arm; keys: JointKey[]; disabled: boolean }) {
  return (
    <>
      {keys.map((key) => {
        const joint = JOINTS.find((j) => j.key === key)!
        return (
          <ThumbWheel
            key={key}
            label={joint.label}
            value={arm.angles ? arm.angles[key] : null}
            min={joint.min}
            max={joint.max}
            upMeans={UP_MEANS[key]}
            disabled={disabled}
            onChange={(deg) => arm.turn(key, deg)}
          />
        )
      })}
    </>
  )
}

// base, shoulder and elbow
export function ArmWheelsLeft({ arm, disabled }: { arm: Arm; disabled: boolean }) {
  return (
    <Glass position="absolute" l={16} b={16} flexDirection="row" gap={GAP} p={PAD} rounded="2xl" bg={GLASS_LIGHT} borderColor={ARM_BORDER}>
      <Wheels arm={arm} keys={LEFT} disabled={disabled} />
    </Glass>
  )
}

// wrist and roll, the gripper and Rest
export function ArmWheelsRight({ arm, disabled }: { arm: Arm; disabled: boolean }) {
  const closed = arm.grip === 'closed'
  const gripLabel = arm.grip === null ? 'Grip' : closed ? 'Closed' : 'Open'
  const gripHint = arm.grip === null ? 'tap to close' : closed ? 'tap to open' : 'tap to grab'
  return (
    <Glass position="absolute" r={16} b={16} flexDirection="row" gap={GAP} p={PAD} rounded="2xl" bg={GLASS_LIGHT} borderColor={ARM_BORDER}>
      <Wheels arm={arm} keys={RIGHT} disabled={disabled} />
      <YStack w={SIDE_COLUMN_W} gap="2" pt="5" opacity={disabled ? 0.5 : 1}>
        <YStack
          h={64}
          items="center"
          justify="center"
          gap="0.5"
          rounded="xl"
          bg={closed ? 'brand-700' : 'surface-800'}
          role="button"
          aria-label={`Gripper ${arm.grip ?? 'state unknown'}. ${gripHint}`}
          onPress={disabled ? undefined : arm.toggleGrip}
        >
          <Text fontSize="base" fontWeight="700" color="white">
            {gripLabel}
          </Text>
          <Text fontSize="xs" color="white" opacity={0.8}>
            {gripHint}
          </Text>
        </YStack>
        <XStack
          h={48}
          items="center"
          justify="center"
          rounded="lg"
          borderWidth={1}
          borderColor="surface-700"
          role="button"
          aria-disabled={disabled || !arm.angles}
          opacity={arm.angles ? 1 : 0.5}
          onPress={disabled || !arm.angles ? undefined : arm.rest}
        >
          <Text fontSize="sm" fontWeight="600" color="white">
            Rest
          </Text>
        </XStack>
        <Text fontSize={11} lineHeight={1.35} color="surface-300">
          {NOTES[arm.note ?? 'ready']}
        </Text>
      </YStack>
    </Glass>
  )
}
