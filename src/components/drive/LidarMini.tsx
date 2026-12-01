import { useMemo } from 'react'
import Svg, { Circle, G, Path, Rect } from 'react-native-svg'
import { Text, XStack, YStack } from 'tamagui'

import type { LaserScan } from '@/ros/commands'
import { useTopic } from '@/ros/FleetProvider'
import type { RobotSession } from '@/ros/session'
import { nearestObstacle, scanPoints } from '@/ros/telemetry'
import { colorTokens } from '@/theme/palettes'

import { GLASS, GLASS_BORDER } from '../Overlay'

const W = 204
const H = 180
const CX = W / 2
const CY = 90
// two rings: 1 m and 2 m
const PX_PER_M = 40
const MAX_M = 2.2
// closer than this, the nearest obstacle is shown in the alarm colour
const NEAR_M = 0.5
// returns this close to the nearest are drawn with it
const NEAR_BAND_M = 0.08

const path = (points: { x: number; y: number }[]) =>
  points.map((p) => `M${(CX + p.x * PX_PER_M).toFixed(1)} ${(CY - p.y * PX_PER_M).toFixed(1)}h0.01`).join('')

// what the LiDAR sees around the robot, front at the top, over the camera
export function LidarMini({ session }: { session: RobotSession }) {
  const scan = useTopic<LaserScan>(session, session.profile.scanTopic, 'sensor_msgs/msg/LaserScan', 300)

  const { nearest, far, near } = useMemo(() => {
    const nearest = nearestObstacle(scan)
    const points = scanPoints(scan, MAX_M)
    const close = nearest !== null && nearest.range < NEAR_M
    const isNear = (r: number) => close && r - nearest.range < NEAR_BAND_M
    return { nearest, far: path(points.filter((p) => !isNear(p.r))), near: path(points.filter((p) => isNear(p.r))) }
  }, [scan])

  const alarm = nearest !== null && nearest.range < NEAR_M
  const reading = !scan
    ? 'No LiDAR data'
    : !nearest || nearest.range > MAX_M
      ? `Clear within ${MAX_M.toFixed(0)} m`
      : `${nearest.range.toFixed(2)} m ${nearest.direction}`

  return (
    <YStack theme="dark" w={228} p="3" gap="2" rounded="2xl" bg={GLASS} borderWidth={1} borderColor={GLASS_BORDER}>
      <XStack items="baseline" justify="space-between">
        <Text fontSize="xs" fontWeight="600" letterSpacing={1} textTransform="uppercase" opacity={0.7}>
          LiDAR
        </Text>
        <Text fontFamily="mono" fontSize="xs" color={alarm ? 'stop-400' : 'color'} opacity={alarm ? 1 : 0.75}>
          {reading}
        </Text>
      </XStack>
      <Svg width={W} height={H} viewBox={`0 0 ${W} ${H}`} accessibilityLabel={`LiDAR around the robot: ${reading}`}>
        <Circle cx={CX} cy={CY} r={2 * PX_PER_M} fill="none" stroke={colorTokens['surface-800']} />
        <Circle cx={CX} cy={CY} r={PX_PER_M} fill="none" stroke={colorTokens['surface-800']} />
        <G>
          <Rect x={CX - 7} y={CY - 10} width={14} height={20} rx={4} fill="none" stroke={colorTokens['brand-400']} strokeWidth={2} />
          <Path d={`M${CX} ${CY - 12} v-6`} stroke={colorTokens['brand-400']} strokeWidth={2} strokeLinecap="round" />
        </G>
        {far ? <Path d={far} stroke={colorTokens['surface-300']} strokeWidth={3.5} strokeLinecap="round" /> : null}
        {near ? <Path d={near} stroke={colorTokens['stop-400']} strokeWidth={5} strokeLinecap="round" /> : null}
      </Svg>
    </YStack>
  )
}
