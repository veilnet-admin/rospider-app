import Svg, { Circle, G, Path, Rect } from 'react-native-svg'
import { Text, XStack, YStack } from 'tamagui'

import type { LaserScan } from '@/ros/commands'
import { useTopic } from '@/ros/FleetProvider'
import type { RobotSession } from '@/ros/session'
import { nearestObstacle } from '@/ros/telemetry'

import { GLASS, GLASS_BORDER } from '../Overlay'

const W = 204
const H = 180
const CX = W / 2
const CY = 96
// two rings: 1 m and 2 m
const PX_PER_M = 40
const MAX_M = 2.2
// returns this close are drawn as the nearest obstacle
const NEAR_BAND_M = 0.08

// what the LiDAR sees around the robot, front at the top, over the camera
export function LidarMini({ session }: { session: RobotSession }) {
  const scan = useTopic<LaserScan>(session, session.profile.scanTopic, 'sensor_msgs/msg/LaserScan', 300)
  const nearest = nearestObstacle(scan)

  let far = ''
  let near = ''
  if (scan) {
    scan.ranges.forEach((r, i) => {
      if (r === null || !Number.isFinite(r) || r < scan.range_min || r > MAX_M) return
      const a = scan.angle_min + i * scan.angle_increment
      // laser frame: x forward, y left; screen: forward is up
      const point = `M${(CX - r * Math.sin(a) * PX_PER_M).toFixed(1)} ${(CY - r * Math.cos(a) * PX_PER_M).toFixed(1)}h0.01`
      if (nearest && r - nearest.range < NEAR_BAND_M) near += point
      else far += point
    })
  }

  return (
    <YStack theme="dark" w={228} p="3" gap="2" rounded="2xl" bg={GLASS} borderWidth={1} borderColor={GLASS_BORDER} aria-label="LiDAR around the robot">
      <XStack items="baseline" justify="space-between">
        <Text fontSize="xs" fontWeight="600" letterSpacing={1} textTransform="uppercase" opacity={0.7}>
          LiDAR
        </Text>
        <Text fontFamily="mono" fontSize="xs" color={nearest ? 'stop-400' : 'color'} opacity={nearest ? 1 : 0.6}>
          {nearest ? `${nearest.range.toFixed(2)} m ${nearest.direction}` : scan ? 'Clear' : 'No LiDAR data'}
        </Text>
      </XStack>
      <Svg width={W} height={H} viewBox={`0 0 ${W} ${H}`} accessibilityLabel={nearest ? `Nearest obstacle ${nearest.range.toFixed(2)} metres ${nearest.direction}` : 'No obstacles seen'}>
        <Circle cx={CX} cy={CY} r={2 * PX_PER_M} fill="none" stroke="#2e333d" />
        <Circle cx={CX} cy={CY} r={PX_PER_M} fill="none" stroke="#2e333d" />
        <G>
          <Rect x={CX - 7} y={CY - 10} width={14} height={20} rx={4} fill="none" stroke="#60a5fa" strokeWidth={2} />
          <Path d={`M${CX} ${CY - 12} v-6`} stroke="#60a5fa" strokeWidth={2} strokeLinecap="round" />
        </G>
        {far ? <Path d={far} stroke="#c8cdd6" strokeWidth={3.5} strokeLinecap="round" /> : null}
        {near ? <Path d={near} stroke="#fb923c" strokeWidth={5} strokeLinecap="round" /> : null}
      </Svg>
    </YStack>
  )
}
