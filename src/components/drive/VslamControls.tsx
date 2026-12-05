import { useEffect, useState } from 'react'
import { Text, View, XStack, YStack } from 'tamagui'

import { MjpegView } from '@/components/MjpegView'
import { GLASS, GLASS_BORDER } from '@/components/Overlay'
import { Mono } from '@/components/Panel'
import { useSessionState, useVslamState } from '@/ros/FleetProvider'
import { SMALL_STREAM, type RobotSession } from '@/ros/session'
import { formatVoxelCount, type VslamState } from '@/ros/vslam'

type ControlsProps = {
  vslam: VslamState
  follow: boolean
  showPip: boolean
  mapsOpen: boolean
  busy?: boolean
  onToggleRun: () => void
  onReset: () => void
  onFollow: () => void
  onTogglePip: () => void
  onToggleMaps: () => void
}

const STATUS_LABEL: Record<VslamState['stats']['status'], string> = {
  idle: 'Idle',
  tracking: 'Tracking',
  odom: 'Odom',
  paused: 'Paused',
}

export function VslamControlsRow({
  vslam,
  follow,
  showPip,
  mapsOpen,
  busy = false,
  onToggleRun,
  onReset,
  onFollow,
  onTogglePip,
  onToggleMaps,
}: ControlsProps) {
  const { stats, running, available } = vslam
  const [confirmReset, setConfirmReset] = useState(false)
  const controlsDisabled = !available || busy

  useEffect(() => {
    if (!confirmReset) return
    const timer = setTimeout(() => setConfirmReset(false), 3000)
    return () => clearTimeout(timer)
  }, [confirmReset])

  const dotBg =
    stats.status === 'tracking'
      ? 'ok-400'
      : stats.status === 'odom' || stats.status === 'paused'
        ? 'warn-400'
        : 'surface-500'

  const handleResetTap = () => {
    if (controlsDisabled) return
    if (stats.voxelCount > 0 && !confirmReset) {
      setConfirmReset(true)
      return
    }
    setConfirmReset(false)
    onReset()
  }

  return (
    <XStack flexWrap="wrap" gap="2.5" pointerEvents="box-none">
      <XStack theme="dark" items="center" gap="1" p="1" rounded="xl" bg={GLASS} borderWidth={1} borderColor={GLASS_BORDER} opacity={controlsDisabled ? 0.55 : 1}>
        <XStack items="center" gap="2" pl="2.5" pr="2">
          <View w={8} h={8} rounded="full" bg={dotBg} />
          <Text fontSize="xs" fontWeight="600" letterSpacing={0.8} textTransform="uppercase">
            {STATUS_LABEL[stats.status]}
          </Text>
        </XStack>
        <View
          h={44}
          px="3.5"
          items="center"
          justify="center"
          rounded="lg"
          bg="accent-background"
          role="button"
          aria-disabled={controlsDisabled}
          onPress={controlsDisabled ? undefined : onToggleRun}
        >
          <Text fontSize="sm" fontWeight="600" color="accent-color">
            {running ? 'Pause' : stats.voxelCount > 0 ? 'Resume' : 'Start'}
          </Text>
        </View>
        <View
          h={44}
          px="3"
          items="center"
          justify="center"
          rounded="lg"
          bg={confirmReset ? 'stop-700' : 'transparent'}
          role="button"
          aria-disabled={controlsDisabled}
          onPress={controlsDisabled ? undefined : handleResetTap}
        >
          <Text fontSize="sm" fontWeight={confirmReset ? '600' : '500'} color={confirmReset ? 'white' : 'color'} opacity={confirmReset ? 1 : 0.88}>
            {confirmReset ? 'Confirm?' : 'Reset'}
          </Text>
        </View>
      </XStack>

      <XStack theme="dark" items="center" gap="1" p="1" rounded="xl" bg={GLASS} borderWidth={1} borderColor={GLASS_BORDER}>
        <ToggleChip label="Follow" active={follow} onPress={onFollow} />
        <ToggleChip label="Camera" active={showPip} onPress={onTogglePip} />
        <ToggleChip label="Maps" active={mapsOpen} disabled={!available} onPress={onToggleMaps} />
      </XStack>

      <XStack theme="dark" h={54} items="center" gap="3" px="3.5" rounded="xl" bg={GLASS} borderWidth={1} borderColor={GLASS_BORDER}>
        <Metric label="Rate" value={`${stats.fps.toFixed(1)} Hz`} />
        <Metric label="Voxels" value={formatVoxelCount(stats.voxelCount)} />
        <Metric label="KF" value={String(stats.keyframeCount)} />
        <Metric label="Loops" value={String(stats.loopCount)} highlight={stats.loopCount > 0} />
      </XStack>
    </XStack>
  )
}

function ToggleChip({ label, active, disabled, onPress }: { label: string; active: boolean; disabled?: boolean; onPress: () => void }) {
  return (
    <View
      h={44}
      px="3"
      items="center"
      justify="center"
      rounded="lg"
      bg={active ? 'accent-background' : 'transparent'}
      opacity={disabled ? 0.5 : 1}
      role="button"
      aria-pressed={active}
      aria-disabled={disabled}
      onPress={disabled ? undefined : onPress}
    >
      <Text fontSize="sm" fontWeight={active ? '600' : '500'} color={active ? 'accent-color' : 'color'} opacity={active ? 1 : 0.85}>
        {label}
      </Text>
    </View>
  )
}

function Metric({ label, value, highlight }: { label: string; value: string; highlight?: boolean }) {
  return (
    <XStack items="baseline" gap="1.5">
      <Text fontSize="xs" opacity={0.6}>
        {label}
      </Text>
      <Mono fontSize="sm" fontWeight="600" color={highlight ? 'ok-400' : 'color'}>
        {value}
      </Mono>
    </XStack>
  )
}

export function VslamBackgroundBadge({ vslam, onOpenMap }: { vslam: VslamState; onOpenMap: () => void }) {
  if (!vslam.available || !vslam.running) return null
  return (
    <XStack
      theme="dark"
      h={54}
      items="center"
      gap="2"
      px="3.5"
      rounded="xl"
      bg={GLASS}
      borderWidth={1}
      borderColor="ok-700"
      role="button"
      aria-label="Open 3D map"
      onPress={onOpenMap}
    >
      <View w={8} h={8} rounded="full" bg="ok-400" />
      <Text fontSize="sm" fontWeight="600" color="ok-300">
        Mapping
      </Text>
      <Mono fontSize="sm" color="ok-200">
        {formatVoxelCount(vslam.stats.voxelCount)}
      </Mono>
    </XStack>
  )
}

export function VslamCameraPip({ session }: { session: RobotSession }) {
  const { status } = useSessionState(session)
  const vslam = useVslamState(session)
  const online = status === 'connected'

  return (
    <YStack theme="dark" w={228} p="2" gap="1.5" rounded="2xl" bg={GLASS} borderWidth={1} borderColor={GLASS_BORDER}>
      <XStack items="baseline" justify="space-between" px="1.5">
        <Text fontSize="xs" fontWeight="600" letterSpacing={1} textTransform="uppercase" opacity={0.7}>
          RGB Camera
        </Text>
        <Mono fontSize="xs" color="ok-400">
          {vslam.stats.visualInliers} pts
        </Mono>
      </XStack>
      <View h={124} rounded="xl" overflow="hidden" bg="video">
        {online ? (
          <MjpegView url={session.videoUrl(session.profile.feeds.rgb, SMALL_STREAM)} compact fit="cover" />
        ) : (
          <YStack flex={1} items="center" justify="center">
            <Text fontSize="xs" opacity={0.7}>
              Offline
            </Text>
          </YStack>
        )}
      </View>
    </YStack>
  )
}
