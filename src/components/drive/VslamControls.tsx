import { useEffect, useState } from 'react'
import { Text, View, XStack, YStack } from 'tamagui'

import { MapsIcon, PauseIcon, PlayIcon, ResetIcon, TargetIcon } from '@/components/icons'
import { MjpegView } from '@/components/MjpegView'
import { GLASS, GLASS_BORDER } from '@/components/Overlay'
import { Mono } from '@/components/Panel'
import { useSessionState, useVslamState } from '@/ros/FleetProvider'
import { SMALL_STREAM, type RobotSession } from '@/ros/session'
import { formatVoxelCount, type VslamState } from '@/ros/vslam'
import { colorTokens } from '@/theme/palettes'

// Toggle switch matching DepthSwitch, for showing/hiding the live RGB PiP over the 3D map.
export function CameraSwitch({ on, onChange }: { on: boolean; onChange: (on: boolean) => void }) {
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
      role="switch"
      aria-checked={on}
      aria-label="Camera picture-in-picture"
      onPress={() => onChange(!on)}
    >
      <XStack w={38} h={24} p={3} rounded="full" bg={on ? 'brand-600' : 'surface-700'} justify={on ? 'flex-end' : 'flex-start'}>
        <View w={18} h={18} rounded="full" bg="white" />
      </XStack>
      <Text fontSize="sm" fontWeight="600">
        Camera
      </Text>
    </XStack>
  )
}

// Compact icon-only tracking controls (status indicator + play/pause icon + reset icon with two-tap confirm).
export function VslamTrackingControls({
  vslam,
  busy = false,
  onToggleRun,
  onReset,
}: {
  vslam: VslamState
  busy?: boolean
  onToggleRun: () => void
  onReset: () => void
}) {
  const { stats, running, available } = vslam
  const [confirmReset, setConfirmReset] = useState(false)
  const disabled = !available || busy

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
    if (disabled) return
    if (stats.voxelCount > 0 && !confirmReset) {
      setConfirmReset(true)
      return
    }
    setConfirmReset(false)
    onReset()
  }

  return (
    <XStack
      theme="dark"
      h={54}
      items="center"
      gap="1"
      pl="2.5"
      pr="1"
      rounded="xl"
      bg={GLASS}
      borderWidth={1}
      borderColor={GLASS_BORDER}
      opacity={disabled ? 0.5 : 1}
    >
      <View
        w={8}
        h={8}
        mr="1"
        rounded="full"
        bg={dotBg}
        aria-label={`VSLAM status: ${stats.status}`}
      />
      <View
        w={44}
        h={44}
        items="center"
        justify="center"
        rounded="lg"
        bg={running ? 'accent-background' : 'rgba(255,255,255,0.10)'}
        role="button"
        aria-label={running ? 'Pause mapping' : 'Start mapping'}
        aria-disabled={disabled}
        onPress={disabled ? undefined : onToggleRun}
      >
        {running ? <PauseIcon size={17} color={colorTokens.white} /> : <PlayIcon size={17} color={colorTokens.white} />}
      </View>
      <View
        h={44}
        minW={44}
        px={confirmReset ? '2.5' : '0'}
        items="center"
        justify="center"
        rounded="lg"
        bg={confirmReset ? 'stop-700' : 'transparent'}
        role="button"
        aria-label={confirmReset ? 'Confirm reset map' : 'Reset map'}
        aria-disabled={disabled}
        onPress={disabled ? undefined : handleResetTap}
      >
        {confirmReset ? (
          <Text fontSize="xs" fontWeight="600" color="white">
            Reset?
          </Text>
        ) : (
          <ResetIcon size={18} color={colorTokens['surface-200']} />
        )}
      </View>
    </XStack>
  )
}

// Standalone map-management trigger button (opens Saved Maps & .PLY export drawer).
export function MapsManagerButton({
  open,
  disabled,
  onPress,
}: {
  open: boolean
  disabled?: boolean
  onPress: () => void
}) {
  return (
    <XStack
      theme="dark"
      h={54}
      items="center"
      gap="2"
      px="3.5"
      rounded="xl"
      bg={open ? 'accent-background' : GLASS}
      borderWidth={1}
      borderColor={open ? 'rgba(96,165,250,0.6)' : GLASS_BORDER}
      opacity={disabled ? 0.5 : 1}
      role="button"
      aria-expanded={open}
      aria-disabled={disabled}
      aria-label="Manage saved maps"
      onPress={disabled ? undefined : onPress}
    >
      <MapsIcon size={18} color={colorTokens.white} />
      <Text fontSize="sm" fontWeight="600" color={open ? 'accent-color' : 'color'}>
        Maps
      </Text>
    </XStack>
  )
}

// Standalone map recenter button placed next to the drive controls (re-locks Follow camera onto robot).
export function MapRecenterButton({ active, onPress }: { active: boolean; onPress: () => void }) {
  return (
    <XStack
      theme="dark"
      h={48}
      items="center"
      gap="2"
      px="3.5"
      rounded="full"
      bg={GLASS}
      borderWidth={1}
      borderColor={active ? 'rgba(96,165,250,0.65)' : GLASS_BORDER}
      role="button"
      aria-pressed={active}
      aria-label={active ? 'Following robot' : 'Recenter map on robot'}
      onPress={onPress}
    >
      <TargetIcon size={18} color={active ? colorTokens['brand-400'] : colorTokens['surface-200']} />
      {!active ? (
        <Text fontSize="xs" fontWeight="600" color="color">
          Recenter
        </Text>
      ) : null}
    </XStack>
  )
}

// Compact VSLAM sensor metrics strip rendered alongside the bottom sensor/velocity readouts.
export function VslamMetricsStrip({ vslam }: { vslam: VslamState }) {
  const { stats } = vslam
  return (
    <XStack theme="dark" h={34} items="center" gap="3" px="3" rounded="lg" bg={GLASS} borderWidth={1} borderColor={GLASS_BORDER}>
      <Metric label="Rate" value={`${stats.fps.toFixed(1)} Hz`} />
      <Metric label="Voxels" value={formatVoxelCount(stats.voxelCount)} />
      <Metric label="KF" value={String(stats.keyframeCount)} />
      <Metric label="Loops" value={String(stats.loopCount)} highlight={stats.loopCount > 0} />
    </XStack>
  )
}

function Metric({ label, value, highlight }: { label: string; value: string; highlight?: boolean }) {
  return (
    <XStack items="baseline" gap="1.5">
      <Text fontSize="xs" opacity={0.6}>
        {label}
      </Text>
      <Mono fontSize="xs" fontWeight="600" color={highlight ? 'ok-400' : 'color'}>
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
