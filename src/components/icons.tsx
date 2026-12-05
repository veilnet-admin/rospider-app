import Svg, { Circle, Path, Rect } from 'react-native-svg'

type IconProps = { size?: number; color: string }

export function StopIcon({ size = 20, color }: IconProps) {
  return (
    <Svg width={size} height={size} viewBox="0 0 20 20" fill="none" stroke={color} strokeWidth={2} strokeLinejoin="round">
      <Path d="M6.5 1.5 H13.5 L18.5 6.5 V13.5 L13.5 18.5 H6.5 L1.5 13.5 V6.5 Z" />
      <Path d="M6.5 10 H13.5" strokeLinecap="round" />
    </Svg>
  )
}

export function BatteryIcon({ color }: { color: string }) {
  return (
    <Svg width={22} height={14} viewBox="0 0 22 14" fill="none" stroke={color} strokeWidth={1.6}>
      <Rect x={1} y={1} width={17} height={12} rx={2.5} />
      <Path d="M20.5 5 L20.5 9" strokeLinecap="round" />
      <Rect x={3.5} y={3.5} width={9} height={7} rx={1} fill={color} stroke="none" />
    </Svg>
  )
}

export function PlayIcon({ size = 16, color }: IconProps) {
  return (
    <Svg width={size} height={size} viewBox="0 0 24 24">
      <Path d="M7 4.5 L19 12 L7 19.5 Z" fill={color} />
    </Svg>
  )
}

export function PauseIcon({ size = 16, color }: IconProps) {
  return (
    <Svg width={size} height={size} viewBox="0 0 24 24" fill={color}>
      <Rect x={6} y={5} width={4.2} height={14} rx={1.2} />
      <Rect x={13.8} y={5} width={4.2} height={14} rx={1.2} />
    </Svg>
  )
}

export function ResetIcon({ size = 18, color }: IconProps) {
  return (
    <Svg width={size} height={size} viewBox="0 0 24 24" fill="none" stroke={color} strokeWidth={2} strokeLinecap="round" strokeLinejoin="round">
      <Path d="M4.5 12 A7.5 7.5 0 1 1 6.7 17.3" />
      <Path d="M4.5 6.5 V12 H10" />
    </Svg>
  )
}

export function MapsIcon({ size = 18, color }: IconProps) {
  return (
    <Svg width={size} height={size} viewBox="0 0 24 24" fill="none" stroke={color} strokeWidth={1.8} strokeLinecap="round" strokeLinejoin="round">
      <Path d="M3 6.5 L9 4 L15 6.5 L21 4 V17.5 L15 20 L9 17.5 L3 20 Z" />
      <Path d="M9 4 V17.5 M15 6.5 V20" />
    </Svg>
  )
}

export function SquareStopIcon({ size = 16, color }: IconProps) {
  return (
    <Svg width={size} height={size} viewBox="0 0 24 24">
      <Rect x={6} y={6} width={12} height={12} rx={2} fill={color} />
    </Svg>
  )
}

export function InfoIcon({ size = 24, color }: IconProps) {
  return (
    <Svg width={size} height={size} viewBox="0 0 24 24" fill="none" stroke={color} strokeWidth={1.8} strokeLinecap="round">
      <Circle cx={12} cy={12} r={9} />
      <Path d="M12 11 V16.5 M12 7.6 V7.5" />
    </Svg>
  )
}

export function TargetIcon({ size = 18, color }: IconProps) {
  return (
    <Svg width={size} height={size} viewBox="0 0 24 24" fill="none" stroke={color} strokeWidth={1.8} strokeLinecap="round">
      <Circle cx={12} cy={12} r={7} />
      <Path d="M12 2 V5 M12 19 V22 M2 12 H5 M19 12 H22" />
    </Svg>
  )
}

export type ModeIconKind = 'line' | 'kick' | 'lidar' | 'balance' | 'gesture' | 'trajectory' | 'tracking' | 'selfdriving'

const MODE_PATHS: Record<ModeIconKind, string> = {
  line: 'M3 19 C8 19 8 12 12 12 S16 5 21 5 M17.5 3.6 L21 5 L19.4 8.4',
  kick: 'M12 3.5 A8.5 8.5 0 1 1 11.99 3.5 Z M12 8.2 L15.3 10.6 L14 14.5 H10 L8.7 10.6 Z',
  lidar:
    'M12 10.2 A1.8 1.8 0 1 1 11.99 10.2 Z M7.8 7.8 A6 6 0 0 0 7.8 16.2 M16.2 7.8 A6 6 0 0 1 16.2 16.2 M4.9 4.9 A10 10 0 0 0 4.9 19.1 M19.1 4.9 A10 10 0 0 1 19.1 19.1',
  balance: 'M6 8.5 H18 A3.5 3.5 0 0 1 18 15.5 H6 A3.5 3.5 0 0 1 6 8.5 Z M9.5 8.5 V15.5 M14.5 8.5 V15.5 M12 10.8 A1.2 1.2 0 1 1 11.99 10.8 Z',
  gesture:
    'M8 12.5 V5.5 A1.5 1.5 0 0 1 11 5.5 V11 M11 10.5 V4 A1.5 1.5 0 0 1 14 4 V11 M14 10.5 V5.5 A1.5 1.5 0 0 1 17 5.5 V12 M17 9.5 A1.5 1.5 0 0 1 20 9.5 V15 A7 7 0 0 1 13 22 H12 A6 6 0 0 1 7 19.3 L4.3 15.6 A1.6 1.6 0 0 1 6.9 13.8 L8 15.5',
  trajectory: 'M4 19 C6 12 10 17 12 11 S17 6 20 5',
  tracking: 'M12 5 A7 7 0 1 1 11.99 5 Z M12 9.5 A2.5 2.5 0 1 1 11.99 9.5 Z M12 2 V5 M12 19 V22 M2 12 H5 M19 12 H22',
  selfdriving: 'M8 21 L10.5 3 M16 21 L13.5 3 M12 19 V17 M12 13.5 V11.5 M12 8 V6.5',
}

export function isModeIconKind(kind: string): kind is ModeIconKind {
  return kind in MODE_PATHS
}

export function ModeIcon({ kind, size = 26, color }: IconProps & { kind: ModeIconKind }) {
  return (
    <Svg width={size} height={size} viewBox="0 0 24 24" fill="none" stroke={color} strokeWidth={1.8} strokeLinecap="round" strokeLinejoin="round">
      <Path d={MODE_PATHS[kind]} strokeDasharray={kind === 'trajectory' ? '2 3' : undefined} />
      {kind === 'trajectory' ? (
        <>
          <Circle cx={4} cy={19} r={1.6} />
          <Circle cx={20} cy={5} r={1.6} />
        </>
      ) : null}
    </Svg>
  )
}

// the two robot bodies seen from above, front at the top
export function RobotGlyph({ body, size = 32, color, strokeWidth = 2.4 }: IconProps & { body: 'walker' | 'rover'; strokeWidth?: number }) {
  return (
    <Svg width={size} height={size} viewBox="0 0 48 48" fill="none" stroke={color} strokeWidth={strokeWidth} strokeLinecap="round" strokeLinejoin="round">
      {body === 'walker' ? (
        <>
          <Rect x={17} y={13} width={14} height={22} rx={7} />
          <Rect x={20} y={7} width={8} height={5} rx={2} />
          <Path d="M17 18l-7-5-5 4M17 24H9l-5 5M17 30l-7 4-3 6M31 18l7-5 5 4M31 24h8l5 5M31 30l7 4 3 6" />
        </>
      ) : (
        <>
          <Rect x={14} y={9} width={20} height={30} rx={5} />
          <Rect x={6} y={9} width={6} height={12} rx={2} />
          <Rect x={36} y={9} width={6} height={12} rx={2} />
          <Rect x={6} y={27} width={6} height={12} rx={2} />
          <Rect x={36} y={27} width={6} height={12} rx={2} />
          <Circle cx={24} cy={23} r={4.5} />
          <Path d="M20 13h8" />
        </>
      )}
    </Svg>
  )
}

export function CameraIcon({ size = 20, color }: IconProps) {
  return (
    <Svg width={size} height={size} viewBox="0 0 40 40" fill="none" stroke={color} strokeWidth={2.4}>
      <Rect x={4} y={10} width={24} height={20} rx={3} />
      <Path d="M28 17l8-5v16l-8-5z" />
    </Svg>
  )
}

export function OfflineIcon({ size = 36, color }: IconProps) {
  return (
    <Svg width={size} height={size} viewBox="0 0 36 36" fill="none" stroke={color} strokeWidth={2} strokeLinecap="round">
      <Path d="M5 14a19 19 0 0 1 26 0M10 19a12 12 0 0 1 16 0M15 24a5 5 0 0 1 6 0M6 6l24 24" />
    </Svg>
  )
}

export function PlusIcon({ size = 18, color }: IconProps) {
  return (
    <Svg width={size} height={size} viewBox="0 0 24 24" fill="none" stroke={color} strokeWidth={2.2} strokeLinecap="round">
      <Path d="M12 5v14M5 12h14" />
    </Svg>
  )
}

export function MoreIcon({ size = 20, color }: IconProps) {
  return (
    <Svg width={size} height={size} viewBox="0 0 20 20" fill={color}>
      <Circle cx={4} cy={10} r={1.8} />
      <Circle cx={10} cy={10} r={1.8} />
      <Circle cx={16} cy={10} r={1.8} />
    </Svg>
  )
}

export function BackIcon({ size = 20, color }: IconProps) {
  return (
    <Svg width={size} height={size} viewBox="0 0 20 20" fill="none" stroke={color} strokeWidth={2} strokeLinecap="round" strokeLinejoin="round">
      <Path d="M12.5 4l-6 6 6 6" />
    </Svg>
  )
}

export function CloseIcon({ size = 16, color }: IconProps) {
  return (
    <Svg width={size} height={size} viewBox="0 0 18 18" fill="none" stroke={color} strokeWidth={2} strokeLinecap="round">
      <Path d="M4 4l10 10M14 4L4 14" />
    </Svg>
  )
}

export function FleetIcon({ size = 28, color }: IconProps) {
  return (
    <Svg width={size} height={size} viewBox="0 0 28 28" fill="none" stroke={color} strokeWidth={2}>
      <Rect x={3} y={3} width={9} height={9} rx={2} />
      <Rect x={16} y={3} width={9} height={9} rx={2} />
      <Rect x={3} y={16} width={9} height={9} rx={2} />
      <Rect x={16} y={16} width={9} height={9} rx={2} />
    </Svg>
  )
}

export function CaretIcon({ size = 18, color, up }: IconProps & { up?: boolean }) {
  return (
    <Svg width={size} height={size} viewBox="0 0 18 18" fill="none" stroke={color} strokeWidth={2.2} strokeLinecap="round" strokeLinejoin="round">
      <Path d={up ? 'M4 11l5-5 5 5' : 'M4 7l5 5 5-5'} />
    </Svg>
  )
}
