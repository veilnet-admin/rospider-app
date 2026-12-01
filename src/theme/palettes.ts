// The app's colour ramps, 50 (palest) to 950 (deepest). themes.input.ts builds the
// light and dark themes from them; dark reads each ramp in reverse.
export const palettes = {
  // cool graphite, hue 220: the ground in light and dark
  surface: ['#f7f8fa', '#eef0f3', '#dfe2e8', '#c8cdd6', '#a3aab7', '#7c8494', '#5d6574', '#454c59', '#2e333d', '#1c2027', '#0d0f13'],
  // signal blue: selection, primary actions, a live link
  brand: ['#eff6ff', '#dbeafe', '#bfdbfe', '#93c5fd', '#60a5fa', '#3b8ef5', '#1f74e0', '#185cba', '#174b94', '#163e75', '#0f2648'],
  // STOP and faults
  stop: ['#fff6ed', '#ffecd4', '#fed3a8', '#fdb372', '#fb923c', '#f26f16', '#d9550c', '#b4400c', '#8f3411', '#742c12', '#3f1407'],
  // healthy
  ok: ['#ecfdf5', '#d1fae5', '#a7f3d0', '#6ee7b7', '#34d399', '#10b981', '#059669', '#047857', '#065f46', '#064e3b', '#022c22'],
  // low battery, degraded link
  warn: ['#fffbeb', '#fef3c7', '#fde68a', '#fcd34d', '#fbbf24', '#f59e0b', '#d97706', '#b45309', '#92400e', '#78350f', '#451a03'],
} as const

const SHADES = [50, 100, 200, 300, 400, 500, 600, 700, 800, 900, 950] as const

type Palettes = typeof palettes
type PaletteToken = { [P in keyof Palettes & string]: `${P}-${(typeof SHADES)[number]}` }[keyof Palettes & string]

// colour tokens: `stop-700`, `brand-500`, … plus the camera backdrop
export const colorTokens = {
  ...(Object.fromEntries(
    Object.entries(palettes).flatMap(([name, ramp]) => ramp.map((hex, i) => [`${name}-${SHADES[i]}`, hex]))
  ) as Record<PaletteToken, string>),
  white: '#ffffff',
  black: '#000000',
  video: '#050608',
}
