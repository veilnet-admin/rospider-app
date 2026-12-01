import { useTheme, useThemeName } from 'tamagui'

import { colorTokens } from '@/theme/palettes'

// resolved colors for things that need raw values, like SVG or a text style
export function usePalette() {
  const theme = useTheme()
  // the theme around the caller, so a dark card in a light app gets dark-theme inks
  const dark = useThemeName().startsWith('dark')
  const val = (key: string, fallback: string) => String(theme[key]?.val ?? fallback)
  return {
    accent: val('accent-background', colorTokens['brand-600']),
    ink: val('color', colorTokens['surface-50']),
    surface: val('background', colorTokens['surface-950']),
    // quiet icons and captions, readable on either theme
    muted: dark ? colorTokens['surface-400'] : colorTokens['surface-600'],
    // STOP and faults as ink on the page
    stop: dark ? colorTokens['stop-400'] : colorTokens['stop-700'],
    // low battery as ink on the page
    warnInk: dark ? colorTokens['warn-400'] : colorTokens['warn-700'],
  }
}
