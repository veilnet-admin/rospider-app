// Source of themes.ts. Regenerate after changing a palette:
//   pnpm exec tamagui generate-themes ./themes.input.ts ./themes.ts
import { createPaletteThemes } from '@tamagui/themes/builder'

import { palettes } from './src/theme/palettes'

export const { themes } = createPaletteThemes(palettes)
export default themes
