# ROSpider fleet controller: reference

## Layout

- `src/app/`: expo-router routes only (screens and `_layout.tsx` navigators).
- `src/ros/`: rosbridge client (`rosbridge.ts`), robot profiles (`profiles.ts`), commands
  (`commands.ts`), one robot's session (`session.ts`), the fleet (`fleet.ts`, `fleetStore.ts`,
  `fleetStorage.ts`), the React glue (`FleetProvider.tsx`), the add checks (`probe.ts`) and
  readings (`telemetry.ts`).
- `src/motion/`: pure input shaping (`shaping.ts`), the arm target (`armTarget.ts`) and the arm
  loop (`armDriver.ts`).
- `src/components/fleet/`, `src/components/drive/`: the fleet cards and the Drive overlays;
  `src/hooks/`, `src/components/`: shared hooks and UI building blocks.
- `src/theme/palettes.ts`, `themes.input.ts`: the colour source for `themes.ts`.
- `themes.ts`, `tamagui.config.ts`: Tamagui theme (exported from tamagui.dev/theme) and config.
- `plugins/withReleaseSigning.js`, `credentials/`: release signing.
- `android/` is generated (Continuous Native Generation): never edited by hand.

## Commands

| Slot | Command |
|---|---|
| check | `pnpm exec tsc --noEmit && pnpm expo lint` |
| vulncheck | `pnpm audit --prod` |
| area tests | `pnpm test -- <path>` |
| full suite | `pnpm test` |
| end-to-end | none automated: on-device run against the robots (below) |
| red | run the new test before its code: `pnpm test -- <file>`; a red run is a failing assertion, not a compile error |
| docs | none |
| actionlint | none (no workflows) |
| baseline | arm step response on the spider (below) |

Dependencies: `npx expo install <pkg>` (SDK-compatible versions), `npx expo install --fix`,
`npx expo-doctor`. All `@tamagui/*` packages stay on one version. ESLint stays on 9 until
eslint-plugin-react loads under 10. After changing a palette, regenerate the theme:
`pnpm exec tamagui generate-themes ./themes.input.ts ./themes.ts`.

On-device iteration: `cd android && ./gradlew installDebug -PreactNativeArchitectures=arm64-v8a`,
`adb reverse tcp:8081 tcp:8081`, then `npx expo start`. The debug and release builds are signed
differently: switching uninstalls the other and clears its saved robots.

## Areas

| Area | Code | Tests |
|---|---|---|
| Connection | `src/ros/` but `profiles.ts` | `src/ros/__tests__/` |
| Profiles | `src/ros/profiles.ts` | `src/ros/__tests__/profiles.test.ts` |
| Motion | `src/motion/`, `src/hooks/useArmControl.ts`, `src/app/robot/[id]/drive.tsx` | `src/motion/__tests__/` |
| Screens | `src/app/`, `src/components/` | typecheck, on-device run |

## Baseline

Arm step response on the spider: hold a fixed pad input for 2 s, record `servo_states` at full
rate, report lag to first motion, overshoot past the commanded target, and settle time. A move of
more than 20% is dramatic.

## On-device run

Add both robots, check both cameras on the dashboard, drive each, STOP ALL, drop the Wi-Fi to see
offline and recovery, and exercise the spider's arm.

## CI/CD

None. Every check runs locally.
