# ROSpider fleet controller: reference

## Layout

- `src/app/`: expo-router routes only (screens and `_layout.tsx` navigators).
- `src/ros/`: rosbridge client, robot profiles, the fleet and per-robot sessions.
- `src/motion/`: pure input shaping and arm-target logic.
- `src/hooks/`, `src/components/`: hooks and UI building blocks.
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
`npx expo-doctor`. All `@tamagui/*` packages stay on one version.

## Areas

| Area | Code | Tests |
|---|---|---|
| Connection | `src/ros/rosbridge.ts`, fleet and session providers | `src/ros/__tests__/` |
| Profiles | `src/ros/profiles/` | `src/ros/__tests__/` |
| Motion | `src/motion/`, `src/hooks/useArm.ts` | `src/motion/__tests__/` |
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
