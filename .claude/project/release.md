# Release

| Build | How |
|---|---|
| Release APK | `pnpm build:apk` (signed by `plugins/withReleaseSigning.js` with `credentials/rospider-release.keystore`), then `pnpm install:apk` over adb |

There is no store release, no OTA update and no CI build. A build is made only when the owner asks.
