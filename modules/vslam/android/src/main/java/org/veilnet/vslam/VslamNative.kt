package org.veilnet.vslam

object VslamNative {
  init {
    System.loadLibrary("vslam_native")
  }

  @JvmStatic external fun nativeCreate(): Long
  @JvmStatic external fun nativeDestroy(handle: Long)

  @JvmStatic external fun nativeConfigure(
    handle: Long,
    rgbTopic: String,
    depthTopic: String,
    rgbInfoTopic: String,
    depthInfoTopic: String,
    odomTopic: String,
    imuTopic: String,
    scanTopic: String,
    minDepthM: Float,
    maxDepthM: Float,
    camX: Float,
    camY: Float,
    camZ: Float,
    camRoll: Float,
    camPitch: Float,
    camYaw: Float,
    minLidarM: Float,
    maxLidarM: Float,
    lidarX: Float,
    lidarY: Float,
    lidarZ: Float,
    lidarRoll: Float,
    lidarPitch: Float,
    lidarYaw: Float,
  )

  @JvmStatic external fun nativeStart(handle: Long)
  @JvmStatic external fun nativePause(handle: Long)
  @JvmStatic external fun nativeReset(handle: Long)
  @JvmStatic external fun nativeIngestCbor(handle: Long, data: ByteArray, length: Int)
  @JvmStatic external fun nativeIngestJson(handle: Long, json: String)
  @JvmStatic external fun nativeGetStats(handle: Long): FloatArray?
  @JvmStatic external fun nativeGetRenderSnapshot(handle: Long, lastVersion: Long, lastStaticVersion: Long): ByteArray?
  @JvmStatic external fun nativeSaveMap(handle: Long, path: String): Boolean
  @JvmStatic external fun nativeLoadMap(handle: Long, path: String): Boolean
  @JvmStatic external fun nativeExportPly(handle: Long, path: String): Boolean
}
