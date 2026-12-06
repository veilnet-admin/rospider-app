package org.veilnet.vslam

import android.content.ContentValues
import android.content.Context
import android.os.Build
import android.os.Environment
import android.provider.MediaStore
import android.util.Log
import okhttp3.OkHttpClient
import okhttp3.Request
import okhttp3.Response
import okhttp3.WebSocket
import okhttp3.WebSocketListener
import okio.ByteString
import org.json.JSONArray
import org.json.JSONObject
import java.io.File
import java.util.UUID
import java.util.concurrent.ConcurrentHashMap
import java.util.concurrent.Executors
import java.util.concurrent.RejectedExecutionException
import java.util.concurrent.ScheduledExecutorService
import java.util.concurrent.ScheduledFuture
import java.util.concurrent.TimeUnit
import java.util.concurrent.atomic.AtomicBoolean
import java.util.concurrent.atomic.AtomicInteger
import java.util.concurrent.locks.ReentrantReadWriteLock
import kotlin.concurrent.read
import kotlin.concurrent.write

data class VslamStartConfig(
  val robotId: String,
  val robotType: String,
  val wsUrl: String,
  val rgbTopic: String,
  val depthTopic: String,
  val rgbInfoTopic: String,
  val depthInfoTopic: String,
  val odomTopic: String,
  val imuTopic: String,
  val scanTopic: String,
  val minDepthM: Float,
  val maxDepthM: Float,
  val camX: Float,
  val camY: Float,
  val camZ: Float,
  val camRoll: Float,
  val camPitch: Float,
  val camYaw: Float,
  val minLidarM: Float,
  val maxLidarM: Float,
  val lidarX: Float,
  val lidarY: Float,
  val lidarZ: Float,
  val lidarRoll: Float,
  val lidarPitch: Float,
  val lidarYaw: Float,
)

data class SavedMapMeta(
  val id: String,
  val name: String,
  val robotType: String,
  val voxelCount: Int,
  val keyframeCount: Int,
  val loopCount: Int,
  val savedAt: Long,
) {
  fun toMap(): Map<String, Any> = mapOf(
    "id" to id,
    "name" to name,
    "robotType" to robotType,
    "voxelCount" to voxelCount,
    "keyframeCount" to keyframeCount,
    "loopCount" to loopCount,
    "savedAt" to savedAt.toDouble(),
  )
}

class VslamRobotSession(val robotId: String) {
  private val handleLock = ReentrantReadWriteLock()
  private var handle: Long = VslamNative.nativeCreate()

  private val worker = Executors.newSingleThreadExecutor { r ->
    Thread(r, "vslam-$robotId").apply { isDaemon = true }
  }
  private val scheduler: ScheduledExecutorService = Executors.newSingleThreadScheduledExecutor { r ->
    Thread(r, "vslam-reconn-$robotId").apply { isDaemon = true }
  }
  private val pendingCbor = AtomicInteger(0)
  private val pendingSmallCbor = AtomicInteger(0)
  private val pendingJson = AtomicInteger(0)
  private val active = AtomicBoolean(false)
  private val destroyed = AtomicBoolean(false)
  private val stateLock = Any()

  private var ws: WebSocket? = null
  private var reconnectFuture: ScheduledFuture<*>? = null
  private var reconnectDelayMs = 1500L
  private var config: VslamStartConfig? = null

  private inline fun <T> withNativeHandle(defaultValue: T, block: (Long) -> T): T {
    return handleLock.read {
      val h = handle
      if (h == 0L || destroyed.get()) defaultValue else block(h)
    }
  }

  fun start(cfg: VslamStartConfig, client: OkHttpClient) {
    synchronized(stateLock) {
      if (destroyed.get()) return
      val prev = config
      val configChanged = prev != cfg
      val socketChanged = prev == null || prev.wsUrl != cfg.wsUrl ||
        prev.rgbTopic != cfg.rgbTopic || prev.depthTopic != cfg.depthTopic ||
        prev.rgbInfoTopic != cfg.rgbInfoTopic || prev.depthInfoTopic != cfg.depthInfoTopic ||
        prev.odomTopic != cfg.odomTopic || prev.imuTopic != cfg.imuTopic ||
        prev.scanTopic != cfg.scanTopic

      config = cfg
      if (configChanged) {
        withNativeHandle(Unit) { h ->
          VslamNative.nativeConfigure(
            h,
            cfg.rgbTopic, cfg.depthTopic,
            cfg.rgbInfoTopic, cfg.depthInfoTopic,
            cfg.odomTopic, cfg.imuTopic, cfg.scanTopic,
            cfg.minDepthM, cfg.maxDepthM,
            cfg.camX, cfg.camY, cfg.camZ,
            cfg.camRoll, cfg.camPitch, cfg.camYaw,
            cfg.minLidarM, cfg.maxLidarM,
            cfg.lidarX, cfg.lidarY, cfg.lidarZ,
            cfg.lidarRoll, cfg.lidarPitch, cfg.lidarYaw,
          )
        }
      }
      withNativeHandle(Unit) { h -> VslamNative.nativeStart(h) }
      active.set(true)
      cancelReconnectLocked()
      reconnectDelayMs = 1500L

      if (socketChanged && ws != null) {
        ws?.cancel()
        ws = null
      }
      if (ws == null) {
        openSocketLocked(cfg, client)
      }
    }
  }

  fun pause() {
    synchronized(stateLock) {
      active.set(false)
      cancelReconnectLocked()
      withNativeHandle(Unit) { h -> VslamNative.nativePause(h) }
      ws?.close(1000, "paused")
      ws = null
    }
  }

  fun reset() {
    synchronized(stateLock) {
      withNativeHandle(Unit) { h -> VslamNative.nativeReset(h) }
    }
  }

  // Must be called off the JS thread; waits for worker drain and takes exclusive handle write lock before freeing C++.
  fun destroyBlocking() {
    if (!destroyed.compareAndSet(false, true)) return
    synchronized(stateLock) {
      active.set(false)
      cancelReconnectLocked()
      ws?.cancel()
      ws = null
    }
    scheduler.shutdownNow()
    worker.shutdown()
    try {
      worker.awaitTermination(5, TimeUnit.SECONDS)
    } catch (_: InterruptedException) {
    }
    handleLock.write {
      val h = handle
      handle = 0L
      if (h != 0L) VslamNative.nativeDestroy(h)
    }
  }

  fun getStats(): FloatArray = withNativeHandle(FloatArray(11)) { h -> VslamNative.nativeGetStats(h) ?: FloatArray(11) }

  fun getRenderSnapshot(lastVersion: Long, lastStaticVersion: Long): ByteArray? =
    withNativeHandle(null) { h -> VslamNative.nativeGetRenderSnapshot(h, lastVersion, lastStaticVersion) }

  fun saveMap(path: String): Boolean =
    withNativeHandle(false) { h -> VslamNative.nativeSaveMap(h, path) }

  fun loadMap(path: String): Boolean =
    withNativeHandle(false) { h -> VslamNative.nativeLoadMap(h, path) }

  fun exportPly(path: String): Boolean =
    withNativeHandle(false) { h -> VslamNative.nativeExportPly(h, path) }

  private fun cancelReconnectLocked() {
    reconnectFuture?.cancel(false)
    reconnectFuture = null
  }

  private fun openSocketLocked(cfg: VslamStartConfig, client: OkHttpClient) {
    val request = Request.Builder().url(cfg.wsUrl).build()
    val created = client.newWebSocket(request, object : WebSocketListener() {
      override fun onOpen(webSocket: WebSocket, response: Response) {
        synchronized(stateLock) {
          if (ws !== webSocket || !active.get() || destroyed.get()) {
            webSocket.cancel()
            return
          }
          reconnectDelayMs = 1500L
        }
        fun sub(id: String, topic: String, type: String, throttleMs: Int, cbor: Boolean) {
          if (topic.isBlank()) return
          val obj = JSONObject().apply {
            put("op", "subscribe")
            put("id", id)
            put("topic", topic)
            put("type", type)
            put("throttle_rate", throttleMs)
            put("queue_length", 1)
            if (cbor) put("compression", "cbor")
          }
          webSocket.send(obj.toString())
        }
        sub("vslam_rgb", cfg.rgbTopic, "sensor_msgs/msg/Image", 100, true)
        sub("vslam_depth", cfg.depthTopic, "sensor_msgs/msg/Image", 100, true)
        sub("vslam_dinfo", cfg.depthInfoTopic, "sensor_msgs/msg/CameraInfo", 2000, false)
        sub("vslam_rinfo", cfg.rgbInfoTopic, "sensor_msgs/msg/CameraInfo", 2000, false)
        sub("vslam_odom", cfg.odomTopic, "nav_msgs/msg/Odometry", 50, false)
        sub("vslam_imu", cfg.imuTopic, "sensor_msgs/msg/Imu", 50, false)
        sub("vslam_scan", cfg.scanTopic, "sensor_msgs/msg/LaserScan", 100, true)
      }

      override fun onMessage(webSocket: WebSocket, bytes: ByteString) {
        if (!active.get() || destroyed.get()) return
        synchronized(stateLock) { if (ws !== webSocket) return }
        // Give small CBOR packets (e.g. 2-4 KB LaserScan) their own budget so RGB/Depth bursts never starve LiDAR
        val isSmall = bytes.size <= 16_384
        val counter = if (isSmall) pendingSmallCbor else pendingCbor
        val limit = if (isSmall) 16 else 4
        if (counter.incrementAndGet() > limit) {
          counter.decrementAndGet()
          return
        }
        val raw = bytes.toByteArray()
        try {
          worker.execute {
            try {
              if (!active.get() || destroyed.get()) return@execute
              withNativeHandle(Unit) { h -> VslamNative.nativeIngestCbor(h, raw, raw.size) }
            } finally {
              counter.decrementAndGet()
            }
          }
        } catch (_: RejectedExecutionException) {
          counter.decrementAndGet()
        }
      }

      override fun onMessage(webSocket: WebSocket, text: String) {
        if (!active.get() || destroyed.get()) return
        synchronized(stateLock) { if (ws !== webSocket) return }
        if (pendingJson.incrementAndGet() > 32) {
          pendingJson.decrementAndGet()
          return
        }
        try {
          worker.execute {
            try {
              if (!active.get() || destroyed.get()) return@execute
              withNativeHandle(Unit) { h -> VslamNative.nativeIngestJson(h, text) }
            } finally {
              pendingJson.decrementAndGet()
            }
          }
        } catch (_: RejectedExecutionException) {
          pendingJson.decrementAndGet()
        }
      }

      override fun onFailure(webSocket: WebSocket, t: Throwable, response: Response?) {
        Log.w("VslamSession", "WS failure for $robotId: ${t.message}")
        scheduleReconnect(webSocket, client)
      }

      override fun onClosed(webSocket: WebSocket, code: Int, reason: String) {
        scheduleReconnect(webSocket, client)
      }
    })
    ws = created
  }

  private fun scheduleReconnect(failedSocket: WebSocket, client: OkHttpClient) {
    synchronized(stateLock) {
      if (ws !== failedSocket) return
      ws = null
      if (!active.get() || destroyed.get()) return
      val cfg = config ?: return
      cancelReconnectLocked()
      val delay = reconnectDelayMs
      reconnectDelayMs = (reconnectDelayMs * 2).coerceAtMost(8000L)
      try {
        reconnectFuture = scheduler.schedule({
          synchronized(stateLock) {
            if (active.get() && !destroyed.get() && ws == null) {
              openSocketLocked(cfg, client)
            }
          }
        }, delay, TimeUnit.MILLISECONDS)
      } catch (_: RejectedExecutionException) {
      }
    }
  }
}

object VslamSessionManager {
  private val client: OkHttpClient = OkHttpClient.Builder()
    .connectTimeout(4, TimeUnit.SECONDS)
    .readTimeout(0, TimeUnit.MILLISECONDS)
    .pingInterval(15, TimeUnit.SECONDS)
    .build()

  private val cleanupExecutor = Executors.newSingleThreadExecutor { r ->
    Thread(r, "vslam-cleanup").apply { isDaemon = true }
  }

  private val sessions = ConcurrentHashMap<String, VslamRobotSession>()

  fun getOrCreate(robotId: String): VslamRobotSession =
    sessions.computeIfAbsent(robotId) { VslamRobotSession(it) }

  fun get(robotId: String): VslamRobotSession? = sessions[robotId]

  fun start(cfg: VslamStartConfig) {
    getOrCreate(cfg.robotId).start(cfg, client)
  }

  fun pause(robotId: String) {
    sessions[robotId]?.pause()
  }

  fun reset(robotId: String) {
    sessions[robotId]?.reset()
  }

  fun stopAndRemove(robotId: String) {
    val removed = sessions.remove(robotId) ?: return
    cleanupExecutor.execute { removed.destroyBlocking() }
  }

  fun destroyAll() {
    val all = sessions.keys.toList()
    for (id in all) stopAndRemove(id)
  }

  private fun mapsDir(context: Context): File =
    File(context.filesDir, "vslam_maps").apply { mkdirs() }

  private fun indexFile(context: Context): File = File(mapsDir(context), "index.json")

  @Synchronized
  private fun readIndexStrict(context: Context): List<SavedMapMeta> {
    val f = indexFile(context)
    if (!f.exists()) return emptyList()
    val arr = JSONArray(f.readText())
    return List(arr.length()) { i ->
      val o = arr.getJSONObject(i)
      SavedMapMeta(
        id = o.getString("id"),
        name = o.getString("name"),
        robotType = o.optString("robotType", "rosorin-mecanum"),
        voxelCount = o.optInt("voxelCount", 0),
        keyframeCount = o.optInt("keyframeCount", 0),
        loopCount = o.optInt("loopCount", 0),
        savedAt = o.optLong("savedAt", 0L),
      )
    }
  }

  @Synchronized
  fun listMaps(context: Context): List<SavedMapMeta> {
    return try {
      readIndexStrict(context)
    } catch (e: Exception) {
      Log.w("VslamSession", "Failed to read map index: ${e.message}")
      emptyList()
    }
  }

  @Synchronized
  private fun writeIndexAtomic(context: Context, list: List<SavedMapMeta>) {
    val arr = JSONArray()
    for (m in list) {
      arr.put(JSONObject().apply {
        put("id", m.id)
        put("name", m.name)
        put("robotType", m.robotType)
        put("voxelCount", m.voxelCount)
        put("keyframeCount", m.keyframeCount)
        put("loopCount", m.loopCount)
        put("savedAt", m.savedAt)
      })
    }
    val dir = mapsDir(context)
    val tmp = File(dir, "index.json.tmp")
    val target = indexFile(context)
    tmp.writeText(arr.toString())
    if (!tmp.renameTo(target)) {
      tmp.copyTo(target, overwrite = true)
      tmp.delete()
    }
  }

  @Synchronized
  fun saveMap(context: Context, robotId: String, name: String, robotType: String): SavedMapMeta {
    val session = get(robotId) ?: throw IllegalStateException("No active VSLAM session for $robotId")
    val existing = readIndexStrict(context)
    val id = UUID.randomUUID().toString()
    val file = File(mapsDir(context), "$id.rsvm")
    if (!session.saveMap(file.absolutePath)) {
      file.delete()
      throw IllegalStateException("Failed to write VSLAM map file")
    }
    val stats = session.getStats()
    val meta = SavedMapMeta(
      id = id,
      name = name.ifBlank { "Untitled Map" },
      robotType = robotType,
      voxelCount = stats[2].toInt(),
      keyframeCount = stats[3].toInt(),
      loopCount = stats[4].toInt(),
      savedAt = System.currentTimeMillis(),
    )
    writeIndexAtomic(context, listOf(meta) + existing)
    return meta
  }

  @Synchronized
  fun loadMap(context: Context, robotId: String, mapId: String): Boolean {
    val file = File(mapsDir(context), "$mapId.rsvm")
    if (!file.exists()) return false
    val session = getOrCreate(robotId)
    session.pause()
    return session.loadMap(file.absolutePath)
  }

  @Synchronized
  fun deleteMap(context: Context, mapId: String) {
    File(mapsDir(context), "$mapId.rsvm").delete()
    val remaining = readIndexStrict(context).filterNot { it.id == mapId }
    writeIndexAtomic(context, remaining)
  }

  fun exportPly(context: Context, robotId: String, mapId: String?, baseName: String): String {
    val safeName = baseName.trim().lowercase()
      .replace(Regex("[^a-z0-9_-]+"), "_")
      .trim('_')
      .ifEmpty { "vslam_map" }
    val filename = "${safeName}_${System.currentTimeMillis() / 1000}.ply"
    val tempFile = File(context.cacheDir, filename)

    try {
      val ok = if (mapId != null) {
        val src = File(mapsDir(context), "$mapId.rsvm")
        if (!src.exists()) throw IllegalStateException("Saved map not found")
        val tmpHandle = VslamNative.nativeCreate()
        if (tmpHandle == 0L) throw IllegalStateException("Failed to allocate native engine")
        try {
          VslamNative.nativeLoadMap(tmpHandle, src.absolutePath) &&
            VslamNative.nativeExportPly(tmpHandle, tempFile.absolutePath)
        } finally {
          VslamNative.nativeDestroy(tmpHandle)
        }
      } else {
        val session = get(robotId) ?: throw IllegalStateException("No active VSLAM session")
        session.exportPly(tempFile.absolutePath)
      }

      if (!ok || !tempFile.exists() || tempFile.length() == 0L) {
        throw IllegalStateException("Failed to export PLY file")
      }

      if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.Q) {
        val resolver = context.contentResolver
        val values = ContentValues().apply {
          put(MediaStore.Downloads.DISPLAY_NAME, filename)
          put(MediaStore.Downloads.MIME_TYPE, "application/octet-stream")
          put(MediaStore.Downloads.RELATIVE_PATH, "${Environment.DIRECTORY_DOWNLOADS}/ROSpider")
          put(MediaStore.Downloads.IS_PENDING, 1)
        }
        val uri = resolver.insert(MediaStore.Downloads.EXTERNAL_CONTENT_URI, values)
          ?: throw IllegalStateException("Could not create Downloads entry for PLY export")
        try {
          val out = resolver.openOutputStream(uri)
            ?: throw IllegalStateException("Could not open Downloads output stream")
          out.use { os ->
            tempFile.inputStream().use { inp -> inp.copyTo(os) }
            os.flush()
          }
          val done = ContentValues().apply { put(MediaStore.Downloads.IS_PENDING, 0) }
          resolver.update(uri, done, null, null)
          return "Downloads/ROSpider/$filename"
        } catch (e: Exception) {
          resolver.delete(uri, null, null)
          throw e
        }
      }

      val exportsDir = File(context.getExternalFilesDir(Environment.DIRECTORY_DOWNLOADS) ?: context.filesDir, "ROSpider")
      exportsDir.mkdirs()
      val dest = File(exportsDir, filename)
      tempFile.copyTo(dest, overwrite = true)
      return dest.absolutePath
    } finally {
      tempFile.delete()
    }
  }
}
