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
import java.util.concurrent.ScheduledExecutorService
import java.util.concurrent.TimeUnit
import java.util.concurrent.atomic.AtomicBoolean
import java.util.concurrent.atomic.AtomicInteger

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
  val minDepthM: Float,
  val maxDepthM: Float,
  val camX: Float,
  val camY: Float,
  val camZ: Float,
  val camRoll: Float,
  val camPitch: Float,
  val camYaw: Float,
)

data class SavedMapMeta(
  val id: String,
  val name: String,
  val robotType: String,
  val voxelCount: Int,
  val keyframeCount: Int,
  val loopCount: Int,
  val savedAt: Long,
)

class VslamRobotSession(val robotId: String) {
  @Volatile var handle: Long = VslamNative.nativeCreate()
    private set

  private val worker = Executors.newSingleThreadExecutor { r ->
    Thread(r, "vslam-$robotId").apply { isDaemon = true }
  }
  private val scheduler: ScheduledExecutorService = Executors.newSingleThreadScheduledExecutor { r ->
    Thread(r, "vslam-reconn-$robotId").apply { isDaemon = true }
  }
  private val pendingCbor = AtomicInteger(0)
  private val active = AtomicBoolean(false)
  private val destroyed = AtomicBoolean(false)
  private val lock = Any()

  private var ws: WebSocket? = null
  private var config: VslamStartConfig? = null

  fun start(cfg: VslamStartConfig, client: OkHttpClient) {
    if (destroyed.get()) return
    synchronized(lock) {
      val needsReconfigure = config == null ||
        config?.wsUrl != cfg.wsUrl ||
        config?.rgbTopic != cfg.rgbTopic ||
        config?.depthTopic != cfg.depthTopic
      config = cfg
      if (needsReconfigure) {
        VslamNative.nativeConfigure(
          handle,
          cfg.rgbTopic, cfg.depthTopic,
          cfg.rgbInfoTopic, cfg.depthInfoTopic,
          cfg.odomTopic, cfg.imuTopic,
          cfg.minDepthM, cfg.maxDepthM,
          cfg.camX, cfg.camY, cfg.camZ,
          cfg.camRoll, cfg.camPitch, cfg.camYaw,
        )
      }
      VslamNative.nativeStart(handle)
      active.set(true)
      if (ws == null) {
        openSocketLocked(cfg, client)
      }
    }
  }

  fun pause() {
    synchronized(lock) {
      active.set(false)
      if (!destroyed.get()) {
        VslamNative.nativePause(handle)
      }
      ws?.close(1000, "paused")
      ws = null
    }
  }

  fun reset() {
    synchronized(lock) {
      if (!destroyed.get()) {
        VslamNative.nativeReset(handle)
      }
    }
  }

  fun destroy() {
    if (!destroyed.compareAndSet(false, true)) return
    synchronized(lock) {
      active.set(false)
      ws?.close(1000, "destroyed")
      ws = null
    }
    scheduler.shutdownNow()
    worker.shutdown()
    try {
      worker.awaitTermination(500, TimeUnit.MILLISECONDS)
    } catch (_: InterruptedException) {
    }
    synchronized(lock) {
      val h = handle
      handle = 0L
      if (h != 0L) VslamNative.nativeDestroy(h)
    }
  }

  fun getStats(): FloatArray {
    val h = handle
    if (h == 0L || destroyed.get()) return FloatArray(12)
    return VslamNative.nativeGetStats(h)
  }

  fun getRenderSnapshot(lastVersion: Long): ByteArray? {
    val h = handle
    if (h == 0L || destroyed.get()) return null
    return VslamNative.nativeGetRenderSnapshot(h, lastVersion)
  }

  fun saveMap(path: String): Boolean {
    val h = handle
    if (h == 0L || destroyed.get()) return false
    return VslamNative.nativeSaveMap(h, path)
  }

  fun loadMap(path: String): Boolean {
    val h = handle
    if (h == 0L || destroyed.get()) return false
    return VslamNative.nativeLoadMap(h, path)
  }

  fun exportPly(path: String): Boolean {
    val h = handle
    if (h == 0L || destroyed.get()) return false
    return VslamNative.nativeExportPly(h, path)
  }

  private fun openSocketLocked(cfg: VslamStartConfig, client: OkHttpClient) {
    val request = Request.Builder().url(cfg.wsUrl).build()
    ws = client.newWebSocket(request, object : WebSocketListener() {
      override fun onOpen(webSocket: WebSocket, response: Response) {
        // Subscribe RGB + Depth over binary CBOR (no base64/JSON bloat), odom/imu/camera_info over JSON
        fun sub(id: String, topic: String, type: String, throttleMs: Int, cbor: Boolean) {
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
        sub("vslam_odom", cfg.odomTopic, "nav_msgs/msg/Odometry", 50, false)
        sub("vslam_imu", cfg.imuTopic, "sensor_msgs/msg/Imu", 50, false)
      }

      override fun onMessage(webSocket: WebSocket, bytes: ByteString) {
        if (!active.get() || destroyed.get()) return
        // Drop if worker is backed up > 3 binary frames to preserve real-time latency
        if (pendingCbor.incrementAndGet() > 3) {
          pendingCbor.decrementAndGet()
          return
        }
        val raw = bytes.toByteArray()
        worker.execute {
          try {
            val h = handle
            if (h != 0L && !destroyed.get()) {
              VslamNative.nativeIngestCbor(h, raw, raw.size)
            }
          } finally {
            pendingCbor.decrementAndGet()
          }
        }
      }

      override fun onMessage(webSocket: WebSocket, text: String) {
        if (!active.get() || destroyed.get()) return
        worker.execute {
          val h = handle
          if (h != 0L && !destroyed.get()) {
            VslamNative.nativeIngestJson(h, text)
          }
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
  }

  private fun scheduleReconnect(failedSocket: WebSocket, client: OkHttpClient) {
    synchronized(lock) {
      if (ws === failedSocket) ws = null
      if (!active.get() || destroyed.get()) return
      val cfg = config ?: return
      scheduler.schedule({
        synchronized(lock) {
          if (active.get() && !destroyed.get() && ws == null) {
            openSocketLocked(cfg, client)
          }
        }
      }, 1500, TimeUnit.MILLISECONDS)
    }
  }
}

object VslamSessionManager {
  private val client: OkHttpClient = OkHttpClient.Builder()
    .connectTimeout(4, TimeUnit.SECONDS)
    .readTimeout(0, TimeUnit.MILLISECONDS)
    .pingInterval(15, TimeUnit.SECONDS)
    .build()

  private val sessions = ConcurrentHashMap<String, VslamRobotSession>()

  fun getOrCreate(robotId: String): VslamRobotSession {
    return sessions.computeIfAbsent(robotId) { VslamRobotSession(it) }
  }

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
    sessions.remove(robotId)?.destroy()
  }

  fun pauseAll() {
    for (s in sessions.values) s.pause()
  }

  private fun mapsDir(context: Context): File {
    return File(context.filesDir, "vslam_maps").apply { mkdirs() }
  }

  private fun indexFile(context: Context): File = File(mapsDir(context), "index.json")

  @Synchronized
  fun listMaps(context: Context): List<SavedMapMeta> {
    val f = indexFile(context)
    if (!f.exists()) return emptyList()
    return try {
      val arr = JSONArray(f.readText())
      List(arr.length()) { i ->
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
    } catch (_: Exception) {
      emptyList()
    }
  }

  @Synchronized
  private fun writeIndex(context: Context, list: List<SavedMapMeta>) {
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
    indexFile(context).writeText(arr.toString())
  }

  @Synchronized
  fun saveMap(context: Context, robotId: String, name: String, robotType: String): SavedMapMeta {
    val session = get(robotId) ?: throw IllegalStateException("No active VSLAM session for $robotId")
    val stats = session.getStats()
    val id = UUID.randomUUID().toString()
    val file = File(mapsDir(context), "$id.rsvm")
    if (!session.saveMap(file.absolutePath)) {
      throw IllegalStateException("Failed to write VSLAM map file")
    }
    val meta = SavedMapMeta(
      id = id,
      name = name.ifBlank { "Untitled Map" },
      robotType = robotType,
      voxelCount = stats[2].toInt(),
      keyframeCount = stats[3].toInt(),
      loopCount = stats[4].toInt(),
      savedAt = System.currentTimeMillis(),
    )
    val next = listOf(meta) + listMaps(context)
    writeIndex(context, next)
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
    val remaining = listMaps(context).filterNot { it.id == mapId }
    writeIndex(context, remaining)
  }

  fun exportPly(context: Context, robotId: String, mapId: String?, baseName: String): String {
    val safeName = baseName.trim().lowercase()
      .replace(Regex("[^a-z0-9_-]+"), "_")
      .trim('_')
      .ifEmpty { "vslam_map" }
    val filename = "${safeName}_${System.currentTimeMillis() / 1000}.ply"
    val tempFile = File(context.cacheDir, filename)

    val ok = if (mapId != null) {
      val src = File(mapsDir(context), "$mapId.rsvm")
      if (!src.exists()) throw IllegalStateException("Saved map not found")
      val tmpHandle = VslamNative.nativeCreate()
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

    if (!ok || !tempFile.exists()) {
      tempFile.delete()
      throw IllegalStateException("Failed to export PLY file")
    }

    // Copy to public Downloads/ROSpider/ on Android 10+ via MediaStore (no permissions required)
    if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.Q) {
      val values = ContentValues().apply {
        put(MediaStore.Downloads.DISPLAY_NAME, filename)
        put(MediaStore.Downloads.MIME_TYPE, "application/octet-stream")
        put(MediaStore.Downloads.RELATIVE_PATH, "${Environment.DIRECTORY_DOWNLOADS}/ROSpider")
      }
      val resolver = context.contentResolver
      val uri = resolver.insert(MediaStore.Downloads.EXTERNAL_CONTENT_URI, values)
      if (uri != null) {
        resolver.openOutputStream(uri)?.use { out ->
          tempFile.inputStream().use { inp -> inp.copyTo(out) }
        }
        tempFile.delete()
        return "Downloads/ROSpider/$filename"
      }
    }
    return tempFile.absolutePath
  }
}
