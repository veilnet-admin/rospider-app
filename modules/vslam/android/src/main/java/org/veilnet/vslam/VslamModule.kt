package org.veilnet.vslam

import expo.modules.kotlin.modules.Module
import expo.modules.kotlin.modules.ModuleDefinition

class VslamModule : Module() {
  override fun definition() = ModuleDefinition {
    Name("RospiderVslam")

    OnDestroy {
      VslamSessionManager.destroyAll()
    }

    Function("start") { cfg: Map<String, Any?> ->
      val parsed = VslamStartConfig(
        robotId = cfg["robotId"] as? String ?: "",
        robotType = cfg["robotType"] as? String ?: "rosorin-mecanum",
        wsUrl = cfg["wsUrl"] as? String ?: "",
        rgbTopic = cfg["rgbTopic"] as? String ?: "",
        depthTopic = cfg["depthTopic"] as? String ?: "",
        rgbInfoTopic = cfg["rgbInfoTopic"] as? String ?: "",
        depthInfoTopic = cfg["depthInfoTopic"] as? String ?: "",
        odomTopic = cfg["odomTopic"] as? String ?: "/odom",
        imuTopic = cfg["imuTopic"] as? String ?: "/imu",
        scanTopic = cfg["scanTopic"] as? String ?: "/scan_raw",
        minDepthM = (cfg["minDepthM"] as? Number)?.toFloat() ?: 0.15f,
        maxDepthM = (cfg["maxDepthM"] as? Number)?.toFloat() ?: 4.0f,
        camX = (cfg["camX"] as? Number)?.toFloat() ?: 0.0574f,
        camY = (cfg["camY"] as? Number)?.toFloat() ?: 0.0001f,
        camZ = (cfg["camZ"] as? Number)?.toFloat() ?: 0.1199f,
        camRoll = (cfg["camRoll"] as? Number)?.toFloat() ?: 0f,
        camPitch = (cfg["camPitch"] as? Number)?.toFloat() ?: 0f,
        camYaw = (cfg["camYaw"] as? Number)?.toFloat() ?: 0f,
        minLidarM = (cfg["minLidarM"] as? Number)?.toFloat() ?: 0.15f,
        maxLidarM = (cfg["maxLidarM"] as? Number)?.toFloat() ?: 10.0f,
        lidarX = (cfg["lidarX"] as? Number)?.toFloat() ?: 0.0115f,
        lidarY = (cfg["lidarY"] as? Number)?.toFloat() ?: 0.0001f,
        lidarZ = (cfg["lidarZ"] as? Number)?.toFloat() ?: 0.1644f,
        lidarRoll = (cfg["lidarRoll"] as? Number)?.toFloat() ?: 0f,
        lidarPitch = (cfg["lidarPitch"] as? Number)?.toFloat() ?: 0f,
        lidarYaw = (cfg["lidarYaw"] as? Number)?.toFloat() ?: 0f,
      )
      if (parsed.robotId.isNotEmpty() && parsed.wsUrl.isNotEmpty()) {
        VslamSessionManager.start(parsed)
      }
    }

    Function("pause") { robotId: String ->
      VslamSessionManager.pause(robotId)
    }

    Function("reset") { robotId: String ->
      VslamSessionManager.reset(robotId)
    }

    Function("stop") { robotId: String ->
      VslamSessionManager.stopAndRemove(robotId)
    }

    Function("getStats") { robotId: String ->
      val session = VslamSessionManager.get(robotId)
      val s = session?.getStats() ?: FloatArray(11)
      val statusStr = when (s[0].toInt()) {
        1 -> "tracking"
        2 -> "odom"
        3 -> "paused"
        else -> "idle"
      }
      mapOf(
        "status" to statusStr,
        "fps" to s[1].toDouble(),
        "voxelCount" to s[2].toInt(),
        "keyframeCount" to s[3].toInt(),
        "loopCount" to s[4].toInt(),
        "visualInliers" to s[5].toInt(),
        "icpInliers" to s[6].toInt(),
        "x" to s[7].toDouble(),
        "y" to s[8].toDouble(),
        "z" to s[9].toDouble(),
        "yaw" to s[10].toDouble(),
      )
    }

    AsyncFunction("listMaps") {
      val ctx = appContext.reactContext ?: return@AsyncFunction emptyList<Map<String, Any>>()
      VslamSessionManager.listMaps(ctx).map { it.toMap() }
    }

    AsyncFunction("saveMap") { robotId: String, name: String, robotType: String ->
      val ctx = appContext.reactContext ?: throw IllegalStateException("No context")
      VslamSessionManager.saveMap(ctx, robotId, name, robotType).toMap()
    }

    AsyncFunction("loadMap") { robotId: String, mapId: String ->
      val ctx = appContext.reactContext ?: return@AsyncFunction false
      VslamSessionManager.loadMap(ctx, robotId, mapId)
    }

    AsyncFunction("deleteMap") { mapId: String ->
      val ctx = appContext.reactContext ?: return@AsyncFunction
      VslamSessionManager.deleteMap(ctx, mapId)
    }

    AsyncFunction("exportPly") { robotId: String, mapId: String?, baseName: String ->
      val ctx = appContext.reactContext ?: throw IllegalStateException("No context")
      VslamSessionManager.exportPly(ctx, robotId, mapId, baseName)
    }

    View(VslamMapView::class) {
      Events("onFollowChange")

      Prop("robotId") { view: VslamMapView, id: String ->
        view.setRobotId(id)
      }

      Prop("follow") { view: VslamMapView, follow: Boolean ->
        view.setFollow(follow)
      }

      Prop("showLidar") { view: VslamMapView, show: Boolean? ->
        view.setShowLidar(show ?: true)
      }
    }
  }
}
