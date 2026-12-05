package org.veilnet.vslam

import expo.modules.kotlin.modules.Module
import expo.modules.kotlin.modules.ModuleDefinition

class VslamModule : Module() {
  override fun definition() = ModuleDefinition {
    Name("RospiderVslam")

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
        minDepthM = (cfg["minDepthM"] as? Number)?.toFloat() ?: 0.15f,
        maxDepthM = (cfg["maxDepthM"] as? Number)?.toFloat() ?: 4.0f,
        camX = (cfg["camX"] as? Number)?.toFloat() ?: 0.0574f,
        camY = (cfg["camY"] as? Number)?.toFloat() ?: 0.0f,
        camZ = (cfg["camZ"] as? Number)?.toFloat() ?: 0.12f,
        camRoll = (cfg["camRoll"] as? Number)?.toFloat() ?: 0f,
        camPitch = (cfg["camPitch"] as? Number)?.toFloat() ?: 0f,
        camYaw = (cfg["camYaw"] as? Number)?.toFloat() ?: 0f,
      )
      if (parsed.robotId.isNotEmpty() && parsed.wsUrl.isNotEmpty()) {
        VslamSessionManager.start(parsed)
      }
    }

    Function("pause") { robotId: String ->
      VslamSessionManager.pause(robotId)
    }

    Function("pauseAll") {
      VslamSessionManager.pauseAll()
    }

    Function("reset") { robotId: String ->
      VslamSessionManager.reset(robotId)
    }

    Function("stop") { robotId: String ->
      VslamSessionManager.stopAndRemove(robotId)
    }

    Function("getStats") { robotId: String ->
      val session = VslamSessionManager.get(robotId)
      val s = session?.getStats() ?: FloatArray(12)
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
        "loopJustClosed" to (s[11] > 0.5f),
      )
    }

    AsyncFunction("listMaps") {
      val ctx = appContext.reactContext ?: return@AsyncFunction emptyList<Map<String, Any>>()
      VslamSessionManager.listMaps(ctx).map { m ->
        mapOf(
          "id" to m.id,
          "name" to m.name,
          "robotType" to m.robotType,
          "voxelCount" to m.voxelCount,
          "keyframeCount" to m.keyframeCount,
          "loopCount" to m.loopCount,
          "savedAt" to m.savedAt.toDouble(),
        )
      }
    }

    AsyncFunction("saveMap") { robotId: String, name: String, robotType: String ->
      val ctx = appContext.reactContext ?: throw IllegalStateException("No context")
      val m = VslamSessionManager.saveMap(ctx, robotId, name, robotType)
      mapOf(
        "id" to m.id,
        "name" to m.name,
        "robotType" to m.robotType,
        "voxelCount" to m.voxelCount,
        "keyframeCount" to m.keyframeCount,
        "loopCount" to m.loopCount,
        "savedAt" to m.savedAt.toDouble(),
      )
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
    }
  }
}
