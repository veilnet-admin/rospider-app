#include <jni.h>

#include <cmath>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

#include "vslam_engine.hpp"

namespace {

std::string toStdString(JNIEnv* env, jstring s) {
  if (!s) return {};
  const char* chars = env->GetStringUTFChars(s, nullptr);
  if (!chars) {
    if (env->ExceptionCheck()) env->ExceptionClear();
    return {};
  }
  std::string out(chars);
  env->ReleaseStringUTFChars(s, chars);
  return out;
}

vslam::VslamEngine* fromHandle(jlong handle) {
  return reinterpret_cast<vslam::VslamEngine*>(handle);
}

}  // namespace

extern "C" {

JNIEXPORT jlong JNICALL Java_org_veilnet_vslam_VslamNative_nativeCreate(JNIEnv*, jclass) {
  try {
    return reinterpret_cast<jlong>(new vslam::VslamEngine());
  } catch (...) {
    return 0;
  }
}

JNIEXPORT void JNICALL Java_org_veilnet_vslam_VslamNative_nativeDestroy(JNIEnv*, jclass, jlong handle) {
  try {
    delete fromHandle(handle);
  } catch (...) {
  }
}

JNIEXPORT void JNICALL Java_org_veilnet_vslam_VslamNative_nativeConfigure(
    JNIEnv* env,
    jclass,
    jlong handle,
    jstring rgbTopic,
    jstring depthTopic,
    jstring rgbInfoTopic,
    jstring depthInfoTopic,
    jstring odomTopic,
    jstring imuTopic,
    jstring scanTopic,
    jfloat minDepthM,
    jfloat maxDepthM,
    jfloat camX,
    jfloat camY,
    jfloat camZ,
    jfloat camRoll,
    jfloat camPitch,
    jfloat camYaw,
    jfloat minLidarM,
    jfloat maxLidarM,
    jfloat lidarX,
    jfloat lidarY,
    jfloat lidarZ,
    jfloat lidarRoll,
    jfloat lidarPitch,
    jfloat lidarYaw) {
  try {
    auto* eng = fromHandle(handle);
    if (!eng) return;
    vslam::VslamConfig cfg;
    cfg.topics.rgb = toStdString(env, rgbTopic);
    cfg.topics.depth = toStdString(env, depthTopic);
    cfg.topics.rgbInfo = toStdString(env, rgbInfoTopic);
    cfg.topics.depthInfo = toStdString(env, depthInfoTopic);
    cfg.topics.odom = toStdString(env, odomTopic);
    cfg.topics.imu = toStdString(env, imuTopic);
    cfg.topics.scan = toStdString(env, scanTopic);
    cfg.minDepthM = std::isfinite(minDepthM) && minDepthM > 0.05f ? minDepthM : 0.15f;
    cfg.maxDepthM = std::isfinite(maxDepthM) && maxDepthM > cfg.minDepthM ? maxDepthM : 4.0f;
    cfg.camX = std::isfinite(camX) ? camX : 0.0574f;
    cfg.camY = std::isfinite(camY) ? camY : 0.0001f;
    cfg.camZ = std::isfinite(camZ) ? camZ : 0.1199f;
    cfg.camRoll = std::isfinite(camRoll) ? camRoll : 0.0f;
    cfg.camPitch = std::isfinite(camPitch) ? camPitch : 0.0f;
    cfg.camYaw = std::isfinite(camYaw) ? camYaw : 0.0f;
    cfg.minLidarM = std::isfinite(minLidarM) && minLidarM > 0.05f ? minLidarM : 0.15f;
    cfg.maxLidarM = std::isfinite(maxLidarM) && maxLidarM > cfg.minLidarM ? maxLidarM : 10.0f;
    cfg.lidarX = std::isfinite(lidarX) ? lidarX : 0.0115f;
    cfg.lidarY = std::isfinite(lidarY) ? lidarY : 0.0001f;
    cfg.lidarZ = std::isfinite(lidarZ) ? lidarZ : 0.1644f;
    cfg.lidarRoll = std::isfinite(lidarRoll) ? lidarRoll : 0.0f;
    cfg.lidarPitch = std::isfinite(lidarPitch) ? lidarPitch : 0.0f;
    cfg.lidarYaw = std::isfinite(lidarYaw) ? lidarYaw : 0.0f;
    eng->configure(cfg);
  } catch (...) {
  }
}

JNIEXPORT void JNICALL Java_org_veilnet_vslam_VslamNative_nativeStart(JNIEnv*, jclass, jlong handle) {
  try {
    if (auto* eng = fromHandle(handle)) eng->start();
  } catch (...) {
  }
}

JNIEXPORT void JNICALL Java_org_veilnet_vslam_VslamNative_nativePause(JNIEnv*, jclass, jlong handle) {
  try {
    if (auto* eng = fromHandle(handle)) eng->pause();
  } catch (...) {
  }
}

JNIEXPORT void JNICALL Java_org_veilnet_vslam_VslamNative_nativeReset(JNIEnv*, jclass, jlong handle) {
  try {
    if (auto* eng = fromHandle(handle)) eng->reset();
  } catch (...) {
  }
}

JNIEXPORT void JNICALL Java_org_veilnet_vslam_VslamNative_nativeIngestCbor(
    JNIEnv* env, jclass, jlong handle, jbyteArray data, jint length) {
  try {
    auto* eng = fromHandle(handle);
    if (!eng || !data || length <= 0) return;
    jsize arrLen = env->GetArrayLength(data);
    if (length > arrLen) return;
    // Copy out and release immediately so ART does not pin the Java array across VSLAM tracking
    std::vector<uint8_t> buf(static_cast<size_t>(length));
    env->GetByteArrayRegion(data, 0, length, reinterpret_cast<jbyte*>(buf.data()));
    if (env->ExceptionCheck()) {
      env->ExceptionClear();
      return;
    }
    eng->ingestCbor(buf.data(), buf.size());
  } catch (...) {
  }
}

JNIEXPORT void JNICALL Java_org_veilnet_vslam_VslamNative_nativeIngestJson(
    JNIEnv* env, jclass, jlong handle, jstring json) {
  try {
    auto* eng = fromHandle(handle);
    if (!eng || !json) return;
    eng->ingestJson(toStdString(env, json));
  } catch (...) {
  }
}

// Returns packed float array:
// [0]=status, [1]=fps, [2]=voxels, [3]=keyframes, [4]=loops, [5]=visInliers, [6]=icpInliers,
// [7]=x, [8]=y, [9]=z, [10]=yaw
JNIEXPORT jfloatArray JNICALL Java_org_veilnet_vslam_VslamNative_nativeGetStats(
    JNIEnv* env, jclass, jlong handle) {
  try {
    jfloatArray out = env->NewFloatArray(11);
    if (!out) {
      if (env->ExceptionCheck()) env->ExceptionClear();
      return nullptr;
    }
    float vals[11] = {0};
    if (auto* eng = fromHandle(handle)) {
      vslam::VslamStats s = eng->getStats();
      vals[0] = static_cast<float>(static_cast<int>(s.status));
      vals[1] = s.fps;
      vals[2] = static_cast<float>(s.voxelCount);
      vals[3] = static_cast<float>(s.keyframeCount);
      vals[4] = static_cast<float>(s.loopCount);
      vals[5] = static_cast<float>(s.visualInliers);
      vals[6] = static_cast<float>(s.icpInliers);
      vals[7] = s.x;
      vals[8] = s.y;
      vals[9] = s.z;
      vals[10] = s.yaw;
    }
    env->SetFloatArrayRegion(out, 0, 11, vals);
    return out;
  } catch (...) {
    return nullptr;
  }
}

// Packs incremental render snapshot (static sealed submaps only when staticVersion changed + active submap)
// into a little-endian byte array directly into the JNI jbyteArray to avoid extra full-cloud copies.
JNIEXPORT jbyteArray JNICALL Java_org_veilnet_vslam_VslamNative_nativeGetRenderSnapshot(
    JNIEnv* env, jclass, jlong handle, jlong lastVersion, jlong lastStaticVersion) {
  try {
    auto* eng = fromHandle(handle);
    if (!eng) return nullptr;

    vslam::RenderSnapshot snap;
    if (!eng->getIncrementalRenderSnapshotIfChanged(
            static_cast<uint64_t>(lastVersion), static_cast<uint64_t>(lastStaticVersion), snap)) {
      return nullptr;
    }

    const bool hasStatic = snap.hasStaticData;
    if (snap.numVoxels < 0 || snap.numStaticVoxels < 0 ||
        snap.positions.size() != static_cast<size_t>(snap.numVoxels) * 3 ||
        snap.colors.size() != static_cast<size_t>(snap.numVoxels) * 4) {
      return nullptr;
    }
    if (hasStatic &&
        (snap.staticPositions.size() != static_cast<size_t>(snap.numStaticVoxels) * 3 ||
         snap.staticColors.size() != static_cast<size_t>(snap.numStaticVoxels) * 4)) {
      return nullptr;
    }

    const size_t trajVerts = snap.trajectory.size() / 3;
    const size_t loopVerts = snap.loopLines.size() / 3;
    const size_t lidarVerts = snap.lidarRing.size() / 3;
    if (trajVerts > static_cast<size_t>(std::numeric_limits<int32_t>::max()) ||
        loopVerts > static_cast<size_t>(std::numeric_limits<int32_t>::max()) ||
        lidarVerts > static_cast<size_t>(std::numeric_limits<int32_t>::max())) {
      return nullptr;
    }
    const int32_t hasStaticFlag = hasStatic ? 1 : 0;
    const int32_t numStaticPts = hasStatic ? snap.numStaticVoxels : 0;
    const int32_t numActivePts = snap.numVoxels;
    const int32_t numTraj = static_cast<int32_t>(trajVerts);
    const int32_t numLoopVerts = static_cast<int32_t>(loopVerts);
    const int32_t numLidarPts = static_cast<int32_t>(lidarVerts);

    constexpr size_t kHeaderBytes = 8 + 8 + 4 + 4 + 4 + 4 + 4 + 4 + 12 * 4;  // 88 bytes
    const uint64_t staticPosBytes = static_cast<uint64_t>(numStaticPts) * 12ULL;
    const uint64_t staticColBytes = static_cast<uint64_t>(numStaticPts) * 4ULL;
    const uint64_t activePosBytes = static_cast<uint64_t>(numActivePts) * 12ULL;
    const uint64_t activeColBytes = static_cast<uint64_t>(numActivePts) * 4ULL;
    const uint64_t trajBytes = static_cast<uint64_t>(numTraj) * 12ULL;
    const uint64_t loopBytes = static_cast<uint64_t>(numLoopVerts) * 12ULL;
    const uint64_t lidarBytes = static_cast<uint64_t>(numLidarPts) * 12ULL;
    const uint64_t totalBytes = kHeaderBytes + staticPosBytes + staticColBytes + activePosBytes +
                                activeColBytes + trajBytes + loopBytes + lidarBytes;
    if (totalBytes > static_cast<uint64_t>(std::numeric_limits<jsize>::max())) return nullptr;

    uint8_t header[kHeaderBytes];
    uint8_t* hp = header;
    auto putHdr = [&](const void* src, size_t n) {
      std::memcpy(hp, src, n);
      hp += n;
    };
    int64_t ver = static_cast<int64_t>(snap.version);
    int64_t sver = static_cast<int64_t>(snap.staticVersion);
    putHdr(&ver, 8);
    putHdr(&sver, 8);
    putHdr(&hasStaticFlag, 4);
    putHdr(&numStaticPts, 4);
    putHdr(&numActivePts, 4);
    putHdr(&numTraj, 4);
    putHdr(&numLoopVerts, 4);
    putHdr(&numLidarPts, 4);
    putHdr(snap.robotPose.R.m, 9 * 4);
    float t[3] = {snap.robotPose.t.x, snap.robotPose.t.y, snap.robotPose.t.z};
    putHdr(t, 3 * 4);

    jbyteArray arr = env->NewByteArray(static_cast<jsize>(totalBytes));
    if (!arr) {
      if (env->ExceptionCheck()) env->ExceptionClear();
      return nullptr;
    }

    jsize offset = 0;
    auto writeSlice = [&](const void* src, uint64_t len) -> bool {
      if (len == 0) return true;
      env->SetByteArrayRegion(arr, offset, static_cast<jsize>(len), reinterpret_cast<const jbyte*>(src));
      if (env->ExceptionCheck()) {
        env->ExceptionClear();
        return false;
      }
      offset += static_cast<jsize>(len);
      return true;
    };

    if (!writeSlice(header, kHeaderBytes) ||
        !writeSlice(snap.staticPositions.data(), staticPosBytes) ||
        !writeSlice(snap.staticColors.data(), staticColBytes) ||
        !writeSlice(snap.positions.data(), activePosBytes) ||
        !writeSlice(snap.colors.data(), activeColBytes) ||
        !writeSlice(snap.trajectory.data(), trajBytes) ||
        !writeSlice(snap.loopLines.data(), loopBytes) ||
        !writeSlice(snap.lidarRing.data(), lidarBytes)) {
      return nullptr;
    }
    return arr;
  } catch (...) {
    return nullptr;
  }
}

JNIEXPORT jboolean JNICALL Java_org_veilnet_vslam_VslamNative_nativeSaveMap(
    JNIEnv* env, jclass, jlong handle, jstring path) {
  try {
    auto* eng = fromHandle(handle);
    if (!eng || !path) return JNI_FALSE;
    return eng->saveMap(toStdString(env, path)) ? JNI_TRUE : JNI_FALSE;
  } catch (...) {
    return JNI_FALSE;
  }
}

JNIEXPORT jboolean JNICALL Java_org_veilnet_vslam_VslamNative_nativeLoadMap(
    JNIEnv* env, jclass, jlong handle, jstring path) {
  try {
    auto* eng = fromHandle(handle);
    if (!eng || !path) return JNI_FALSE;
    return eng->loadMap(toStdString(env, path)) ? JNI_TRUE : JNI_FALSE;
  } catch (...) {
    return JNI_FALSE;
  }
}

JNIEXPORT jboolean JNICALL Java_org_veilnet_vslam_VslamNative_nativeExportPly(
    JNIEnv* env, jclass, jlong handle, jstring path) {
  try {
    auto* eng = fromHandle(handle);
    if (!eng || !path) return JNI_FALSE;
    return eng->exportPly(toStdString(env, path)) ? JNI_TRUE : JNI_FALSE;
  } catch (...) {
    return JNI_FALSE;
  }
}

}  // extern "C"
