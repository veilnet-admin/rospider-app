#include <jni.h>

#include <cstring>
#include <string>

#include "vslam_engine.hpp"

namespace {

std::string toStdString(JNIEnv* env, jstring s) {
  if (!s) return {};
  const char* chars = env->GetStringUTFChars(s, nullptr);
  if (!chars) return {};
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
  return reinterpret_cast<jlong>(new vslam::VslamEngine());
}

JNIEXPORT void JNICALL Java_org_veilnet_vslam_VslamNative_nativeDestroy(JNIEnv*, jclass, jlong handle) {
  delete fromHandle(handle);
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
    jfloat minDepthM,
    jfloat maxDepthM,
    jfloat camX,
    jfloat camY,
    jfloat camZ,
    jfloat camRoll,
    jfloat camPitch,
    jfloat camYaw) {
  auto* eng = fromHandle(handle);
  if (!eng) return;
  vslam::VslamConfig cfg;
  cfg.topics.rgb = toStdString(env, rgbTopic);
  cfg.topics.depth = toStdString(env, depthTopic);
  cfg.topics.rgbInfo = toStdString(env, rgbInfoTopic);
  cfg.topics.depthInfo = toStdString(env, depthInfoTopic);
  cfg.topics.odom = toStdString(env, odomTopic);
  cfg.topics.imu = toStdString(env, imuTopic);
  cfg.minDepthM = minDepthM;
  cfg.maxDepthM = maxDepthM;
  cfg.camX = camX;
  cfg.camY = camY;
  cfg.camZ = camZ;
  cfg.camRoll = camRoll;
  cfg.camPitch = camPitch;
  cfg.camYaw = camYaw;
  eng->configure(cfg);
}

JNIEXPORT void JNICALL Java_org_veilnet_vslam_VslamNative_nativeStart(JNIEnv*, jclass, jlong handle) {
  if (auto* eng = fromHandle(handle)) eng->start();
}

JNIEXPORT void JNICALL Java_org_veilnet_vslam_VslamNative_nativePause(JNIEnv*, jclass, jlong handle) {
  if (auto* eng = fromHandle(handle)) eng->pause();
}

JNIEXPORT void JNICALL Java_org_veilnet_vslam_VslamNative_nativeReset(JNIEnv*, jclass, jlong handle) {
  if (auto* eng = fromHandle(handle)) eng->reset();
}

JNIEXPORT void JNICALL Java_org_veilnet_vslam_VslamNative_nativeIngestCbor(
    JNIEnv* env, jclass, jlong handle, jbyteArray data, jint length) {
  auto* eng = fromHandle(handle);
  if (!eng || !data || length <= 0) return;
  jbyte* ptr = env->GetByteArrayElements(data, nullptr);
  if (!ptr) return;
  eng->ingestCbor(reinterpret_cast<const uint8_t*>(ptr), static_cast<size_t>(length));
  env->ReleaseByteArrayElements(data, ptr, JNI_ABORT);
}

JNIEXPORT void JNICALL Java_org_veilnet_vslam_VslamNative_nativeIngestJson(
    JNIEnv* env, jclass, jlong handle, jstring json) {
  auto* eng = fromHandle(handle);
  if (!eng || !json) return;
  eng->ingestJson(toStdString(env, json));
}

// Returns packed float array:
// [0]=status, [1]=fps, [2]=voxels, [3]=keyframes, [4]=loops, [5]=visInliers, [6]=icpInliers,
// [7]=x, [8]=y, [9]=z, [10]=yaw, [11]=loopJustClosed
JNIEXPORT jfloatArray JNICALL Java_org_veilnet_vslam_VslamNative_nativeGetStats(
    JNIEnv* env, jclass, jlong handle) {
  jfloatArray out = env->NewFloatArray(12);
  if (!out) return nullptr;
  float vals[12] = {0};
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
    vals[11] = s.loopJustClosed ? 1.0f : 0.0f;
  }
  env->SetFloatArrayRegion(out, 0, 12, vals);
  return out;
}

// Packs render snapshot into a single ByteBuffer-friendly byte array when version != lastVersion:
// Layout (little-endian):
//   int64  version
//   int32  numPoints
//   int32  numTrajPoints
//   int32  numLoopVerts (2 * numLoops)
//   float[12] robotPose (R[9], t[3])
//   float[numPoints * 3] positions
//   uint8[numPoints * 4] colors (RGBA)
//   float[numTrajPoints * 3] trajectory
//   float[numLoopVerts * 3] loopLines
// Returns null if unchanged.
JNIEXPORT jbyteArray JNICALL Java_org_veilnet_vslam_VslamNative_nativeGetRenderSnapshot(
    JNIEnv* env, jclass, jlong handle, jlong lastVersion) {
  auto* eng = fromHandle(handle);
  if (!eng) return nullptr;

  vslam::RenderSnapshot snap;
  if (!eng->getRenderSnapshotIfChanged(static_cast<uint64_t>(lastVersion), snap)) {
    return nullptr;
  }

  const int32_t numPoints = snap.numVoxels;
  const int32_t numTraj = static_cast<int32_t>(snap.trajectory.size() / 3);
  const int32_t numLoopVerts = static_cast<int32_t>(snap.loopLines.size() / 3);

  const size_t headerBytes = 8 + 4 + 4 + 4 + 12 * 4;
  const size_t posBytes = static_cast<size_t>(numPoints) * 3 * 4;
  const size_t colBytes = static_cast<size_t>(numPoints) * 4;
  const size_t trajBytes = static_cast<size_t>(numTraj) * 3 * 4;
  const size_t loopBytes = static_cast<size_t>(numLoopVerts) * 3 * 4;
  const size_t totalBytes = headerBytes + posBytes + colBytes + trajBytes + loopBytes;

  jbyteArray arr = env->NewByteArray(static_cast<jsize>(totalBytes));
  if (!arr) return nullptr;

  jbyte* dst = env->GetByteArrayElements(arr, nullptr);
  if (!dst) return nullptr;

  uint8_t* p = reinterpret_cast<uint8_t*>(dst);
  auto put = [&](const void* src, size_t n) {
    if (n > 0) {
      std::memcpy(p, src, n);
      p += n;
    }
  };

  int64_t ver = static_cast<int64_t>(snap.version);
  put(&ver, 8);
  put(&numPoints, 4);
  put(&numTraj, 4);
  put(&numLoopVerts, 4);
  put(snap.robotPose.R.m, 9 * 4);
  float t[3] = {snap.robotPose.t.x, snap.robotPose.t.y, snap.robotPose.t.z};
  put(t, 3 * 4);
  put(snap.positions.data(), posBytes);
  put(snap.colors.data(), colBytes);
  put(snap.trajectory.data(), trajBytes);
  put(snap.loopLines.data(), loopBytes);

  env->ReleaseByteArrayElements(arr, dst, 0);
  return arr;
}

JNIEXPORT jboolean JNICALL Java_org_veilnet_vslam_VslamNative_nativeSaveMap(
    JNIEnv* env, jclass, jlong handle, jstring path) {
  auto* eng = fromHandle(handle);
  if (!eng || !path) return JNI_FALSE;
  return eng->saveMap(toStdString(env, path)) ? JNI_TRUE : JNI_FALSE;
}

JNIEXPORT jboolean JNICALL Java_org_veilnet_vslam_VslamNative_nativeLoadMap(
    JNIEnv* env, jclass, jlong handle, jstring path) {
  auto* eng = fromHandle(handle);
  if (!eng || !path) return JNI_FALSE;
  return eng->loadMap(toStdString(env, path)) ? JNI_TRUE : JNI_FALSE;
}

JNIEXPORT jboolean JNICALL Java_org_veilnet_vslam_VslamNative_nativeExportPly(
    JNIEnv* env, jclass, jlong handle, jstring path) {
  auto* eng = fromHandle(handle);
  if (!eng || !path) return JNI_FALSE;
  return eng->exportPly(toStdString(env, path)) ? JNI_TRUE : JNI_FALSE;
}

}  // extern "C"
