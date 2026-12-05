#pragma once

#include <atomic>
#include <deque>
#include <mutex>
#include <string>

#include "cbor_ros.hpp"
#include "frontend.hpp"
#include "map_backend.hpp"

namespace vslam {

enum class TrackingStatus : int {
  Idle = 0,
  Tracking = 1,
  OdomFallback = 2,
  Paused = 3,
};

struct VslamConfig {
  TopicNames topics;
  float minDepthM = 0.15f;
  float maxDepthM = 4.0f;
  float voxelSizeM = 0.025f;
  int maxVoxels = 400000;
  // Static transform base_footprint -> camera_link
  float camX = 0.0574f, camY = 0.0001f, camZ = 0.1199f;
  float camRoll = 0.0f, camPitch = 0.0f, camYaw = 0.0f;
  // Fallback intrinsics before CameraInfo arrives (640x400 Aurora 930)
  Intrinsics defaultIntrinsics{640, 400, 422.6f, 423.5f, 317.8f, 202.1f};
};

struct VslamStats {
  TrackingStatus status = TrackingStatus::Idle;
  float fps = 0.0f;
  int voxelCount = 0;
  int keyframeCount = 0;
  int loopCount = 0;
  int visualInliers = 0;
  int icpInliers = 0;
  float x = 0.0f, y = 0.0f, z = 0.0f, yaw = 0.0f;
  bool loopJustClosed = false;
};

class VslamEngine {
 public:
  VslamEngine();

  void configure(const VslamConfig& cfg);
  void start();
  void pause();
  void reset();

  // Ingest raw frames arriving from the dedicated rosbridge WebSocket.
  void ingestCbor(const uint8_t* data, size_t len);
  void ingestJson(const std::string& json);

  // Direct frame ingestion (for deterministic tests and offline benchmarks).
  void ingestOdom(const RosOdometry& odom);
  void ingestImu(const RosImu& imu);
  void ingestCameraInfo(const RosCameraInfo& info);
  void ingestRgbImage(RosImage&& img);
  void ingestDepthImage(RosImage&& img);

  VslamStats getStats() const;
  bool getRenderSnapshotIfChanged(uint64_t lastVersion, RenderSnapshot& out) const;
  void getRenderSnapshot(RenderSnapshot& out) const;

  bool saveMap(const std::string& path) const;
  bool loadMap(const std::string& path);
  bool exportPly(const std::string& path) const;

 private:
  void tryProcessPairedFramesLocked();
  bool lookupOdomPoseLocked(double stampSec, SE3& out) const;
  bool lookupImuAttitudeLocked(double stampSec, float& roll, float& pitch) const;
  void processPairLocked(const RosImage& rgb, const RosImage& depth);

  mutable std::mutex mutex_;
  VslamConfig cfg_{};
  SE3 T_base_cam_ = SE3::identity();
  Intrinsics fullK_{640, 400, 422.6f, 423.5f, 317.8f, 202.1f};
  bool running_ = false;
  bool hasInitialized_ = false;

  std::deque<RosImage> rgbQueue_;
  std::deque<RosImage> depthQueue_;
  std::deque<RosOdometry> odomBuffer_;
  std::deque<RosImu> imuBuffer_;

  RgbdFrame refFrame_;
  SE3 T_world_base_ = SE3::identity();
  SE3 lastKfPoseBase_ = SE3::identity();
  bool hasPrevOdom_ = false;
  SE3 prevOdomPose_ = SE3::identity();
  SE3 lastFrameDeltaBase_ = SE3::identity();

  MapBackend backend_;

  TrackingStatus status_ = TrackingStatus::Idle;
  double lastFrameStamp_ = 0.0;
  float smoothedFps_ = 0.0f;
  int lastVisualInliers_ = 0;
  int lastIcpInliers_ = 0;
  bool loopJustClosed_ = false;
};

}  // namespace vslam
