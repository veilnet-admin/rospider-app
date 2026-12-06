#pragma once

#include <deque>
#include <mutex>
#include <string>

#include "cbor_ros.hpp"
#include "frontend.hpp"
#include "lidar.hpp"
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
  int maxVoxels = static_cast<int>(MapBackend::kDefaultMaxVoxels);
  float camX = 0.0574f, camY = 0.0001f, camZ = 0.1199f;
  float camRoll = 0.0f, camPitch = 0.0f, camYaw = 0.0f;
  float minLidarM = 0.15f;
  float maxLidarM = 10.0f;
  float lidarX = 0.0115f, lidarY = 0.0001f, lidarZ = 0.1644f;
  float lidarRoll = 0.0f, lidarPitch = 0.0f, lidarYaw = 0.0f;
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
};

class VslamEngine {
 public:
  VslamEngine();

  // Configure topics, depth range, and camera extrinsics without destroying an already-loaded map.
  void configure(const VslamConfig& cfg);
  void start();
  void pause();
  void reset();

  void ingestCbor(const uint8_t* data, size_t len);
  void ingestJson(const std::string& json);

  void ingestOdom(const RosOdometry& odom);
  void ingestImu(const RosImu& imu);
  void ingestLaserScan(const RosLaserScan& scan);
  void ingestCameraInfo(const RosCameraInfo& info);
  void ingestRgbImage(RosImage&& img);
  void ingestDepthImage(RosImage&& img);

  // Lock-free against heavy tracking/disk I/O (reads cached stats under micro-mutex).
  VslamStats getStats() const;
  bool getRenderSnapshotIfChanged(uint64_t lastVersion, RenderSnapshot& out) const;
  bool getIncrementalRenderSnapshotIfChanged(
      uint64_t lastVersion, uint64_t lastStaticVersion, RenderSnapshot& out) const;
  void getRenderSnapshot(RenderSnapshot& out) const;

  bool saveMap(const std::string& path) const;
  bool loadMap(const std::string& path);
  bool exportPly(const std::string& path) const;

 private:
  void tryProcessPairedFramesLocked();
  bool lookupOdomPoseLocked(double stampSec, SE3& out) const;
  bool lookupImuAttitudeLocked(double stampSec, float& roll, float& pitch) const;
  bool integrateImuYawDeltaLocked(double t0, double t1, float& outDyaw) const;
  bool lookupLidarScanLocked(double stampSec, LidarScan2D& out) const;
  void fillLidarRingLocked(RenderSnapshot& out) const;
  void processPairLocked(const RosImage& rgb, const RosImage& depth);
  void publishStatsLocked();

  mutable std::mutex mutex_;
  mutable std::mutex statsMutex_;
  mutable std::mutex topicsMutex_;

  TopicNames topics_{};
  VslamConfig cfg_{};
  SE3 T_base_cam_ = SE3::identity();
  SE3 T_base_lidar_ = SE3::identity();
  Intrinsics fullK_{640, 400, 422.6f, 423.5f, 317.8f, 202.1f};
  bool running_ = false;
  bool hasRefFrame_ = false;

  std::deque<RosImage> rgbQueue_;
  std::deque<RosImage> depthQueue_;
  std::deque<RosOdometry> odomBuffer_;
  std::deque<RosImu> imuBuffer_;
  std::deque<LidarScan2D> scanBuffer_;

  RgbdFrame refFrame_;
  RgbdFrame curFrameScratch_;
  std::vector<LidarPoint2D> refLidarMap_;
  LidarScan2D latestScan_;
  bool hasLatestScan_ = false;
  uint64_t lidarSeq_ = 0;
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
  int stationaryFrames_ = 0;
  VslamStats cachedStats_{};
};

}  // namespace vslam
