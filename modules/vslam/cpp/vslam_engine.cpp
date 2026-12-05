#include "vslam_engine.hpp"

#include <algorithm>
#include <cmath>

namespace vslam {
namespace {

constexpr size_t kMaxImageQueue = 4;
constexpr size_t kMaxSensorBuffer = 120;
constexpr double kMaxPairDeltaSec = 0.065;  // 65 ms max pairing skew

}  // namespace

VslamEngine::VslamEngine() : backend_(0.025f, 400000) {}

void VslamEngine::configure(const VslamConfig& cfg) {
  std::lock_guard<std::mutex> lock(mutex_);
  cfg_ = cfg;
  fullK_ = cfg.defaultIntrinsics;
  T_base_cam_ = SE3::opticalToBaseLink(cfg.camX, cfg.camY, cfg.camZ, cfg.camRoll, cfg.camPitch, cfg.camYaw);
  backend_ = MapBackend(cfg.voxelSizeM, static_cast<size_t>(std::max(10000, cfg.maxVoxels)));
  backend_.setCameraExtrinsic(T_base_cam_);
  rgbQueue_.clear();
  depthQueue_.clear();
  odomBuffer_.clear();
  imuBuffer_.clear();
  hasInitialized_ = false;
  hasPrevOdom_ = false;
  T_world_base_ = SE3::identity();
  lastKfPoseBase_ = SE3::identity();
  lastFrameDeltaBase_ = SE3::identity();
  status_ = running_ ? TrackingStatus::Tracking : TrackingStatus::Idle;
}

void VslamEngine::start() {
  std::lock_guard<std::mutex> lock(mutex_);
  running_ = true;
  status_ = hasInitialized_ ? TrackingStatus::Tracking : TrackingStatus::Idle;
}

void VslamEngine::pause() {
  std::lock_guard<std::mutex> lock(mutex_);
  running_ = false;
  rgbQueue_.clear();
  depthQueue_.clear();
  smoothedFps_ = 0.0f;
  status_ = TrackingStatus::Paused;
}

void VslamEngine::reset() {
  std::lock_guard<std::mutex> lock(mutex_);
  backend_.reset();
  rgbQueue_.clear();
  depthQueue_.clear();
  hasInitialized_ = false;
  hasPrevOdom_ = false;
  T_world_base_ = SE3::identity();
  lastKfPoseBase_ = SE3::identity();
  lastFrameDeltaBase_ = SE3::identity();
  lastFrameStamp_ = 0.0;
  smoothedFps_ = 0.0f;
  lastVisualInliers_ = 0;
  lastIcpInliers_ = 0;
  loopJustClosed_ = false;
  status_ = running_ ? TrackingStatus::Idle : TrackingStatus::Paused;
}

void VslamEngine::ingestCbor(const uint8_t* data, size_t len) {
  ParsedMessage msg;
  TopicNames topicsCopy;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    topicsCopy = cfg_.topics;
  }
  if (!parseRosbridgeCbor(data, len, topicsCopy, msg)) return;

  switch (msg.kind) {
    case ParsedTopicKind::RgbImage:
      ingestRgbImage(std::move(msg.image));
      break;
    case ParsedTopicKind::DepthImage:
      ingestDepthImage(std::move(msg.image));
      break;
    case ParsedTopicKind::CameraInfo:
      ingestCameraInfo(msg.cameraInfo);
      break;
    case ParsedTopicKind::Odometry:
      ingestOdom(msg.odom);
      break;
    case ParsedTopicKind::Imu:
      ingestImu(msg.imu);
      break;
    default:
      break;
  }
}

void VslamEngine::ingestJson(const std::string& json) {
  ParsedMessage msg;
  TopicNames topicsCopy;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    topicsCopy = cfg_.topics;
  }
  if (!parseRosbridgeJson(json, topicsCopy, msg)) return;

  switch (msg.kind) {
    case ParsedTopicKind::CameraInfo:
      ingestCameraInfo(msg.cameraInfo);
      break;
    case ParsedTopicKind::Odometry:
      ingestOdom(msg.odom);
      break;
    case ParsedTopicKind::Imu:
      ingestImu(msg.imu);
      break;
    default:
      break;
  }
}

void VslamEngine::ingestOdom(const RosOdometry& odom) {
  std::lock_guard<std::mutex> lock(mutex_);
  odomBuffer_.push_back(odom);
  while (odomBuffer_.size() > kMaxSensorBuffer) odomBuffer_.pop_front();
}

void VslamEngine::ingestImu(const RosImu& imu) {
  std::lock_guard<std::mutex> lock(mutex_);
  imuBuffer_.push_back(imu);
  while (imuBuffer_.size() > kMaxSensorBuffer) imuBuffer_.pop_front();
}

void VslamEngine::ingestCameraInfo(const RosCameraInfo& info) {
  if (info.fx <= 0.0f || info.fy <= 0.0f || info.width == 0 || info.height == 0) return;
  std::lock_guard<std::mutex> lock(mutex_);
  fullK_ = {static_cast<int>(info.width), static_cast<int>(info.height), info.fx, info.fy, info.cx, info.cy};
}

void VslamEngine::ingestRgbImage(RosImage&& img) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!running_) return;
  rgbQueue_.push_back(std::move(img));
  while (rgbQueue_.size() > kMaxImageQueue) rgbQueue_.pop_front();
  tryProcessPairedFramesLocked();
}

void VslamEngine::ingestDepthImage(RosImage&& img) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!running_) return;
  depthQueue_.push_back(std::move(img));
  while (depthQueue_.size() > kMaxImageQueue) depthQueue_.pop_front();
  tryProcessPairedFramesLocked();
}

void VslamEngine::tryProcessPairedFramesLocked() {
  if (rgbQueue_.empty() || depthQueue_.empty()) return;

  // Match the newest depth frame with the closest-timestamp RGB frame (preferring 0.0 ms hardware sync).
  int bestR = -1, bestD = -1;
  double bestSkew = kMaxPairDeltaSec;
  for (int d = static_cast<int>(depthQueue_.size()) - 1; d >= 0; --d) {
    for (int r = static_cast<int>(rgbQueue_.size()) - 1; r >= 0; --r) {
      double skew = std::abs(depthQueue_[d].stampSec - rgbQueue_[r].stampSec);
      if (skew <= bestSkew) {
        bestSkew = skew;
        bestR = r;
        bestD = d;
        if (skew < 0.002) break;  // exact hardware sync match
      }
    }
    if (bestR >= 0 && bestSkew < 0.002) break;
  }

  if (bestR < 0 || bestD < 0) return;

  RosImage rgb = std::move(rgbQueue_[bestR]);
  RosImage depth = std::move(depthQueue_[bestD]);
  // Drop all older frames so latency stays minimal (real-time latest frame wins)
  rgbQueue_.erase(rgbQueue_.begin(), rgbQueue_.begin() + bestR + 1);
  depthQueue_.erase(depthQueue_.begin(), depthQueue_.begin() + bestD + 1);

  processPairLocked(rgb, depth);
}

bool VslamEngine::lookupOdomPoseLocked(double stampSec, SE3& out) const {
  if (odomBuffer_.empty()) return false;
  // Find closest odom sample (for ~20 Hz odom, nearest is within <= 25 ms; interpolate if bracketed)
  size_t best = 0;
  double bestDiff = std::abs(odomBuffer_[0].stampSec - stampSec);
  for (size_t i = 1; i < odomBuffer_.size(); ++i) {
    double d = std::abs(odomBuffer_[i].stampSec - stampSec);
    if (d < bestDiff) {
      bestDiff = d;
      best = i;
    }
  }
  if (bestDiff > 0.5) return false;
  out = odomBuffer_[best].pose;
  return true;
}

bool VslamEngine::lookupImuAttitudeLocked(double stampSec, float& roll, float& pitch) const {
  if (imuBuffer_.empty()) return false;
  size_t best = 0;
  double bestDiff = std::abs(imuBuffer_[0].stampSec - stampSec);
  for (size_t i = 1; i < imuBuffer_.size(); ++i) {
    double d = std::abs(imuBuffer_[i].stampSec - stampSec);
    if (d < bestDiff) {
      bestDiff = d;
      best = i;
    }
  }
  if (bestDiff > 0.5) return false;
  float yaw = 0.0f;
  rpyFromRotation(imuBuffer_[best].orientation.toMat3(), roll, pitch, yaw);
  return true;
}

void VslamEngine::processPairLocked(const RosImage& rgb, const RosImage& depth) {
  if (rgb.width != depth.width || rgb.height != depth.height) return;
  const size_t expectedRgb = static_cast<size_t>(rgb.width) * rgb.height * 3;
  const size_t expectedDepth = static_cast<size_t>(depth.width) * depth.height * 2;
  if (rgb.data.size() < expectedRgb || depth.data.size() < expectedDepth) return;

  bool isBgr = (rgb.encoding == "bgr8");
  RgbdFrame cur;
  buildRgbdFrame(
      depth.stampSec,
      rgb.data.data(),
      static_cast<int>(rgb.width),
      static_cast<int>(rgb.height),
      isBgr,
      reinterpret_cast<const uint16_t*>(depth.data.data()),
      fullK_,
      cfg_.minDepthM,
      cfg_.maxDepthM,
      cur);

  // Update FPS estimate
  if (lastFrameStamp_ > 0.0 && depth.stampSec > lastFrameStamp_) {
    double dt = depth.stampSec - lastFrameStamp_;
    if (dt > 0.005 && dt < 2.0) {
      float instFps = static_cast<float>(1.0 / dt);
      smoothedFps_ = (smoothedFps_ <= 0.1f) ? instFps : (0.75f * smoothedFps_ + 0.25f * instFps);
    }
  }
  lastFrameStamp_ = depth.stampSec;
  loopJustClosed_ = false;

  SE3 odomNow = SE3::identity();
  bool hasOdomNow = lookupOdomPoseLocked(depth.stampSec, odomNow);

  if (!hasInitialized_) {
    T_world_base_ = SE3::identity();
    // Level initial roll/pitch using IMU gravity if available
    float imuRoll = 0.0f, imuPitch = 0.0f;
    if (lookupImuAttitudeLocked(depth.stampSec, imuRoll, imuPitch)) {
      T_world_base_.R = rotationFromRPY(imuRoll, imuPitch, 0.0f);
    }
    lastKfPoseBase_ = T_world_base_;
    if (hasOdomNow) {
      prevOdomPose_ = odomNow;
      hasPrevOdom_ = true;
    }
    backend_.addKeyframe(depth.stampSec, T_world_base_, SE3::identity(), cur.keypoints);
    backend_.fuseFrame(cur, T_world_base_ * T_base_cam_);
    refFrame_ = std::move(cur);
    hasInitialized_ = true;
    status_ = TrackingStatus::Tracking;
    return;
  }

  // Compute prior delta from previous frame in base_footprint frame
  SE3 deltaBasePrior = lastFrameDeltaBase_;
  if (hasOdomNow && hasPrevOdom_) {
    deltaBasePrior = prevOdomPose_.inverse() * odomNow;
    prevOdomPose_ = odomNow;
  } else if (hasOdomNow) {
    prevOdomPose_ = odomNow;
    hasPrevOdom_ = true;
  }

  // Convert prior from base_footprint delta to reference-frame -> current-frame camera optical delta
  SE3 T_ref_cur_base_prior = (lastKfPoseBase_.inverse() * T_world_base_) * deltaBasePrior;
  SE3 T_ref_cur_cam_prior = T_base_cam_.inverse() * T_ref_cur_base_prior * T_base_cam_;

  TrackingResult tr = trackFrameToReference(refFrame_, cur, T_ref_cur_cam_prior);
  lastVisualInliers_ = tr.visualInliers;
  lastIcpInliers_ = tr.icpInliers;

  SE3 T_ref_cur_base = T_base_cam_ * tr.T_ref_cur * T_base_cam_.inverse();
  SE3 newWorldBase = lastKfPoseBase_ * T_ref_cur_base;

  // Softly constrain roll & pitch toward IMU gravity (prevents vertical map tilt on ground robots)
  float imuRoll = 0.0f, imuPitch = 0.0f;
  if (lookupImuAttitudeLocked(depth.stampSec, imuRoll, imuPitch)) {
    float r = 0, p = 0, y = 0;
    rpyFromRotation(newWorldBase.R, r, p, y);
    newWorldBase.R = rotationFromRPY(0.8f * r + 0.2f * imuRoll, 0.8f * p + 0.2f * imuPitch, y);
  }
  // Keep rover grounded softly if Z drifts from optical noise alone
  newWorldBase.t.z *= 0.92f;

  lastFrameDeltaBase_ = T_world_base_.inverse() * newWorldBase;
  T_world_base_ = newWorldBase;
  status_ = (tr.usedVisual || tr.usedIcp) ? TrackingStatus::Tracking : TrackingStatus::OdomFallback;

  if (backend_.shouldInsertKeyframe(T_world_base_)) {
    SE3 T_prevKf_cur = lastKfPoseBase_.inverse() * T_world_base_;
    bool closed = backend_.addKeyframe(depth.stampSec, T_world_base_, T_prevKf_cur, cur.keypoints);
    if (closed) {
      T_world_base_ = backend_.currentRobotPose();
      loopJustClosed_ = true;
    }
    lastKfPoseBase_ = T_world_base_;
    backend_.fuseFrame(cur, T_world_base_ * T_base_cam_);
    refFrame_ = std::move(cur);
  } else {
    backend_.setCurrentPose(T_world_base_);
    // Fuse intermediate frames too so voxel weights build >= 2 rapidly for crisp rendering
    backend_.fuseFrame(cur, T_world_base_ * T_base_cam_);
  }
}

VslamStats VslamEngine::getStats() const {
  std::lock_guard<std::mutex> lock(mutex_);
  VslamStats s;
  s.status = status_;
  s.fps = smoothedFps_;
  s.voxelCount = static_cast<int>(backend_.totalVoxels());
  s.keyframeCount = static_cast<int>(backend_.keyframes().size());
  s.loopCount = backend_.loopCount();
  s.visualInliers = lastVisualInliers_;
  s.icpInliers = lastIcpInliers_;
  s.x = T_world_base_.t.x;
  s.y = T_world_base_.t.y;
  s.z = T_world_base_.t.z;
  float r = 0, p = 0, y = 0;
  rpyFromRotation(T_world_base_.R, r, p, y);
  s.yaw = y;
  s.loopJustClosed = loopJustClosed_;
  return s;
}

bool VslamEngine::getRenderSnapshotIfChanged(uint64_t lastVersion, RenderSnapshot& out) const {
  std::lock_guard<std::mutex> lock(mutex_);
  if (backend_.mapVersion() == lastVersion) {
    // Still update live robot pose if needed via full extraction only when map changed;
    // callers can also read pose from stats, or trigger extract on pose movement.
    return false;
  }
  backend_.extractRenderSnapshot(out, 2);
  return true;
}

void VslamEngine::getRenderSnapshot(RenderSnapshot& out) const {
  std::lock_guard<std::mutex> lock(mutex_);
  backend_.extractRenderSnapshot(out, 2);
}

bool VslamEngine::saveMap(const std::string& path) const {
  std::lock_guard<std::mutex> lock(mutex_);
  return backend_.saveMapBinary(path);
}

bool VslamEngine::loadMap(const std::string& path) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!backend_.loadMapBinary(path)) return false;
  T_world_base_ = backend_.currentRobotPose();
  lastKfPoseBase_ = T_world_base_;
  hasInitialized_ = !backend_.keyframes().empty();
  return true;
}

bool VslamEngine::exportPly(const std::string& path) const {
  std::lock_guard<std::mutex> lock(mutex_);
  return backend_.exportPly(path, 2);
}

}  // namespace vslam
