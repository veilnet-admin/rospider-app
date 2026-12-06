#include "vslam_engine.hpp"

#include <algorithm>
#include <cmath>

namespace vslam {
namespace {

constexpr size_t kMaxImageQueue = 4;
constexpr size_t kMaxSensorBuffer = 120;
constexpr size_t kMaxScanBuffer = 32;
constexpr double kMaxPairDeltaSec = 0.065;
constexpr double kMaxScanDeltaSec = 0.15;

template <typename T>
const T* findNearestSample(const std::deque<T>& buf, double stampSec, double maxDiffSec) {
  if (buf.empty()) return nullptr;
  size_t best = 0;
  double bestDiff = std::abs(buf[0].stampSec - stampSec);
  for (size_t i = 1; i < buf.size(); ++i) {
    double d = std::abs(buf[i].stampSec - stampSec);
    if (d < bestDiff) {
      bestDiff = d;
      best = i;
    }
  }
  return (bestDiff <= maxDiffSec) ? &buf[best] : nullptr;
}

}  // namespace

VslamEngine::VslamEngine() : backend_(0.025f, MapBackend::kDefaultMaxVoxels) {}

void VslamEngine::publishStatsLocked() {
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

  std::lock_guard<std::mutex> slock(statsMutex_);
  cachedStats_ = s;
}

void VslamEngine::configure(const VslamConfig& cfg) {
  {
    std::lock_guard<std::mutex> tlock(topicsMutex_);
    topics_ = cfg.topics;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  cfg_ = cfg;
  if (!std::isfinite(cfg_.minDepthM) || cfg_.minDepthM < 0.05f) cfg_.minDepthM = 0.15f;
  if (!std::isfinite(cfg_.maxDepthM) || cfg_.maxDepthM <= cfg_.minDepthM) cfg_.maxDepthM = 4.0f;
  if (!std::isfinite(cfg_.minLidarM) || cfg_.minLidarM < 0.05f) cfg_.minLidarM = 0.15f;
  if (!std::isfinite(cfg_.maxLidarM) || cfg_.maxLidarM <= cfg_.minLidarM) cfg_.maxLidarM = 10.0f;
  if (cfg.defaultIntrinsics.fx > 1.0f && cfg.defaultIntrinsics.fy > 1.0f) {
    fullK_ = cfg.defaultIntrinsics;
  }
  if (std::isfinite(cfg.camX) && std::isfinite(cfg.camY) && std::isfinite(cfg.camZ) &&
      std::isfinite(cfg.camRoll) && std::isfinite(cfg.camPitch) && std::isfinite(cfg.camYaw)) {
    T_base_cam_ = SE3::opticalToBaseLink(cfg.camX, cfg.camY, cfg.camZ, cfg.camRoll, cfg.camPitch, cfg.camYaw);
  }
  if (std::isfinite(cfg.lidarX) && std::isfinite(cfg.lidarY) && std::isfinite(cfg.lidarZ) &&
      std::isfinite(cfg.lidarRoll) && std::isfinite(cfg.lidarPitch) && std::isfinite(cfg.lidarYaw)) {
    T_base_lidar_ = {rotationFromRPY(cfg.lidarRoll, cfg.lidarPitch, cfg.lidarYaw),
                     Vec3f{cfg.lidarX, cfg.lidarY, cfg.lidarZ}};
  }
  if (backend_.keyframes().empty() && backend_.totalVoxels() == 0) {
    backend_.setVoxelConfig(cfg_.voxelSizeM, static_cast<size_t>(std::max(1000, cfg_.maxVoxels)));
  }
  backend_.setCameraExtrinsic(T_base_cam_);

  // Reset transient stream queues/tracking scratch without destroying an already-loaded map
  rgbQueue_.clear();
  depthQueue_.clear();
  odomBuffer_.clear();
  imuBuffer_.clear();
  scanBuffer_.clear();
  hasRefFrame_ = false;
  hasPrevOdom_ = false;
  hasLatestScan_ = false;
  latestScan_.pts.clear();
  ++lidarSeq_;
  if (!backend_.keyframes().empty()) {
    backend_.buildLocalLidarMap(refLidarMap_, backend_.currentRobotPose(), 6);
  } else {
    refLidarMap_.clear();
  }
  lastFrameDeltaBase_ = SE3::identity();
  lastFrameStamp_ = 0.0;
  smoothedFps_ = 0.0f;
  lastVisualInliers_ = 0;
  lastIcpInliers_ = 0;
  stationaryFrames_ = 0;
  status_ = running_ ? TrackingStatus::Idle : TrackingStatus::Paused;
  publishStatsLocked();
}

void VslamEngine::start() {
  std::lock_guard<std::mutex> lock(mutex_);
  running_ = true;
  status_ = hasRefFrame_ ? TrackingStatus::Tracking : TrackingStatus::Idle;
  publishStatsLocked();
}

void VslamEngine::pause() {
  std::lock_guard<std::mutex> lock(mutex_);
  running_ = false;
  rgbQueue_.clear();
  depthQueue_.clear();
  smoothedFps_ = 0.0f;
  status_ = TrackingStatus::Paused;
  publishStatsLocked();
}

void VslamEngine::reset() {
  std::lock_guard<std::mutex> lock(mutex_);
  backend_.reset();
  backend_.setVoxelConfig(cfg_.voxelSizeM, static_cast<size_t>(std::max(1000, cfg_.maxVoxels)));
  rgbQueue_.clear();
  depthQueue_.clear();
  odomBuffer_.clear();
  imuBuffer_.clear();
  scanBuffer_.clear();
  refFrame_ = RgbdFrame{};
  refLidarMap_.clear();
  latestScan_ = LidarScan2D{};
  hasLatestScan_ = false;
  ++lidarSeq_;
  hasRefFrame_ = false;
  hasPrevOdom_ = false;
  T_world_base_ = SE3::identity();
  lastKfPoseBase_ = SE3::identity();
  lastFrameDeltaBase_ = SE3::identity();
  lastFrameStamp_ = 0.0;
  smoothedFps_ = 0.0f;
  lastVisualInliers_ = 0;
  lastIcpInliers_ = 0;
  stationaryFrames_ = 0;
  status_ = running_ ? TrackingStatus::Idle : TrackingStatus::Paused;
  publishStatsLocked();
}

void VslamEngine::ingestCbor(const uint8_t* data, size_t len) {
  TopicNames topicsCopy;
  {
    std::lock_guard<std::mutex> tlock(topicsMutex_);
    topicsCopy = topics_;
  }
  ParsedMessage msg;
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
    case ParsedTopicKind::LaserScan:
      ingestLaserScan(msg.scan);
      break;
    default:
      break;
  }
}

void VslamEngine::ingestJson(const std::string& json) {
  TopicNames topicsCopy;
  {
    std::lock_guard<std::mutex> tlock(topicsMutex_);
    topicsCopy = topics_;
  }
  ParsedMessage msg;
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
    case ParsedTopicKind::LaserScan:
      ingestLaserScan(msg.scan);
      break;
    default:
      break;
  }
}

void VslamEngine::ingestOdom(const RosOdometry& odom) {
  if (!odom.pose.isFinite()) return;
  std::lock_guard<std::mutex> lock(mutex_);
  odomBuffer_.push_back(odom);
  while (odomBuffer_.size() > kMaxSensorBuffer) odomBuffer_.pop_front();
}

void VslamEngine::ingestImu(const RosImu& imu) {
  if (!imu.orientation.isFinite()) return;
  std::lock_guard<std::mutex> lock(mutex_);
  imuBuffer_.push_back(imu);
  while (imuBuffer_.size() > kMaxSensorBuffer) imuBuffer_.pop_front();
}

void VslamEngine::ingestLaserScan(const RosLaserScan& scan) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!running_) return;
  LidarScan2D parsed;
  if (!buildLidarScan2D(scan, T_base_lidar_, cfg_.minLidarM, cfg_.maxLidarM, parsed)) return;
  latestScan_ = parsed;
  hasLatestScan_ = true;
  ++lidarSeq_;
  scanBuffer_.push_back(std::move(parsed));
  while (scanBuffer_.size() > kMaxScanBuffer) scanBuffer_.pop_front();
}

void VslamEngine::ingestCameraInfo(const RosCameraInfo& info) {
  if (!std::isfinite(info.fx) || !std::isfinite(info.fy) || info.fx <= 1.0f || info.fy <= 1.0f ||
      info.width == 0 || info.height == 0) {
    return;
  }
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

  // Prefer the newest pair with minimal timestamp skew (strict `<` keeps newest on ties).
  int bestR = -1, bestD = -1;
  double bestSkew = kMaxPairDeltaSec;
  for (int d = static_cast<int>(depthQueue_.size()) - 1; d >= 0; --d) {
    for (int r = static_cast<int>(rgbQueue_.size()) - 1; r >= 0; --r) {
      double skew = std::abs(depthQueue_[d].stampSec - rgbQueue_[r].stampSec);
      if (skew <= kMaxPairDeltaSec && (bestR < 0 || skew < bestSkew)) {
        bestSkew = skew;
        bestR = r;
        bestD = d;
        if (skew < 0.002) break;
      }
    }
    if (bestR >= 0 && bestSkew < 0.002) break;
  }

  if (bestR < 0 || bestD < 0) return;

  RosImage rgb = std::move(rgbQueue_[bestR]);
  RosImage depth = std::move(depthQueue_[bestD]);
  rgbQueue_.erase(rgbQueue_.begin(), rgbQueue_.begin() + bestR + 1);
  depthQueue_.erase(depthQueue_.begin(), depthQueue_.begin() + bestD + 1);

  processPairLocked(rgb, depth);
}

bool VslamEngine::lookupOdomPoseLocked(double stampSec, SE3& out) const {
  const auto* sample = findNearestSample(odomBuffer_, stampSec, 0.5);
  if (!sample) return false;
  out = sample->pose;
  return true;
}

bool VslamEngine::lookupImuAttitudeLocked(double stampSec, float& roll, float& pitch) const {
  const auto* sample = findNearestSample(imuBuffer_, stampSec, 0.5);
  if (!sample) return false;
  // Ignore all-zero ROS convention meaning "orientation not provided"
  if (sample->orientation.normSq() < 1e-4f) return false;
  float yaw = 0.0f;
  rpyFromRotation(sample->orientation.toMat3(), roll, pitch, yaw);
  return std::isfinite(roll) && std::isfinite(pitch);
}

bool VslamEngine::integrateImuYawDeltaLocked(double t0, double t1, float& outDyaw) const {
  outDyaw = 0.0f;
  const double span = t1 - t0;
  if (span <= 0.0 || span > 1.0 || imuBuffer_.empty()) return false;

  double acc = 0.0;
  double covered = 0.0;
  double prevT = t0;
  for (const auto& s : imuBuffer_) {
    if (!s.hasGyro || !std::isfinite(s.gyroZ) || std::abs(s.gyroZ) > 15.0f) continue;
    if (s.stampSec <= t0) {
      prevT = s.stampSec;
      continue;
    }
    // Stop if sample is too far past t1 to meaningfully bracket [t0, t1]
    if (s.stampSec > t1 + 0.15) break;
    double endT = std::min(s.stampSec, t1);
    double startT = std::max(prevT, t0);
    double dt = endT - startT;
    if (dt > 0.0 && dt <= 0.15) {
      float gz = (std::abs(s.gyroZ) < 0.003f) ? 0.0f : s.gyroZ;
      acc += static_cast<double>(gz) * dt;
      covered += dt;
    }
    prevT = s.stampSec;
    if (s.stampSec >= t1) break;
  }
  if (covered < 0.70 * span || !std::isfinite(acc)) return false;
  outDyaw = static_cast<float>(acc);
  return true;
}

bool VslamEngine::lookupLidarScanLocked(double stampSec, LidarScan2D& out) const {
  const auto* sample = findNearestSample(scanBuffer_, stampSec, kMaxScanDeltaSec);
  if (!sample) return false;
  out = *sample;
  return true;
}

void VslamEngine::processPairLocked(const RosImage& rgb, const RosImage& depth) {
  if (rgb.width != depth.width || rgb.height != depth.height) return;
  if (rgb.width == 0 || rgb.height == 0 || rgb.width > 8192 || rgb.height > 8192) return;
  if (rgb.encoding != "bgr8" && rgb.encoding != "rgb8") return;
  if (depth.encoding != "mono16" && depth.encoding != "16UC1") return;

  const uint64_t minRgbStep = static_cast<uint64_t>(rgb.width) * 3ULL;
  const uint64_t minDepthStep = static_cast<uint64_t>(depth.width) * 2ULL;
  const uint32_t rgbStep = (rgb.step >= minRgbStep) ? rgb.step : static_cast<uint32_t>(minRgbStep);
  const uint32_t depthStep = (depth.step >= minDepthStep) ? depth.step : static_cast<uint32_t>(minDepthStep);
  if (rgb.data.size() < static_cast<uint64_t>(rgbStep) * rgb.height ||
      depth.data.size() < static_cast<uint64_t>(depthStep) * depth.height) {
    return;
  }

  bool isBgr = (rgb.encoding == "bgr8");
  if (!buildRgbdFrame(
          depth.stampSec,
          rgb.data.data(),
          rgbStep,
          static_cast<int>(rgb.width),
          static_cast<int>(rgb.height),
          isBgr,
          depth.data.data(),
          depthStep,
          fullK_,
          cfg_.minDepthM,
          cfg_.maxDepthM,
          curFrameScratch_)) {
    return;
  }

  const double prevFrameStamp = lastFrameStamp_;
  if (lastFrameStamp_ > 0.0 && depth.stampSec > lastFrameStamp_) {
    double dt = depth.stampSec - lastFrameStamp_;
    if (dt > 0.005 && dt < 2.0) {
      float instFps = static_cast<float>(1.0 / dt);
      smoothedFps_ = (smoothedFps_ <= 0.1f) ? instFps : (0.75f * smoothedFps_ + 0.25f * instFps);
    }
  }
  lastFrameStamp_ = depth.stampSec;

  SE3 odomNow = SE3::identity();
  bool hasOdomNow = lookupOdomPoseLocked(depth.stampSec, odomNow);
  LidarScan2D curLidar;
  bool hasLidar = lookupLidarScanLocked(depth.stampSec, curLidar);

  if (!hasRefFrame_) {
    if (backend_.keyframes().empty()) {
      T_world_base_ = SE3::identity();
      float imuRoll = 0.0f, imuPitch = 0.0f;
      if (lookupImuAttitudeLocked(depth.stampSec, imuRoll, imuPitch)) {
        T_world_base_.R = rotationFromRPY(imuRoll, imuPitch, 0.0f);
      }
      lastKfPoseBase_ = T_world_base_;
      std::vector<LidarPoint2D> kfLidar;
      if (hasLidar) downsampleScanForKeyframe(curLidar, kfLidar, 180);
      backend_.addKeyframe(depth.stampSec, T_world_base_, SE3::identity(), curFrameScratch_.keypoints, kfLidar);
      backend_.buildLocalLidarMap(refLidarMap_, lastKfPoseBase_, 6);
      backend_.fuseFrame(curFrameScratch_, T_world_base_ * T_base_cam_);
    } else {
      // Resuming after loadMap(): anchor new reference frame at the loaded map's current pose
      T_world_base_ = backend_.currentRobotPose();
      lastKfPoseBase_ = T_world_base_;
      backend_.buildLocalLidarMap(refLidarMap_, lastKfPoseBase_, 6);
    }
    if (hasOdomNow) {
      prevOdomPose_ = odomNow;
      hasPrevOdom_ = true;
    }
    std::swap(refFrame_, curFrameScratch_);
    hasRefFrame_ = true;
    status_ = TrackingStatus::Tracking;
    publishStatsLocked();
    return;
  }

  SE3 deltaBasePrior = lastFrameDeltaBase_;
  if (hasOdomNow && hasPrevOdom_) {
    deltaBasePrior = prevOdomPose_.inverse() * odomNow;
    prevOdomPose_ = odomNow;
  } else if (hasOdomNow) {
    prevOdomPose_ = odomNow;
    hasPrevOdom_ = true;
  }

  // Fuse IMU gyro yaw rate into motion prior (zero wheel-slip rotation estimate)
  float gyroDyaw = 0.0f;
  if (prevFrameStamp > 0.0 && integrateImuYawDeltaLocked(prevFrameStamp, depth.stampSec, gyroDyaw)) {
    float dr = 0, dp = 0, dy = 0;
    rpyFromRotation(deltaBasePrior.R, dr, dp, dy);
    deltaBasePrior.R = rotationFromRPY(dr, dp, gyroDyaw);
  }

  SE3 T_ref_cur_base_prior = (lastKfPoseBase_.inverse() * T_world_base_) * deltaBasePrior;
  SE3 T_ref_cur_cam_prior = T_base_cam_.inverse() * T_ref_cur_base_prior * T_base_cam_;

  TrackingResult tr = trackFrameToReference(refFrame_, curFrameScratch_, T_ref_cur_cam_prior);
  lastVisualInliers_ = tr.visualInliers;
  lastIcpInliers_ = tr.icpInliers;

  SE3 T_ref_cur_base = T_base_cam_ * tr.T_ref_cur * T_base_cam_.inverse();
  const bool rgbdOk = (tr.usedVisual || tr.usedIcp);

  // Fuse 2D LiDAR scan-to-local-map alignment for planar (x, y, yaw) stability
  bool lidarOk = false;
  if (hasLidar && refLidarMap_.size() >= 16) {
    // Only initialize LiDAR ICP from RGB-D when visual features locked; otherwise use odom+gyro prior
    // so a blank-wall RGB-D ICP slide cannot pull LiDAR outside its convergence basin.
    const SE3& lidarInit = tr.usedVisual ? T_ref_cur_base : T_ref_cur_base_prior;
    float ir = 0, ip = 0, iy = 0;
    rpyFromRotation(lidarInit.R, ir, ip, iy);

    LidarMatchResult lres;
    if (matchScanToReference2D(refLidarMap_, curLidar, lidarInit.t.x, lidarInit.t.y, iy, 0.45f, 10, lres)) {
      float pr = 0, pp = 0, py = 0;
      rpyFromRotation(T_ref_cur_base_prior.R, pr, pp, py);
      float priorDist = std::hypot(lres.dx - T_ref_cur_base_prior.t.x, lres.dy - T_ref_cur_base_prior.t.y);
      float priorYawDiff = std::abs(wrapAngleDiff(lres.dyaw, py));
      if (priorDist < 0.65f && priorYawDiff < 0.85f) {
        lidarOk = true;
        if (!rgbdOk) {
          T_ref_cur_base.t = {lres.dx, lres.dy, T_ref_cur_base_prior.t.z};
          T_ref_cur_base.R = rotationFromRPY(pr, pp, lres.dyaw);
        } else {
          float rr = 0, rp = 0, ry = 0;
          rpyFromRotation(T_ref_cur_base.R, rr, rp, ry);
          float disagreePos = std::hypot(lres.dx - T_ref_cur_base.t.x, lres.dy - T_ref_cur_base.t.y);
          float disagreeYaw = std::abs(wrapAngleDiff(lres.dyaw, ry));
          float wLidar = tr.usedVisual ? 0.55f : 0.75f;
          if (!tr.usedVisual && (disagreePos > 0.15f || disagreeYaw > 0.20f)) {
            wLidar = 0.90f;  // RGB-D ICP slid on blank/planar wall; trust 360° LiDAR
          }
          T_ref_cur_base.t.x += wLidar * (lres.dx - T_ref_cur_base.t.x);
          T_ref_cur_base.t.y += wLidar * (lres.dy - T_ref_cur_base.t.y);
          float fusedYaw = ry + wLidar * wrapAngleDiff(lres.dyaw, ry);
          T_ref_cur_base.R = rotationFromRPY(rr, rp, fusedYaw);
        }
      }
    }
  } else if (hasLidar && refLidarMap_.empty()) {
    // First LiDAR arrived after RGB-D init: transform scan into lastKfPoseBase_ frame before seeding
    std::vector<LidarPoint2D> down;
    downsampleScanForKeyframe(curLidar, down, 180);
    float r = 0, p = 0, yaw = 0;
    rpyFromRotation(T_ref_cur_base.R, r, p, yaw);
    float c = std::cos(yaw), s = std::sin(yaw);
    refLidarMap_.reserve(down.size());
    for (const auto& pt : down) {
      LidarPoint2D q;
      q.x = c * pt.x - s * pt.y + T_ref_cur_base.t.x;
      q.y = s * pt.x + c * pt.y + T_ref_cur_base.t.y;
      q.nx = c * pt.nx - s * pt.ny;
      q.ny = s * pt.nx + c * pt.ny;
      refLidarMap_.push_back(q);
    }
  }

  SE3 newWorldBase = lastKfPoseBase_ * T_ref_cur_base;

  float imuRoll = 0.0f, imuPitch = 0.0f;
  if (lookupImuAttitudeLocked(depth.stampSec, imuRoll, imuPitch)) {
    float r = 0, p = 0, y = 0;
    rpyFromRotation(newWorldBase.R, r, p, y);
    float blendedR = r + 0.2f * wrapAngleDiff(imuRoll, r);
    float blendedP = p + 0.2f * wrapAngleDiff(imuPitch, p);
    newWorldBase.R = rotationFromRPY(blendedR, blendedP, y);
  }
  newWorldBase.t.z *= 0.92f;

  lastFrameDeltaBase_ = T_world_base_.inverse() * newWorldBase;
  T_world_base_ = newWorldBase;
  const bool trackedWell = (rgbdOk || lidarOk);
  status_ = trackedWell ? TrackingStatus::Tracking : TrackingStatus::OdomFallback;

  const float stepDist = lastFrameDeltaBase_.t.norm();
  const float stepRot = logSO3(lastFrameDeltaBase_.R).norm();
  const bool poorAlign = (rgbdOk && tr.rmseM > 0.045f && !lidarOk);
  bool shouldFuse = trackedWell && !(stepRot > 0.18f || stepDist > 0.35f) && !poorAlign;
  if (stepDist < 0.015f && stepRot < 0.018f) {
    ++stationaryFrames_;
    if (stationaryFrames_ > 3 && (stationaryFrames_ % 4) != 0) shouldFuse = false;
  } else {
    stationaryFrames_ = 0;
  }

  if (backend_.shouldInsertKeyframe(T_world_base_)) {
    SE3 T_prevKf_cur = lastKfPoseBase_.inverse() * T_world_base_;
    std::vector<LidarPoint2D> kfLidar;
    if (hasLidar) downsampleScanForKeyframe(curLidar, kfLidar, 180);
    bool closed = backend_.addKeyframe(
        depth.stampSec, T_world_base_, T_prevKf_cur, curFrameScratch_.keypoints, kfLidar);
    if (closed) {
      T_world_base_ = backend_.currentRobotPose();
    }
    lastKfPoseBase_ = T_world_base_;
    if (hasLidar || !refLidarMap_.empty()) {
      backend_.buildLocalLidarMap(refLidarMap_, lastKfPoseBase_, 6);
    }
    const bool shouldFuseKf = trackedWell && !(stepRot > 0.25f || stepDist > 0.45f) && !poorAlign;
    if (shouldFuseKf) {
      backend_.fuseFrame(curFrameScratch_, T_world_base_ * T_base_cam_);
    }
    std::swap(refFrame_, curFrameScratch_);
  } else {
    backend_.setCurrentPose(T_world_base_);
    if (shouldFuse) {
      backend_.fuseFrame(curFrameScratch_, T_world_base_ * T_base_cam_);
    }
  }
  publishStatsLocked();
}

VslamStats VslamEngine::getStats() const {
  std::lock_guard<std::mutex> slock(statsMutex_);
  return cachedStats_;
}

void VslamEngine::fillLidarRingLocked(RenderSnapshot& out) const {
  out.lidarRing.clear();
  if (!hasLatestScan_ || latestScan_.pts.empty() || !T_world_base_.isFinite()) return;
  out.lidarRing.reserve(latestScan_.pts.size() * 3);
  for (const auto& pt : latestScan_.pts) {
    Vec3f pw = T_world_base_.transform({pt.x, pt.y, latestScan_.zHeight});
    if (!pw.isFinite()) continue;
    out.lidarRing.push_back(pw.x);
    out.lidarRing.push_back(pw.y);
    out.lidarRing.push_back(pw.z);
  }
}

bool VslamEngine::getRenderSnapshotIfChanged(uint64_t lastVersion, RenderSnapshot& out) const {
  std::lock_guard<std::mutex> lock(mutex_);
  uint64_t curVer = backend_.mapVersion() + lidarSeq_;
  if (curVer == lastVersion) return false;
  backend_.extractRenderSnapshot(out, 2);
  out.version = curVer;
  fillLidarRingLocked(out);
  return true;
}

bool VslamEngine::getIncrementalRenderSnapshotIfChanged(
    uint64_t lastVersion, uint64_t lastStaticVersion, RenderSnapshot& out) const {
  std::lock_guard<std::mutex> lock(mutex_);
  uint64_t curVer = backend_.mapVersion() + lidarSeq_;
  if (curVer == lastVersion && backend_.staticMapVersion() == lastStaticVersion) {
    return false;
  }
  backend_.extractIncrementalRenderSnapshot(lastStaticVersion, out, 2);
  out.version = curVer;
  fillLidarRingLocked(out);
  return true;
}

void VslamEngine::getRenderSnapshot(RenderSnapshot& out) const {
  std::lock_guard<std::mutex> lock(mutex_);
  backend_.extractRenderSnapshot(out, 2);
  out.version = backend_.mapVersion() + lidarSeq_;
  fillLidarRingLocked(out);
}

bool VslamEngine::saveMap(const std::string& path) const {
  std::lock_guard<std::mutex> lock(mutex_);
  return backend_.saveMapBinary(path);
}

bool VslamEngine::loadMap(const std::string& path) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!backend_.loadMapBinary(path)) return false;
  rgbQueue_.clear();
  depthQueue_.clear();
  odomBuffer_.clear();
  imuBuffer_.clear();
  scanBuffer_.clear();
  refFrame_ = RgbdFrame{};
  latestScan_ = LidarScan2D{};
  hasLatestScan_ = false;
  ++lidarSeq_;
  hasRefFrame_ = false;
  hasPrevOdom_ = false;
  T_world_base_ = backend_.currentRobotPose();
  lastKfPoseBase_ = T_world_base_;
  backend_.buildLocalLidarMap(refLidarMap_, lastKfPoseBase_, 6);
  lastFrameDeltaBase_ = SE3::identity();
  lastFrameStamp_ = 0.0;
  smoothedFps_ = 0.0f;
  lastVisualInliers_ = 0;
  lastIcpInliers_ = 0;
  stationaryFrames_ = 0;
  running_ = false;
  status_ = TrackingStatus::Paused;
  publishStatsLocked();
  return true;
}

bool VslamEngine::exportPly(const std::string& path) const {
  std::lock_guard<std::mutex> lock(mutex_);
  return backend_.exportPly(path, 2);
}

}  // namespace vslam
