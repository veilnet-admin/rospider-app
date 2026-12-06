#pragma once

#include <cstddef>
#include <vector>

#include "cbor_ros.hpp"
#include "math3d.hpp"

namespace vslam {

struct LidarPoint2D {
  float x = 0.0f;   // base_footprint X forward (m)
  float y = 0.0f;   // base_footprint Y left (m)
  float nx = 0.0f;  // unit 2D surface normal pointing toward robot (0 if invalid)
  float ny = 0.0f;
};

struct LidarScan2D {
  double stampSec = 0.0;
  float zHeight = 0.16f;
  std::vector<LidarPoint2D> pts;
};

struct LidarMatchResult {
  float dx = 0.0f;
  float dy = 0.0f;
  float dyaw = 0.0f;
  int inliers = 0;
  float rmseM = 0.0f;
  float minTransEig = 0.0f;
  bool ok = false;
};

// Convert a raw ROS LaserScan into filtered base_footprint 2D points with local surface normals.
bool buildLidarScan2D(
    const RosLaserScan& raw,
    const SE3& T_base_lidar,
    float minRangeM,
    float maxRangeM,
    LidarScan2D& out);

// Uniformly downsample a 2D scan for compact keyframe storage / local map building.
void downsampleScanForKeyframe(
    const LidarScan2D& scan,
    std::vector<LidarPoint2D>& out,
    size_t maxPts = 180);

// Align `curScan` against `refPts` (both in their respective base_footprint frames) via
// Huber-weighted 2D point-to-line Gauss-Newton ICP, initialized at (initDx, initDy, initDyaw).
bool matchScanToReference2D(
    const std::vector<LidarPoint2D>& refPts,
    const LidarScan2D& curScan,
    float initDx,
    float initDy,
    float initDyaw,
    float maxCorrDistM,
    int maxIters,
    LidarMatchResult& out);

// Heading-invariant (0..360 deg) coarse-to-fine 2D LiDAR scan registration for loop closure.
bool matchScanLoopClosure360(
    const std::vector<LidarPoint2D>& candPts,
    const LidarScan2D& curScan,
    float initDx,
    float initDy,
    float initDyaw,
    LidarMatchResult& out);

}  // namespace vslam
