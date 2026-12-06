#pragma once

#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

#include "frontend.hpp"
#include "lidar.hpp"
#include "math3d.hpp"

namespace vslam {

struct VoxelKey {
  int32_t x, y, z;
  bool operator==(const VoxelKey& o) const { return x == o.x && y == o.y && z == o.z; }
};

struct VoxelKeyHash {
  size_t operator()(const VoxelKey& k) const {
    uint64_t h = static_cast<uint64_t>(static_cast<uint32_t>(k.x)) * 73856093ULL;
    h ^= static_cast<uint64_t>(static_cast<uint32_t>(k.y)) * 19349663ULL;
    h ^= static_cast<uint64_t>(static_cast<uint32_t>(k.z)) * 83492791ULL;
    return static_cast<size_t>(h);
  }
};

struct Voxel {
  float x = 0.0f, y = 0.0f, z = 0.0f;
  float nx = 0.0f, ny = 0.0f, nz = 1.0f;
  float r = 0.0f, g = 0.0f, b = 0.0f;
  uint16_t weight = 0;
};

struct PoseGraphEdge {
  int fromIdx = 0;
  int toIdx = 0;
  SE3 T_from_to = SE3::identity();
  float infoTrans = 100.0f;
  float infoRot = 100.0f;
  bool isLoop = false;
};

struct Keyframe {
  double stampSec = 0.0;
  SE3 T_world_base = SE3::identity();
  std::vector<Keypoint3D> keypoints;
  std::vector<LidarPoint2D> lidarPts;
};

struct Submap {
  int anchorKfIdx = 0;
  SE3 T_world_submap = SE3::identity();
  std::unordered_map<VoxelKey, Voxel, VoxelKeyHash> voxels;
  Vec3f localMin{0.0f, 0.0f, 0.0f};
  Vec3f localMax{0.0f, 0.0f, 0.0f};
  bool hasBounds = false;
};

struct RenderSnapshot {
  uint64_t version = 1;
  uint64_t staticVersion = 1;
  bool hasStaticData = true;
  std::vector<float> staticPositions;  // x, y, z * numStaticVoxels (sealed submaps)
  std::vector<uint8_t> staticColors;   // r, g, b, a * numStaticVoxels
  std::vector<float> positions;        // x, y, z * numVoxels (active submap in split mode, or full cloud)
  std::vector<uint8_t> colors;         // r, g, b, a * numVoxels
  std::vector<float> trajectory;       // x, y, z * numKeyframes
  std::vector<float> loopLines;        // x0,y0,z0, x1,y1,z1 * numLoops
  std::vector<float> lidarRing;        // x, y, z * numLidarPts (world frame, Z up)
  SE3 robotPose = SE3::identity();
  int numStaticVoxels = 0;
  int numVoxels = 0;
  int numKeyframes = 0;
  int numLoops = 0;
};

class MapBackend {
 public:
  static constexpr size_t kDefaultMaxVoxels = 2000000;
  explicit MapBackend(float voxelSizeM = 0.025f, size_t maxVoxels = kDefaultMaxVoxels);

  void reset();
  void setVoxelConfig(float voxelSizeM, size_t maxVoxels);
  void setCameraExtrinsic(const SE3& T_base_cam);

  bool shouldInsertKeyframe(const SE3& T_world_base) const;

  // Insert a new keyframe, run loop closure detection (visual + 360° LiDAR) + pose-graph optimization if triggered.
  bool addKeyframe(
      double stampSec,
      const SE3& T_world_base,
      const SE3& T_prev_cur_base,
      const std::vector<Keypoint3D>& keypoints,
      const std::vector<LidarPoint2D>& lidarPts = {});

  // Build a local 2D LiDAR reference point cloud from recent keyframes transformed into `T_world_ref` frame.
  void buildLocalLidarMap(std::vector<LidarPoint2D>& out, const SE3& T_world_ref, int maxRecentKfs = 6) const;

  void fuseFrame(const RgbdFrame& frame, const SE3& T_world_cam);

  void optimizePoseGraph(int iterations = 12);
  void addLoopEdge(int fromKf, int toKf, const SE3& T_from_to_base);
  void setCurrentPose(const SE3& T_world_base);

  void extractRenderSnapshot(RenderSnapshot& out, uint16_t minWeight = 2) const;
  void extractIncrementalRenderSnapshot(uint64_t lastStaticVersion, RenderSnapshot& out, uint16_t minWeight = 2) const;

  bool saveMapBinary(const std::string& path) const;
  bool loadMapBinary(const std::string& path);
  bool exportPly(const std::string& path, uint16_t minWeight = 2) const;

  const std::vector<Keyframe>& keyframes() const { return keyframes_; }
  const std::vector<PoseGraphEdge>& edges() const { return edges_; }
  size_t totalVoxels() const;
  float voxelSizeM() const { return voxelSizeM_; }
  size_t maxVoxels() const { return maxVoxels_; }
  int loopCount() const { return loopCount_; }
  uint64_t mapVersion() const { return version_; }
  uint64_t staticMapVersion() const { return staticVersion_; }
  SE3 currentRobotPose() const { return currentBasePose_; }

 private:
  bool tryDetectLoopClosure(int curKfIdx);
  void syncSubmapPoses();
  void sealActiveSubmap();
  bool deduplicateAllSubmaps();
  size_t compactToMakeRoom();

  float initialVoxelSizeM_ = 0.025f;
  float voxelSizeM_ = 0.025f;
  float invVoxelSize_ = 40.0f;
  size_t maxVoxels_ = kDefaultMaxVoxels;
  SE3 T_base_cam_ = SE3::identity();
  SE3 currentBasePose_ = SE3::identity();

  std::vector<Keyframe> keyframes_;
  std::vector<PoseGraphEdge> edges_;
  std::vector<Submap> submaps_;
  int loopCount_ = 0;
  int lastLoopKfIdx_ = -1000;
  uint64_t version_ = 1;        // strictly monotonic, never resets to 0
  uint64_t staticVersion_ = 1;  // bumps only when sealed submaps change
};

}  // namespace vslam
