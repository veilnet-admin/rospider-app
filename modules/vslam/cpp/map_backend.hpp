#pragma once

#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

#include "frontend.hpp"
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
  SE3 T_from_to = SE3::identity();  // measured relative pose of `to` in `from`'s frame
  float infoTrans = 100.0f;
  float infoRot = 100.0f;
  bool isLoop = false;
};

struct Keyframe {
  int id = 0;
  double stampSec = 0.0;
  SE3 T_world_base = SE3::identity();
  SE3 T_world_cam = SE3::identity();
  int submapIdx = 0;
  std::vector<Keypoint3D> keypoints;
};

struct Submap {
  int anchorKfIdx = 0;
  SE3 T_world_submap = SE3::identity();
  std::unordered_map<VoxelKey, Voxel, VoxelKeyHash> voxels;
};

struct RenderSnapshot {
  uint64_t version = 0;
  std::vector<float> positions;   // x, y, z * numPoints (world frame, Z up)
  std::vector<uint8_t> colors;    // r, g, b, a * numPoints
  std::vector<float> trajectory;  // x, y, z * numKeyframes
  std::vector<float> loopLines;   // x0,y0,z0, x1,y1,z1 * numLoops
  SE3 robotPose = SE3::identity();
  SE3 cameraPose = SE3::identity();
  int numVoxels = 0;
  int numKeyframes = 0;
  int numLoops = 0;
};

class MapBackend {
 public:
  explicit MapBackend(float voxelSizeM = 0.025f, size_t maxVoxels = 400000);

  void reset();
  void setCameraExtrinsic(const SE3& T_base_cam);

  // Check if a new keyframe should be inserted given the current robot pose in world frame.
  bool shouldInsertKeyframe(const SE3& T_world_base) const;

  // Insert a new keyframe, run loop closure detection + pose-graph optimization if triggered.
  // Returns true if a new loop closure was detected and optimized.
  bool addKeyframe(
      double stampSec,
      const SE3& T_world_base,
      const SE3& T_prev_cur_base,
      const std::vector<Keypoint3D>& keypoints);

  // Fuse an RGB-D frame into the active submap using its world camera pose.
  void fuseFrame(const RgbdFrame& frame, const SE3& T_world_cam);

  // Run 6-DOF SE(3) pose-graph optimization over all keyframes & edges, then update all submap transforms.
  // Exposed publicly for deterministic unit testing as well as internal loop closure.
  void optimizePoseGraph(int iterations = 12);

  // Manually add a loop closure edge (useful for unit tests and external verification).
  void addLoopEdge(int fromKf, int toKf, const SE3& T_from_to_base);

  // Update live robot pose without inserting a keyframe.
  void setCurrentPose(const SE3& T_world_base);

  // Pack current 3D map, trajectory, loops, and live robot pose for GLES rendering.
  void extractRenderSnapshot(RenderSnapshot& out, uint16_t minWeight = 2) const;

  // Save/load binary map file on tablet storage, and export binary little-endian .PLY point cloud.
  bool saveMapBinary(const std::string& path) const;
  bool loadMapBinary(const std::string& path);
  bool exportPly(const std::string& path, uint16_t minWeight = 2) const;

  const std::vector<Keyframe>& keyframes() const { return keyframes_; }
  const std::vector<PoseGraphEdge>& edges() const { return edges_; }
  size_t totalVoxels() const;
  int loopCount() const { return loopCount_; }
  uint64_t mapVersion() const { return version_; }
  SE3 currentRobotPose() const { return currentBasePose_; }

 private:
  bool tryDetectLoopClosure(int curKfIdx);
  void syncSubmapPoses();

  float voxelSizeM_;
  float invVoxelSize_;
  size_t maxVoxels_;
  SE3 T_base_cam_ = SE3::identity();
  SE3 currentBasePose_ = SE3::identity();

  std::vector<Keyframe> keyframes_;
  std::vector<PoseGraphEdge> edges_;
  std::vector<Submap> submaps_;
  int loopCount_ = 0;
  uint64_t version_ = 0;
};

}  // namespace vslam
