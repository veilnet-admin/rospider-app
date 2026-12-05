#include "map_backend.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <sstream>

namespace vslam {
namespace {

constexpr uint32_t kMapMagic = 0x4D565352u;  // "RSVM"
constexpr uint32_t kMapVersion = 1;
constexpr int kKeyframesPerSubmap = 6;
constexpr int kMinLoopGap = 10;
constexpr float kMaxLoopSearchDistM = 2.5f;

inline int32_t quantize(float v, float invSize) {
  return static_cast<int32_t>(std::floor(v * invSize));
}

}  // namespace

MapBackend::MapBackend(float voxelSizeM, size_t maxVoxels)
    : voxelSizeM_(voxelSizeM), invVoxelSize_(1.0f / voxelSizeM), maxVoxels_(maxVoxels) {}

void MapBackend::reset() {
  keyframes_.clear();
  edges_.clear();
  submaps_.clear();
  currentBasePose_ = SE3::identity();
  loopCount_ = 0;
  ++version_;
}

void MapBackend::setCameraExtrinsic(const SE3& T_base_cam) {
  T_base_cam_ = T_base_cam;
}

void MapBackend::setCurrentPose(const SE3& T_world_base) {
  currentBasePose_ = T_world_base;
}

bool MapBackend::shouldInsertKeyframe(const SE3& T_world_base) const {
  if (keyframes_.empty()) return true;
  const SE3& last = keyframes_.back().T_world_base;
  SE3 delta = last.inverse() * T_world_base;
  float dist = delta.t.norm();
  float angle = logSO3(delta.R).norm();
  return dist >= 0.18f || angle >= 0.21f;  // ~18 cm or ~12 deg
}

bool MapBackend::addKeyframe(
    double stampSec,
    const SE3& T_world_base,
    const SE3& T_prev_cur_base,
    const std::vector<Keypoint3D>& keypoints) {
  const int newIdx = static_cast<int>(keyframes_.size());
  Keyframe kf;
  kf.id = newIdx;
  kf.stampSec = stampSec;
  kf.T_world_base = T_world_base;
  kf.T_world_cam = T_world_base * T_base_cam_;
  kf.keypoints = keypoints;

  if (submaps_.empty() || (newIdx % kKeyframesPerSubmap) == 0) {
    Submap sm;
    sm.anchorKfIdx = newIdx;
    sm.T_world_submap = T_world_base;
    submaps_.push_back(std::move(sm));
  }
  kf.submapIdx = static_cast<int>(submaps_.size()) - 1;

  if (newIdx > 0) {
    PoseGraphEdge e;
    e.fromIdx = newIdx - 1;
    e.toIdx = newIdx;
    e.T_from_to = T_prev_cur_base;
    e.infoTrans = 100.0f;
    e.infoRot = 100.0f;
    e.isLoop = false;
    edges_.push_back(e);
  }

  keyframes_.push_back(std::move(kf));
  currentBasePose_ = T_world_base;
  ++version_;

  bool loopClosed = tryDetectLoopClosure(newIdx);
  if (loopClosed) {
    optimizePoseGraph(12);
    currentBasePose_ = keyframes_.back().T_world_base;
    ++version_;
  }
  return loopClosed;
}

void MapBackend::addLoopEdge(int fromKf, int toKf, const SE3& T_from_to_base) {
  if (fromKf < 0 || toKf < 0 || fromKf >= static_cast<int>(keyframes_.size()) ||
      toKf >= static_cast<int>(keyframes_.size()) || fromKf == toKf) {
    return;
  }
  PoseGraphEdge e;
  e.fromIdx = fromKf;
  e.toIdx = toKf;
  e.T_from_to = T_from_to_base;
  e.infoTrans = 200.0f;
  e.infoRot = 200.0f;
  e.isLoop = true;
  edges_.push_back(e);
  ++loopCount_;
  ++version_;
}

bool MapBackend::tryDetectLoopClosure(int curKfIdx) {
  if (curKfIdx < kMinLoopGap) return false;
  const Keyframe& cur = keyframes_[curKfIdx];
  if (cur.keypoints.size() < 20) return false;

  int bestCandidate = -1;
  SE3 bestT_cand_cur_cam = SE3::identity();
  int bestInliers = 0;

  for (int j = 0; j <= curKfIdx - kMinLoopGap; ++j) {
    const Keyframe& cand = keyframes_[j];
    if (cand.keypoints.size() < 20) continue;
    float dist = (cur.T_world_base.t - cand.T_world_base.t).norm();
    if (dist > kMaxLoopSearchDistM) continue;

    SE3 T_cand_cur_cam;
    int inliers = 0;
    float rmse = 0.0f;
    if (matchKeypointsRansac(cand.keypoints, cur.keypoints, 0.045f, 100, 15, T_cand_cur_cam, inliers, rmse)) {
      if (rmse < 0.045f && inliers > bestInliers) {
        // Convert camera relative pose to base_footprint relative pose
        SE3 T_cand_cur_base = T_base_cam_ * T_cand_cur_cam * T_base_cam_.inverse();
        // Plausibility check against odometry distance
        SE3 expected = cand.T_world_base.inverse() * cur.T_world_base;
        float posDiff = (T_cand_cur_base.t - expected.t).norm();
        if (posDiff < 1.8f) {
          bestInliers = inliers;
          bestCandidate = j;
          bestT_cand_cur_cam = T_cand_cur_base;
        }
      }
    }
  }

  if (bestCandidate < 0) return false;
  addLoopEdge(bestCandidate, curKfIdx, bestT_cand_cur_cam);
  return true;
}

void MapBackend::optimizePoseGraph(int iterations) {
  const int n = static_cast<int>(keyframes_.size());
  if (n < 2 || edges_.empty()) return;

  // Iterative 6-DOF SE(3) pose graph relaxation (Gauss-Newton on anchored poses 1..n-1).
  // For n <= 80 we solve the exact dense Cholesky system; for larger graphs we use damped
  // block-coordinate Gauss-Seidel (6x6 per node), keeping latency < 15 ms at any map size.
  const bool useDirect = (n <= 80);

  for (int iter = 0; iter < iterations; ++iter) {
    if (useDirect) {
      const int dim = (n - 1) * 6;
      std::vector<double> H(static_cast<size_t>(dim) * dim, 0.0);
      std::vector<double> b(dim, 0.0);

      for (const auto& e : edges_) {
        const SE3& Ti = keyframes_[e.fromIdx].T_world_base;
        const SE3& Tj = keyframes_[e.toIdx].T_world_base;
        // Error in frame of Tj: E = (Ti * T_ij)^-1 * Tj
        SE3 Tpred = Ti * e.T_from_to;
        SE3 E = Tpred.inverse() * Tj;
        auto err = E.log();

        // Approximate Jacobians in local tangent frames:
        // dE/dx_j = +I_6, dE/dx_i = -Ad(T_ij^-1) (using block rotation T_ij.R^T)
        Mat3f Rt = e.T_from_to.R.transpose();
        double Ji[6][6] = {{0}};
        for (int r = 0; r < 3; ++r) {
          for (int c = 0; c < 3; ++c) {
            Ji[r][c] = -Rt(r, c);
            Ji[r + 3][c + 3] = -Rt(r, c);
          }
        }
        // Translation coupling from rotating Ti around origin of Ti: -Rt * [t_ij]_x
        Vec3f tij = e.T_from_to.t;
        double skew[3][3] = {
            {0, -tij.z, tij.y},
            {tij.z, 0, -tij.x},
            {-tij.y, tij.x, 0},
        };
        for (int r = 0; r < 3; ++r) {
          for (int c = 0; c < 3; ++c) {
            double s = 0.0;
            for (int k = 0; k < 3; ++k) s += Rt(r, k) * skew[k][c];
            Ji[r][c + 3] = s;
          }
        }

        double W[6] = {e.infoTrans, e.infoTrans, e.infoTrans, e.infoRot, e.infoRot, e.infoRot};
        const int idxI = (e.fromIdx - 1) * 6;
        const int idxJ = (e.toIdx - 1) * 6;

        if (e.fromIdx > 0) {
          for (int r = 0; r < 6; ++r) {
            double gr = 0.0;
            for (int k = 0; k < 6; ++k) gr += Ji[k][r] * W[k] * err[k];
            b[idxI + r] -= gr;
            for (int c = 0; c < 6; ++c) {
              double hrc = 0.0;
              for (int k = 0; k < 6; ++k) hrc += Ji[k][r] * W[k] * Ji[k][c];
              H[static_cast<size_t>(idxI + r) * dim + (idxI + c)] += hrc;
            }
          }
        }
        if (e.toIdx > 0) {
          for (int r = 0; r < 6; ++r) {
            b[idxJ + r] -= W[r] * err[r];
            H[static_cast<size_t>(idxJ + r) * dim + (idxJ + r)] += W[r];
          }
        }
        if (e.fromIdx > 0 && e.toIdx > 0) {
          for (int r = 0; r < 6; ++r) {
            for (int c = 0; c < 6; ++c) {
              // H_ij = Ji^T * W * Jj (= Ji^T * W)
              double v = Ji[c][r] * W[c];
              H[static_cast<size_t>(idxI + r) * dim + (idxJ + c)] += v;
              H[static_cast<size_t>(idxJ + c) * dim + (idxI + r)] += v;
            }
          }
        }
      }

      for (int d = 0; d < dim; ++d) H[static_cast<size_t>(d) * dim + d] += 1e-2;
      std::vector<double> dx;
      if (!solveSPD(H, b, dx, dim)) break;

      double maxStep = 0.0;
      for (int i = 1; i < n; ++i) {
        int off = (i - 1) * 6;
        std::array<float, 6> xi = {
            static_cast<float>(dx[off + 0]), static_cast<float>(dx[off + 1]), static_cast<float>(dx[off + 2]),
            static_cast<float>(dx[off + 3]), static_cast<float>(dx[off + 4]), static_cast<float>(dx[off + 5]),
        };
        for (float v : xi) maxStep = std::max(maxStep, static_cast<double>(std::abs(v)));
        keyframes_[i].T_world_base = keyframes_[i].T_world_base * SE3::exp(xi);
        keyframes_[i].T_world_base.R = keyframes_[i].T_world_base.R.orthonormalized();
        keyframes_[i].T_world_cam = keyframes_[i].T_world_base * T_base_cam_;
      }
      if (maxStep < 1e-4) break;
    } else {
      // Scalable block Gauss-Seidel relaxation for large maps (> 80 keyframes)
      std::vector<std::vector<int>> incident(n);
      for (int ei = 0; ei < static_cast<int>(edges_.size()); ++ei) {
        incident[edges_[ei].fromIdx].push_back(ei);
        incident[edges_[ei].toIdx].push_back(ei);
      }
      double maxStep = 0.0;
      for (int i = 1; i < n; ++i) {
        std::array<double, 6> acc = {0, 0, 0, 0, 0, 0};
        double wT = 0.0, wR = 0.0;
        for (int ei : incident[i]) {
          const auto& e = edges_[ei];
          SE3 target = (e.toIdx == i)
                           ? (keyframes_[e.fromIdx].T_world_base * e.T_from_to)
                           : (keyframes_[e.toIdx].T_world_base * e.T_from_to.inverse());
          auto delta = (keyframes_[i].T_world_base.inverse() * target).log();
          for (int k = 0; k < 3; ++k) acc[k] += e.infoTrans * delta[k];
          for (int k = 3; k < 6; ++k) acc[k] += e.infoRot * delta[k];
          wT += e.infoTrans;
          wR += e.infoRot;
        }
        if (wT > 0.0 && wR > 0.0) {
          std::array<float, 6> xi = {
              static_cast<float>(acc[0] / wT), static_cast<float>(acc[1] / wT), static_cast<float>(acc[2] / wT),
              static_cast<float>(acc[3] / wR), static_cast<float>(acc[4] / wR), static_cast<float>(acc[5] / wR),
          };
          for (float v : xi) maxStep = std::max(maxStep, static_cast<double>(std::abs(v)));
          keyframes_[i].T_world_base = keyframes_[i].T_world_base * SE3::exp(xi);
          keyframes_[i].T_world_base.R = keyframes_[i].T_world_base.R.orthonormalized();
          keyframes_[i].T_world_cam = keyframes_[i].T_world_base * T_base_cam_;
        }
      }
      if (maxStep < 1e-4) break;
    }
  }

  syncSubmapPoses();
}

void MapBackend::syncSubmapPoses() {
  for (auto& sm : submaps_) {
    if (sm.anchorKfIdx >= 0 && sm.anchorKfIdx < static_cast<int>(keyframes_.size())) {
      sm.T_world_submap = keyframes_[sm.anchorKfIdx].T_world_base;
    }
  }
}

void MapBackend::fuseFrame(const RgbdFrame& frame, const SE3& T_world_cam) {
  if (submaps_.empty()) return;
  Submap& sm = submaps_.back();
  SE3 T_sm_cam = sm.T_world_submap.inverse() * T_world_cam;

  const size_t currentTotal = totalVoxels();
  const bool atCap = currentTotal >= maxVoxels_;

  // Stride 2 over 320x200 -> up to 16,000 depth pixels fused per frame in ~1.5 ms
  constexpr int kFuseStep = 2;
  constexpr uint16_t kMaxWeight = 24;

  for (int y = 2; y < frame.height - 2; y += kFuseStep) {
    for (int x = 2; x < frame.width - 2; x += kFuseStep) {
      const size_t idx = static_cast<size_t>(y) * frame.width + x;
      const float z = frame.depth[idx];
      if (z <= 0.0f) continue;

      Vec3f pSm = T_sm_cam.transform(frame.vertices[idx]);
      Vec3f nSm = T_sm_cam.R * frame.normals[idx];

      VoxelKey key{
          quantize(pSm.x, invVoxelSize_),
          quantize(pSm.y, invVoxelSize_),
          quantize(pSm.z, invVoxelSize_),
      };

      auto it = sm.voxels.find(key);
      if (it == sm.voxels.end()) {
        if (atCap) continue;
        Voxel v;
        v.x = pSm.x; v.y = pSm.y; v.z = pSm.z;
        v.nx = nSm.x; v.ny = nSm.y; v.nz = nSm.z;
        v.r = frame.rgb[idx * 3 + 0];
        v.g = frame.rgb[idx * 3 + 1];
        v.b = frame.rgb[idx * 3 + 2];
        v.weight = 1;
        sm.voxels.emplace(key, v);
      } else {
        Voxel& v = it->second;
        uint16_t nw = static_cast<uint16_t>(std::min<int>(kMaxWeight, v.weight + 1));
        float alpha = 1.0f / static_cast<float>(nw);
        v.x += (pSm.x - v.x) * alpha;
        v.y += (pSm.y - v.y) * alpha;
        v.z += (pSm.z - v.z) * alpha;
        if (nSm.normSq() > 0.5f) {
          v.nx += (nSm.x - v.nx) * alpha;
          v.ny += (nSm.y - v.ny) * alpha;
          v.nz += (nSm.z - v.nz) * alpha;
        }
        v.r += (frame.rgb[idx * 3 + 0] - v.r) * alpha;
        v.g += (frame.rgb[idx * 3 + 1] - v.g) * alpha;
        v.b += (frame.rgb[idx * 3 + 2] - v.b) * alpha;
        v.weight = nw;
      }
    }
  }
  ++version_;
}

size_t MapBackend::totalVoxels() const {
  size_t total = 0;
  for (const auto& sm : submaps_) total += sm.voxels.size();
  return total;
}

void MapBackend::extractRenderSnapshot(RenderSnapshot& out, uint16_t minWeight) const {
  out.version = version_;
  out.positions.clear();
  out.colors.clear();
  out.trajectory.clear();
  out.loopLines.clear();

  // If the map has very few observations yet (first frame), allow weight >= 1 so the user sees immediate feedback
  uint16_t effectiveMinWeight = (keyframes_.size() <= 1) ? 1 : minWeight;

  size_t est = totalVoxels();
  out.positions.reserve(est * 3);
  out.colors.reserve(est * 4);

  int count = 0;
  for (const auto& sm : submaps_) {
    const SE3& T = sm.T_world_submap;
    for (const auto& kv : sm.voxels) {
      const Voxel& v = kv.second;
      if (v.weight < effectiveMinWeight) continue;
      Vec3f pw = T.transform({v.x, v.y, v.z});
      out.positions.push_back(pw.x);
      out.positions.push_back(pw.y);
      out.positions.push_back(pw.z);
      out.colors.push_back(static_cast<uint8_t>(std::clamp(v.r, 0.0f, 255.0f)));
      out.colors.push_back(static_cast<uint8_t>(std::clamp(v.g, 0.0f, 255.0f)));
      out.colors.push_back(static_cast<uint8_t>(std::clamp(v.b, 0.0f, 255.0f)));
      out.colors.push_back(255);
      ++count;
    }
  }

  out.trajectory.reserve(keyframes_.size() * 3);
  for (const auto& kf : keyframes_) {
    out.trajectory.push_back(kf.T_world_base.t.x);
    out.trajectory.push_back(kf.T_world_base.t.y);
    out.trajectory.push_back(kf.T_world_base.t.z + 0.08f);
  }

  for (const auto& e : edges_) {
    if (!e.isLoop) continue;
    const Vec3f& a = keyframes_[e.fromIdx].T_world_base.t;
    const Vec3f& b = keyframes_[e.toIdx].T_world_base.t;
    out.loopLines.push_back(a.x); out.loopLines.push_back(a.y); out.loopLines.push_back(a.z + 0.10f);
    out.loopLines.push_back(b.x); out.loopLines.push_back(b.y); out.loopLines.push_back(b.z + 0.10f);
  }

  out.robotPose = currentBasePose_;
  out.cameraPose = currentBasePose_ * T_base_cam_;
  out.numVoxels = count;
  out.numKeyframes = static_cast<int>(keyframes_.size());
  out.numLoops = loopCount_;
}

bool MapBackend::saveMapBinary(const std::string& path) const {
  std::ofstream f(path, std::ios::binary | std::ios::trunc);
  if (!f.is_open()) return false;

  auto writeVal = [&](const auto& v) {
    f.write(reinterpret_cast<const char*>(&v), sizeof(v));
  };

  writeVal(kMapMagic);
  writeVal(kMapVersion);
  writeVal(voxelSizeM_);
  writeVal(loopCount_);

  uint32_t kfCount = static_cast<uint32_t>(keyframes_.size());
  writeVal(kfCount);
  for (const auto& kf : keyframes_) {
    writeVal(kf.id);
    writeVal(kf.stampSec);
    writeVal(kf.submapIdx);
    writeVal(kf.T_world_base);
  }

  uint32_t edgeCount = static_cast<uint32_t>(edges_.size());
  writeVal(edgeCount);
  for (const auto& e : edges_) {
    writeVal(e.fromIdx);
    writeVal(e.toIdx);
    writeVal(e.T_from_to);
    writeVal(e.infoTrans);
    writeVal(e.infoRot);
    uint8_t isLoop = e.isLoop ? 1 : 0;
    writeVal(isLoop);
  }

  uint32_t smCount = static_cast<uint32_t>(submaps_.size());
  writeVal(smCount);
  for (const auto& sm : submaps_) {
    writeVal(sm.anchorKfIdx);
    writeVal(sm.T_world_submap);
    uint32_t vCount = static_cast<uint32_t>(sm.voxels.size());
    writeVal(vCount);
    for (const auto& kv : sm.voxels) {
      writeVal(kv.first);
      writeVal(kv.second);
    }
  }
  return f.good();
}

bool MapBackend::loadMapBinary(const std::string& path) {
  std::ifstream f(path, std::ios::binary);
  if (!f.is_open()) return false;

  auto readVal = [&](auto& v) -> bool {
    return static_cast<bool>(f.read(reinterpret_cast<char*>(&v), sizeof(v)));
  };

  uint32_t magic = 0, ver = 0;
  float voxelSize = 0.0f;
  int loops = 0;
  if (!readVal(magic) || magic != kMapMagic) return false;
  if (!readVal(ver) || ver != kMapVersion) return false;
  if (!readVal(voxelSize) || voxelSize <= 0.0f) return false;
  if (!readVal(loops)) return false;

  uint32_t kfCount = 0;
  if (!readVal(kfCount) || kfCount > 100000) return false;
  std::vector<Keyframe> kfs(kfCount);
  for (uint32_t i = 0; i < kfCount; ++i) {
    if (!readVal(kfs[i].id) || !readVal(kfs[i].stampSec) ||
        !readVal(kfs[i].submapIdx) || !readVal(kfs[i].T_world_base)) {
      return false;
    }
    kfs[i].T_world_cam = kfs[i].T_world_base * T_base_cam_;
  }

  uint32_t edgeCount = 0;
  if (!readVal(edgeCount) || edgeCount > 500000) return false;
  std::vector<PoseGraphEdge> edges(edgeCount);
  for (uint32_t i = 0; i < edgeCount; ++i) {
    uint8_t isLoop = 0;
    if (!readVal(edges[i].fromIdx) || !readVal(edges[i].toIdx) ||
        !readVal(edges[i].T_from_to) || !readVal(edges[i].infoTrans) ||
        !readVal(edges[i].infoRot) || !readVal(isLoop)) {
      return false;
    }
    edges[i].isLoop = (isLoop != 0);
  }

  uint32_t smCount = 0;
  if (!readVal(smCount) || smCount > 50000) return false;
  std::vector<Submap> sms(smCount);
  for (uint32_t i = 0; i < smCount; ++i) {
    uint32_t vCount = 0;
    if (!readVal(sms[i].anchorKfIdx) || !readVal(sms[i].T_world_submap) || !readVal(vCount) || vCount > 1000000) {
      return false;
    }
    sms[i].voxels.reserve(vCount);
    for (uint32_t j = 0; j < vCount; ++j) {
      VoxelKey key{};
      Voxel v{};
      if (!readVal(key) || !readVal(v)) return false;
      sms[i].voxels.emplace(key, v);
    }
  }

  voxelSizeM_ = voxelSize;
  invVoxelSize_ = 1.0f / voxelSize;
  loopCount_ = loops;
  keyframes_ = std::move(kfs);
  edges_ = std::move(edges);
  submaps_ = std::move(sms);
  currentBasePose_ = keyframes_.empty() ? SE3::identity() : keyframes_.back().T_world_base;
  ++version_;
  return true;
}

bool MapBackend::exportPly(const std::string& path, uint16_t minWeight) const {
  uint16_t effectiveMin = (keyframes_.size() <= 1) ? 1 : minWeight;

  struct PlyVertex {
    float x, y, z, nx, ny, nz;
    uint8_t r, g, b;
  };
  static_assert(sizeof(PlyVertex) == 28 || sizeof(PlyVertex) == 27, "Unexpected alignment");

  std::vector<PlyVertex> verts;
  verts.reserve(totalVoxels());
  for (const auto& sm : submaps_) {
    const SE3& T = sm.T_world_submap;
    for (const auto& kv : sm.voxels) {
      const Voxel& v = kv.second;
      if (v.weight < effectiveMin) continue;
      Vec3f pw = T.transform({v.x, v.y, v.z});
      Vec3f nw = (T.R * Vec3f{v.nx, v.ny, v.nz}).normalized();
      verts.push_back({
          pw.x, pw.y, pw.z,
          nw.x, nw.y, nw.z,
          static_cast<uint8_t>(std::clamp(v.r, 0.0f, 255.0f)),
          static_cast<uint8_t>(std::clamp(v.g, 0.0f, 255.0f)),
          static_cast<uint8_t>(std::clamp(v.b, 0.0f, 255.0f)),
      });
    }
  }

  std::ofstream f(path, std::ios::binary | std::ios::trunc);
  if (!f.is_open()) return false;

  std::ostringstream hdr;
  hdr << "ply\n"
      << "format binary_little_endian 1.0\n"
      << "comment Generated by ROSpider Tablet RGB-D VSLAM\n"
      << "element vertex " << verts.size() << "\n"
      << "property float x\n"
      << "property float y\n"
      << "property float z\n"
      << "property float nx\n"
      << "property float ny\n"
      << "property float nz\n"
      << "property uchar red\n"
      << "property uchar green\n"
      << "property uchar blue\n"
      << "end_header\n";
  std::string h = hdr.str();
  f.write(h.data(), static_cast<std::streamsize>(h.size()));

  for (const auto& v : verts) {
    float floats[6] = {v.x, v.y, v.z, v.nx, v.ny, v.nz};
    uint8_t cols[3] = {v.r, v.g, v.b};
    f.write(reinterpret_cast<const char*>(floats), sizeof(floats));
    f.write(reinterpret_cast<const char*>(cols), sizeof(cols));
  }
  return f.good();
}

}  // namespace vslam
