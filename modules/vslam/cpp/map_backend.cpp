#include "map_backend.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <sstream>
#include <unordered_set>

namespace vslam {
namespace {

constexpr uint32_t kMapMagic = 0x4D565352u;  // "RSVM"
constexpr uint32_t kMapVersion = 3;
constexpr int kKeyframesPerSubmap = 12;
constexpr uint16_t kMaxVoxelWeight = 24;
constexpr float kMaxCompactedVoxelSizeM = 0.50f;
constexpr float kCompactStepScale = 1.4f;
constexpr int kMinLoopGap = 10;
constexpr int kLoopCooldownKf = 8;
constexpr float kMaxLoopSearchDistM = 3.5f;

inline void extendBounds(Submap& sm, const Vec3f& p) {
  if (!sm.hasBounds) {
    sm.localMin = p;
    sm.localMax = p;
    sm.hasBounds = true;
    return;
  }
  sm.localMin.x = std::min(sm.localMin.x, p.x);
  sm.localMin.y = std::min(sm.localMin.y, p.y);
  sm.localMin.z = std::min(sm.localMin.z, p.z);
  sm.localMax.x = std::max(sm.localMax.x, p.x);
  sm.localMax.y = std::max(sm.localMax.y, p.y);
  sm.localMax.z = std::max(sm.localMax.z, p.z);
}

void recomputeSubmapBounds(Submap& sm) {
  sm.hasBounds = false;
  for (const auto& kv : sm.voxels) {
    extendBounds(sm, {kv.second.x, kv.second.y, kv.second.z});
  }
}

void submapWorldAabb(const Submap& sm, Vec3f& outMin, Vec3f& outMax) {
  const float xs[2] = {sm.localMin.x, sm.localMax.x};
  const float ys[2] = {sm.localMin.y, sm.localMax.y};
  const float zs[2] = {sm.localMin.z, sm.localMax.z};
  bool first = true;
  for (float x : xs) {
    for (float y : ys) {
      for (float z : zs) {
        Vec3f w = sm.T_world_submap.transform({x, y, z});
        if (first) {
          outMin = w;
          outMax = w;
          first = false;
        } else {
          outMin.x = std::min(outMin.x, w.x);
          outMin.y = std::min(outMin.y, w.y);
          outMin.z = std::min(outMin.z, w.z);
          outMax.x = std::max(outMax.x, w.x);
          outMax.y = std::max(outMax.y, w.y);
          outMax.z = std::max(outMax.z, w.z);
        }
      }
    }
  }
}

bool aabbOverlaps(const Vec3f& minA, const Vec3f& maxA, const Vec3f& minB, const Vec3f& maxB, float pad) {
  return (minA.x - pad <= maxB.x && maxA.x + pad >= minB.x) &&
         (minA.y - pad <= maxB.y && maxA.y + pad >= minB.y) &&
         (minA.z - pad <= maxB.z && maxA.z + pad >= minB.z);
}

void shrinkVoxelMap(std::unordered_map<VoxelKey, Voxel, VoxelKeyHash>& m) {
  if (m.empty()) {
    std::unordered_map<VoxelKey, Voxel, VoxelKeyHash>().swap(m);
  } else if (m.bucket_count() > 64 && m.size() * 4 < m.bucket_count()) {
    m.rehash(m.size());
  }
}

void mergeVoxelInto(Voxel& dst, const Vec3f& posInDst, const Vec3f& normInDst, float r, float g, float b, uint16_t srcW) {
  uint32_t wDst = dst.weight;
  uint32_t wSrc = std::max<uint32_t>(1, srcW);
  uint32_t total = wDst + wSrc;
  float alpha = static_cast<float>(wSrc) / static_cast<float>(total);
  dst.x += (posInDst.x - dst.x) * alpha;
  dst.y += (posInDst.y - dst.y) * alpha;
  dst.z += (posInDst.z - dst.z) * alpha;
  if (normInDst.normSq() > 0.5f) {
    dst.nx += (normInDst.x - dst.nx) * alpha;
    dst.ny += (normInDst.y - dst.ny) * alpha;
    dst.nz += (normInDst.z - dst.nz) * alpha;
  }
  dst.r += (r - dst.r) * alpha;
  dst.g += (g - dst.g) * alpha;
  dst.b += (b - dst.b) * alpha;
  dst.weight = static_cast<uint16_t>(std::min<uint32_t>(kMaxVoxelWeight, total));
}

inline int32_t quantize(float v, float invSize) {
  float scaled = std::clamp(v * invSize, -1e6f, 1e6f);
  return static_cast<int32_t>(std::floor(scaled));
}

template <typename T>
bool writePod(std::ofstream& f, const T& v) {
  f.write(reinterpret_cast<const char*>(&v), sizeof(T));
  return static_cast<bool>(f);
}

template <typename T>
bool readPod(std::ifstream& f, T& v) {
  f.read(reinterpret_cast<char*>(&v), sizeof(T));
  return static_cast<bool>(f);
}

bool writeSE3(std::ofstream& f, const SE3& T) {
  f.write(reinterpret_cast<const char*>(T.R.m), sizeof(T.R.m));
  return writePod(f, T.t.x) && writePod(f, T.t.y) && writePod(f, T.t.z);
}

bool readSE3(std::ifstream& f, SE3& T) {
  f.read(reinterpret_cast<char*>(T.R.m), sizeof(T.R.m));
  if (!f || !readPod(f, T.t.x) || !readPod(f, T.t.y) || !readPod(f, T.t.z)) return false;
  if (!T.isFinite()) return false;
  T.R = T.R.orthonormalized();
  return true;
}

}  // namespace

MapBackend::MapBackend(float voxelSizeM, size_t maxVoxels) {
  setVoxelConfig(voxelSizeM, maxVoxels);
}

void MapBackend::setVoxelConfig(float voxelSizeM, size_t maxVoxels) {
  float safeSize = (std::isfinite(voxelSizeM) && voxelSizeM >= 0.005f && voxelSizeM <= 1.0f) ? voxelSizeM : 0.025f;
  initialVoxelSizeM_ = safeSize;
  voxelSizeM_ = safeSize;
  invVoxelSize_ = 1.0f / safeSize;
  maxVoxels_ = std::max<size_t>(1000, maxVoxels);
}

void MapBackend::reset() {
  keyframes_.clear();
  edges_.clear();
  submaps_.clear();
  voxelSizeM_ = initialVoxelSizeM_;
  invVoxelSize_ = 1.0f / initialVoxelSizeM_;
  currentBasePose_ = SE3::identity();
  loopCount_ = 0;
  lastLoopKfIdx_ = -1000;
  ++version_;
  ++staticVersion_;
}

void MapBackend::setCameraExtrinsic(const SE3& T_base_cam) {
  if (T_base_cam.isFinite()) T_base_cam_ = T_base_cam;
}

void MapBackend::setCurrentPose(const SE3& T_world_base) {
  if (T_world_base.isFinite()) currentBasePose_ = T_world_base;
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
    const std::vector<Keypoint3D>& keypoints,
    const std::vector<LidarPoint2D>& lidarPts) {
  const int newIdx = static_cast<int>(keyframes_.size());
  Keyframe kf;
  kf.stampSec = stampSec;
  kf.T_world_base = T_world_base;
  kf.keypoints = keypoints;
  kf.lidarPts = lidarPts;

  if (submaps_.empty() || (newIdx % kKeyframesPerSubmap) == 0) {
    if (!submaps_.empty()) {
      sealActiveSubmap();
    }
    Submap sm;
    sm.anchorKfIdx = newIdx;
    sm.T_world_submap = T_world_base;
    submaps_.push_back(std::move(sm));
  }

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
      toKf >= static_cast<int>(keyframes_.size()) || fromKf == toKf || !T_from_to_base.isFinite()) {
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
  lastLoopKfIdx_ = std::max(fromKf, toKf);
  ++version_;
}

void MapBackend::buildLocalLidarMap(
    std::vector<LidarPoint2D>& out, const SE3& T_world_ref, int maxRecentKfs) const {
  out.clear();
  if (keyframes_.empty() || maxRecentKfs <= 0 || !T_world_ref.isFinite()) return;

  SE3 T_ref_world = T_world_ref.inverse();
  int addedKfs = 0;
  for (int i = static_cast<int>(keyframes_.size()) - 1; i >= 0 && addedKfs < maxRecentKfs; --i) {
    const auto& kf = keyframes_[i];
    if (kf.lidarPts.empty()) continue;
    SE3 T_ref_kf = T_ref_world * kf.T_world_base;
    float r = 0, p = 0, yaw = 0;
    rpyFromRotation(T_ref_kf.R, r, p, yaw);
    float c = std::cos(yaw), s = std::sin(yaw);
    float tx = T_ref_kf.t.x, ty = T_ref_kf.t.y;
    for (const auto& pt : kf.lidarPts) {
      LidarPoint2D q;
      q.x = c * pt.x - s * pt.y + tx;
      q.y = s * pt.x + c * pt.y + ty;
      q.nx = c * pt.nx - s * pt.ny;
      q.ny = s * pt.nx + c * pt.ny;
      out.push_back(q);
    }
    ++addedKfs;
  }
}

bool MapBackend::tryDetectLoopClosure(int curKfIdx) {
  if (curKfIdx < kMinLoopGap || (curKfIdx - lastLoopKfIdx_) < kLoopCooldownKf) return false;
  const Keyframe& cur = keyframes_[curKfIdx];

  // 1. Visual 3D keypoint loop closure (forward-facing, full 6-DOF)
  if (cur.keypoints.size() >= 20) {
    int bestCandidate = -1;
    SE3 bestT_cand_cur_base = SE3::identity();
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
          SE3 T_cand_cur_base = T_base_cam_ * T_cand_cur_cam * T_base_cam_.inverse();
          SE3 expected = cand.T_world_base.inverse() * cur.T_world_base;
          if ((T_cand_cur_base.t - expected.t).norm() < 1.8f) {
            bestInliers = inliers;
            bestCandidate = j;
            bestT_cand_cur_base = T_cand_cur_base;
          }
        }
      }
    }

    if (bestCandidate >= 0) {
      addLoopEdge(bestCandidate, curKfIdx, bestT_cand_cur_base);
      return true;
    }
  }

  // 2. 360-degree heading-invariant 2D LiDAR loop closure (works even on 180 deg reversed revisits)
  if (cur.lidarPts.size() >= 32) {
    struct CandDist { int idx; float distSq; };
    std::vector<CandDist> nearCands;
    const float maxDistSq = kMaxLoopSearchDistM * kMaxLoopSearchDistM;
    for (int j = 0; j <= curKfIdx - kMinLoopGap; ++j) {
      const Keyframe& cand = keyframes_[j];
      if (cand.lidarPts.size() < 32) continue;
      float dx = cur.T_world_base.t.x - cand.T_world_base.t.x;
      float dy = cur.T_world_base.t.y - cand.T_world_base.t.y;
      float d2 = dx * dx + dy * dy;
      if (d2 <= maxDistSq) nearCands.push_back({j, d2});
    }
    if (!nearCands.empty()) {
      std::sort(nearCands.begin(), nearCands.end(), [](const CandDist& a, const CandDist& b) {
        return a.distSq < b.distSq;
      });
      if (nearCands.size() > 6) nearCands.resize(6);

      LidarScan2D curScan;
      curScan.stampSec = cur.stampSec;
      curScan.pts = cur.lidarPts;

      int bestCand = -1;
      LidarMatchResult bestRes;
      for (const auto& cd : nearCands) {
        const Keyframe& cand = keyframes_[cd.idx];
        SE3 expected = cand.T_world_base.inverse() * cur.T_world_base;
        float er = 0, ep = 0, eyaw = 0;
        rpyFromRotation(expected.R, er, ep, eyaw);

        LidarMatchResult res;
        if (matchScanLoopClosure360(cand.lidarPts, curScan, expected.t.x, expected.t.y, eyaw, res)) {
          float driftErr = std::hypot(res.dx - expected.t.x, res.dy - expected.t.y);
          float yawDrift = std::abs(wrapAngleDiff(res.dyaw, eyaw));
          if (driftErr < 1.8f && yawDrift < 1.0f) {
            if (bestCand < 0 || res.inliers > bestRes.inliers ||
                (res.inliers == bestRes.inliers && res.rmseM < bestRes.rmseM)) {
              bestCand = cd.idx;
              bestRes = res;
            }
          }
        }
      }

      if (bestCand >= 0) {
        SE3 T_cand_cur_base{rotationFromRPY(0.0f, 0.0f, bestRes.dyaw), Vec3f{bestRes.dx, bestRes.dy, 0.0f}};
        addLoopEdge(bestCand, curKfIdx, T_cand_cur_base);
        return true;
      }
    }
  }

  return false;
}

void MapBackend::optimizePoseGraph(int iterations) {
  const int n = static_cast<int>(keyframes_.size());
  if (n < 2 || edges_.empty()) return;

  // For n <= 120 solve exact dense Gauss-Newton via Cholesky; for larger graphs run damped
  // neighbor-weighted coordinate relaxation with hoisted adjacency lists.
  const bool useDirect = (n <= 120);

  if (useDirect) {
    const int dim = (n - 1) * 6;
    std::vector<double> H(static_cast<size_t>(dim) * dim, 0.0);
    std::vector<double> b(dim, 0.0);
    std::vector<double> dx;

    for (int iter = 0; iter < iterations; ++iter) {
      std::fill(H.begin(), H.end(), 0.0);
      std::fill(b.begin(), b.end(), 0.0);

      for (const auto& e : edges_) {
        if (e.fromIdx < 0 || e.fromIdx >= n || e.toIdx < 0 || e.toIdx >= n) continue;
        const SE3& Ti = keyframes_[e.fromIdx].T_world_base;
        const SE3& Tj = keyframes_[e.toIdx].T_world_base;
        SE3 E = (Ti * e.T_from_to).inverse() * Tj;
        auto err = E.log();

        Mat3f Rt = e.T_from_to.R.transpose();
        double Ji[6][6] = {{0}};
        for (int r = 0; r < 3; ++r) {
          for (int c = 0; c < 3; ++c) {
            Ji[r][c] = -Rt(r, c);
            Ji[r + 3][c + 3] = -Rt(r, c);
          }
        }
        // Translation coupling from rotating Ti: +Rt * [t_ij]_x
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
              double v = Ji[c][r] * W[c];
              H[static_cast<size_t>(idxI + r) * dim + (idxJ + c)] += v;
              H[static_cast<size_t>(idxJ + c) * dim + (idxI + r)] += v;
            }
          }
        }
      }

      for (int d = 0; d < dim; ++d) H[static_cast<size_t>(d) * dim + d] += 1e-2;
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
      }
      if (maxStep < 1e-4) break;
    }
  } else {
    // Hoist adjacency list out of relaxation loop; run forward+backward sweeps for faster convergence
    std::vector<std::vector<int>> incident(n);
    for (int ei = 0; ei < static_cast<int>(edges_.size()); ++ei) {
      const auto& e = edges_[ei];
      if (e.fromIdx >= 0 && e.fromIdx < n && e.toIdx >= 0 && e.toIdx < n) {
        incident[e.fromIdx].push_back(ei);
        incident[e.toIdx].push_back(ei);
      }
    }
    const int sweeps = std::max(iterations * 4, 48);
    for (int iter = 0; iter < sweeps; ++iter) {
      double maxStep = 0.0;
      const bool forward = (iter % 2) == 0;
      for (int stepIdx = 0; stepIdx < n - 1; ++stepIdx) {
        int i = forward ? (1 + stepIdx) : (n - 1 - stepIdx);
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
              static_cast<float>(0.85 * acc[0] / wT), static_cast<float>(0.85 * acc[1] / wT),
              static_cast<float>(0.85 * acc[2] / wT), static_cast<float>(0.85 * acc[3] / wR),
              static_cast<float>(0.85 * acc[4] / wR), static_cast<float>(0.85 * acc[5] / wR),
          };
          for (float v : xi) maxStep = std::max(maxStep, static_cast<double>(std::abs(v)));
          keyframes_[i].T_world_base = keyframes_[i].T_world_base * SE3::exp(xi);
          keyframes_[i].T_world_base.R = keyframes_[i].T_world_base.R.orthonormalized();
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
  ++version_;
  ++staticVersion_;
}

void MapBackend::sealActiveSubmap() {
  if (submaps_.empty()) return;
  ++staticVersion_;
  Submap& cur = submaps_.back();

  // 1. Prune single-hit noise speckles (already hidden by minWeight=2 renderer/PLY filter)
  for (auto it = cur.voxels.begin(); it != cur.voxels.end();) {
    if (it->second.weight < 2) {
      it = cur.voxels.erase(it);
    } else {
      ++it;
    }
  }
  shrinkVoxelMap(cur.voxels);
  recomputeSubmapBounds(cur);
  if (!cur.hasBounds || submaps_.size() < 2) return;

  // 2. Deduplicate against overlapping prior sealed submaps
  Vec3f curMinW, curMaxW;
  submapWorldAabb(cur, curMinW, curMaxW);
  const size_t priorCount = submaps_.size() - 1;
  bool prunedAny = false;

  for (size_t j = 0; j < priorCount && !cur.voxels.empty(); ++j) {
    Submap& prior = submaps_[j];
    if (!prior.hasBounds) continue;
    Vec3f pMinW, pMaxW;
    submapWorldAabb(prior, pMinW, pMaxW);
    if (!aabbOverlaps(curMinW, curMaxW, pMinW, pMaxW, voxelSizeM_)) continue;

    SE3 T_prior_cur = prior.T_world_submap.inverse() * cur.T_world_submap;
    for (auto it = cur.voxels.begin(); it != cur.voxels.end();) {
      const Voxel& v = it->second;
      Vec3f pInPrior = T_prior_cur.transform({v.x, v.y, v.z});
      VoxelKey kInPrior{
          quantize(pInPrior.x, invVoxelSize_),
          quantize(pInPrior.y, invVoxelSize_),
          quantize(pInPrior.z, invVoxelSize_),
      };
      auto hit = prior.voxels.find(kInPrior);
      if (hit != prior.voxels.end()) {
        Vec3f nInPrior = T_prior_cur.R * Vec3f{v.nx, v.ny, v.nz};
        mergeVoxelInto(hit->second, pInPrior, nInPrior, v.r, v.g, v.b, v.weight);
        extendBounds(prior, {hit->second.x, hit->second.y, hit->second.z});
        it = cur.voxels.erase(it);
        prunedAny = true;
      } else {
        ++it;
      }
    }
  }

  if (prunedAny) {
    shrinkVoxelMap(cur.voxels);
    recomputeSubmapBounds(cur);
  }
}

bool MapBackend::deduplicateAllSubmaps() {
  if (submaps_.size() < 2) return false;
  std::unordered_set<VoxelKey, VoxelKeyHash> occupied;
  size_t sealedEst = 0;
  for (size_t i = 0; i + 1 < submaps_.size(); ++i) sealedEst += submaps_[i].voxels.size();
  occupied.reserve(std::min<size_t>(sealedEst, maxVoxels_));

  bool sealedModified = false;
  for (size_t i = 0; i < submaps_.size(); ++i) {
    auto& sm = submaps_[i];
    const SE3& T = sm.T_world_submap;
    const bool isSealed = (i + 1 < submaps_.size());
    bool removed = false;

    // Only erase against strictly earlier submaps so a rotated submap never self-evicts
    // and active weight==1 speckles never evict adjacent solid voxels.
    if (i > 0) {
      for (auto it = sm.voxels.begin(); it != sm.voxels.end();) {
        const Voxel& v = it->second;
        Vec3f pw = T.transform({v.x, v.y, v.z});
        VoxelKey wk{
            quantize(pw.x, invVoxelSize_),
            quantize(pw.y, invVoxelSize_),
            quantize(pw.z, invVoxelSize_),
        };
        if (occupied.find(wk) != occupied.end()) {
          it = sm.voxels.erase(it);
          removed = true;
        } else {
          ++it;
        }
      }
      if (removed) {
        if (isSealed) sealedModified = true;
        shrinkVoxelMap(sm.voxels);
        recomputeSubmapBounds(sm);
      }
    }

    if (isSealed) {
      for (const auto& kv : sm.voxels) {
        const Voxel& v = kv.second;
        Vec3f pw = T.transform({v.x, v.y, v.z});
        occupied.emplace(VoxelKey{
            quantize(pw.x, invVoxelSize_),
            quantize(pw.y, invVoxelSize_),
            quantize(pw.z, invVoxelSize_),
        });
      }
    }
  }
  return sealedModified;
}

size_t MapBackend::compactToMakeRoom() {
  const size_t target = (maxVoxels_ / 5) * 4;
  bool sealedModified = false;

  // Stage 1: Prune single-hit noise speckles from sealed submaps, then cross-submap deduplicate
  if (submaps_.size() >= 2) {
    for (size_t i = 0; i + 1 < submaps_.size(); ++i) {
      auto& sm = submaps_[i];
      bool removed = false;
      for (auto it = sm.voxels.begin(); it != sm.voxels.end();) {
        if (it->second.weight < 2) {
          it = sm.voxels.erase(it);
          removed = true;
        } else {
          ++it;
        }
      }
      if (removed) {
        sealedModified = true;
        shrinkVoxelMap(sm.voxels);
        recomputeSubmapBounds(sm);
      }
    }
    if (deduplicateAllSubmaps()) sealedModified = true;
  }

  size_t curTotal = totalVoxels();
  if (curTotal <= target) {
    if (sealedModified) ++staticVersion_;
    return curTotal;
  }

  // Stage 2: Adaptive voxel coarsening so recording continues across the whole explored area
  int steps = 0;
  while (curTotal > target && voxelSizeM_ < kMaxCompactedVoxelSizeM - 1e-5f && steps < 16) {
    voxelSizeM_ = std::min(kMaxCompactedVoxelSizeM, voxelSizeM_ * kCompactStepScale);
    invVoxelSize_ = 1.0f / voxelSizeM_;
    for (auto& sm : submaps_) {
      std::unordered_map<VoxelKey, Voxel, VoxelKeyHash> merged;
      merged.reserve(sm.voxels.size() / 2 + 16);
      for (const auto& kv : sm.voxels) {
        const Voxel& v = kv.second;
        VoxelKey nk{
            quantize(v.x, invVoxelSize_),
            quantize(v.y, invVoxelSize_),
            quantize(v.z, invVoxelSize_),
        };
        auto hit = merged.find(nk);
        if (hit == merged.end()) {
          merged.emplace(nk, v);
        } else {
          mergeVoxelInto(hit->second, {v.x, v.y, v.z}, {v.nx, v.ny, v.nz}, v.r, v.g, v.b, v.weight);
        }
      }
      sm.voxels.swap(merged);
      recomputeSubmapBounds(sm);
    }
    if (submaps_.size() >= 2) sealedModified = true;
    deduplicateAllSubmaps();
    curTotal = totalVoxels();
    ++steps;
  }

  // Stage 3: Extreme safety fallback if still above target at max voxel size
  if (curTotal > target && !submaps_.empty()) {
    auto& active = submaps_.back();
    bool removed = false;
    for (auto it = active.voxels.begin(); it != active.voxels.end();) {
      if (it->second.weight < 2) {
        it = active.voxels.erase(it);
        removed = true;
      } else {
        ++it;
      }
    }
    if (removed) {
      shrinkVoxelMap(active.voxels);
      recomputeSubmapBounds(active);
    }
    curTotal = totalVoxels();
  }
  if (curTotal > target) {
    bool keep = true;
    for (size_t i = 0; i < submaps_.size() && curTotal > target; ++i) {
      auto& sm = submaps_[i];
      bool removed = false;
      for (auto it = sm.voxels.begin(); it != sm.voxels.end() && curTotal > target;) {
        if (!keep) {
          it = sm.voxels.erase(it);
          --curTotal;
          removed = true;
        } else {
          ++it;
        }
        keep = !keep;
      }
      if (removed) {
        if (i + 1 < submaps_.size()) sealedModified = true;
        shrinkVoxelMap(sm.voxels);
        recomputeSubmapBounds(sm);
      }
    }
    curTotal = totalVoxels();
  }

  if (sealedModified || steps > 0) ++staticVersion_;
  return curTotal;
}

void MapBackend::fuseFrame(const RgbdFrame& frame, const SE3& T_world_cam) {
  if (submaps_.empty() || !T_world_cam.isFinite()) return;
  Submap& sm = submaps_.back();
  SE3 T_sm_cam = sm.T_world_submap.inverse() * T_world_cam;

  size_t currentTotal = totalVoxels();
  int compactionsThisFrame = 0;
  constexpr int kFuseStep = 2;

  for (int y = 2; y < frame.height - 2; y += kFuseStep) {
    for (int x = 2; x < frame.width - 2; x += kFuseStep) {
      const size_t idx = static_cast<size_t>(y) * frame.width + x;
      const float z = frame.depth[idx];
      if (!std::isfinite(z) || z <= 0.0f) continue;

      const Vec3f& vCam = frame.vertices[idx];
      if (!vCam.isFinite()) continue;
      const Vec3f& nCam = frame.normals[idx];
      const bool validNormal = nCam.isFinite() && nCam.normSq() > 0.5f;
      if (validNormal) {
        float rayLen = vCam.norm();
        if (rayLen > 1e-4f && std::abs(vCam.dot(nCam)) < 0.20f * rayLen) continue;
      }

      Vec3f pSm = T_sm_cam.transform(vCam);
      if (!pSm.isFinite()) continue;
      Vec3f nSm = validNormal ? (T_sm_cam.R * nCam) : Vec3f{0.0f, 0.0f, 1.0f};

      VoxelKey key{
          quantize(pSm.x, invVoxelSize_),
          quantize(pSm.y, invVoxelSize_),
          quantize(pSm.z, invVoxelSize_),
      };

      auto it = sm.voxels.find(key);
      if (it == sm.voxels.end()) {
        if (currentTotal >= maxVoxels_) {
          if (compactionsThisFrame >= 2) continue;
          currentTotal = compactToMakeRoom();
          ++compactionsThisFrame;
          key = {
              quantize(pSm.x, invVoxelSize_),
              quantize(pSm.y, invVoxelSize_),
              quantize(pSm.z, invVoxelSize_),
          };
          it = sm.voxels.find(key);
        }
      }

      if (it == sm.voxels.end()) {
        if (currentTotal >= maxVoxels_) continue;
        Voxel v;
        v.x = pSm.x; v.y = pSm.y; v.z = pSm.z;
        v.nx = nSm.x; v.ny = nSm.y; v.nz = nSm.z;
        v.r = frame.rgb[idx * 3 + 0];
        v.g = frame.rgb[idx * 3 + 1];
        v.b = frame.rgb[idx * 3 + 2];
        v.weight = 1;
        sm.voxels.emplace(key, v);
        extendBounds(sm, pSm);
        ++currentTotal;
      } else {
        Voxel& v = it->second;
        // Depth-confidence weighting: crisp close pixels dominate noisy far pixels while
        // v.weight stays a true hit count so minWeight=2 speckle filtering remains exact.
        float obsConf = std::clamp(2.25f / std::max(z * z, 1e-4f), 0.35f, 3.0f);
        uint16_t nw = static_cast<uint16_t>(std::min<int>(kMaxVoxelWeight, v.weight + 1));
        float alpha = obsConf / (static_cast<float>(v.weight) + obsConf);
        v.x += (pSm.x - v.x) * alpha;
        v.y += (pSm.y - v.y) * alpha;
        v.z += (pSm.z - v.z) * alpha;
        if (validNormal && nSm.isFinite() && nSm.normSq() > 0.5f) {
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

namespace {

int appendSubmapPoints(
    const Submap& sm,
    uint16_t minWeight,
    std::vector<float>& positions,
    std::vector<uint8_t>& colors) {
  const SE3& T = sm.T_world_submap;
  int count = 0;
  for (const auto& kv : sm.voxels) {
    const Voxel& v = kv.second;
    if (v.weight < minWeight) continue;
    Vec3f pw = T.transform({v.x, v.y, v.z});
    positions.push_back(pw.x);
    positions.push_back(pw.y);
    positions.push_back(pw.z);
    colors.push_back(static_cast<uint8_t>(std::clamp(v.r, 0.0f, 255.0f)));
    colors.push_back(static_cast<uint8_t>(std::clamp(v.g, 0.0f, 255.0f)));
    colors.push_back(static_cast<uint8_t>(std::clamp(v.b, 0.0f, 255.0f)));
    colors.push_back(255);
    ++count;
  }
  return count;
}

void fillTrajectoryAndLoops(
    const std::vector<Keyframe>& keyframes,
    const std::vector<PoseGraphEdge>& edges,
    const SE3& currentBasePose,
    int loopCount,
    RenderSnapshot& out) {
  out.trajectory.clear();
  out.loopLines.clear();
  out.trajectory.reserve(keyframes.size() * 3);
  for (const auto& kf : keyframes) {
    out.trajectory.push_back(kf.T_world_base.t.x);
    out.trajectory.push_back(kf.T_world_base.t.y);
    out.trajectory.push_back(kf.T_world_base.t.z + 0.08f);
  }

  const int nKf = static_cast<int>(keyframes.size());
  for (const auto& e : edges) {
    if (!e.isLoop || e.fromIdx < 0 || e.fromIdx >= nKf || e.toIdx < 0 || e.toIdx >= nKf) continue;
    const Vec3f& a = keyframes[e.fromIdx].T_world_base.t;
    const Vec3f& b = keyframes[e.toIdx].T_world_base.t;
    out.loopLines.push_back(a.x); out.loopLines.push_back(a.y); out.loopLines.push_back(a.z + 0.10f);
    out.loopLines.push_back(b.x); out.loopLines.push_back(b.y); out.loopLines.push_back(b.z + 0.10f);
  }

  out.robotPose = currentBasePose;
  out.numKeyframes = nKf;
  out.numLoops = loopCount;
}

}  // namespace

void MapBackend::extractRenderSnapshot(RenderSnapshot& out, uint16_t minWeight) const {
  out.version = version_;
  out.staticVersion = staticVersion_;
  out.hasStaticData = false;
  out.staticPositions.clear();
  out.staticColors.clear();
  out.numStaticVoxels = 0;
  out.positions.clear();
  out.colors.clear();

  uint16_t effectiveMinWeight = (keyframes_.size() <= 1) ? 1 : minWeight;

  size_t est = totalVoxels();
  out.positions.reserve(est * 3);
  out.colors.reserve(est * 4);

  int count = 0;
  for (const auto& sm : submaps_) {
    count += appendSubmapPoints(sm, effectiveMinWeight, out.positions, out.colors);
  }

  out.numVoxels = count;
  fillTrajectoryAndLoops(keyframes_, edges_, currentBasePose_, loopCount_, out);
}

void MapBackend::extractIncrementalRenderSnapshot(
    uint64_t lastStaticVersion, RenderSnapshot& out, uint16_t minWeight) const {
  out.version = version_;
  out.staticVersion = staticVersion_;
  out.hasStaticData = (staticVersion_ != lastStaticVersion);
  out.staticPositions.clear();
  out.staticColors.clear();
  out.numStaticVoxels = 0;
  out.positions.clear();
  out.colors.clear();
  out.numVoxels = 0;

  uint16_t effectiveMinWeight = (keyframes_.size() <= 1) ? 1 : minWeight;

  if (out.hasStaticData && submaps_.size() >= 2) {
    size_t estStatic = 0;
    for (size_t i = 0; i + 1 < submaps_.size(); ++i) estStatic += submaps_[i].voxels.size();
    out.staticPositions.reserve(estStatic * 3);
    out.staticColors.reserve(estStatic * 4);
    int staticCount = 0;
    for (size_t i = 0; i + 1 < submaps_.size(); ++i) {
      staticCount += appendSubmapPoints(submaps_[i], minWeight, out.staticPositions, out.staticColors);
    }
    out.numStaticVoxels = staticCount;
  }

  if (!submaps_.empty()) {
    const Submap& active = submaps_.back();
    out.positions.reserve(active.voxels.size() * 3);
    out.colors.reserve(active.voxels.size() * 4);
    out.numVoxels = appendSubmapPoints(active, effectiveMinWeight, out.positions, out.colors);
  }

  fillTrajectoryAndLoops(keyframes_, edges_, currentBasePose_, loopCount_, out);
}

bool MapBackend::saveMapBinary(const std::string& path) const {
  std::ofstream f(path, std::ios::binary | std::ios::trunc);
  if (!f.is_open()) return false;

  if (!writePod(f, kMapMagic) || !writePod(f, kMapVersion) ||
      !writePod(f, voxelSizeM_) || !writePod(f, loopCount_)) {
    return false;
  }

  uint32_t kfCount = static_cast<uint32_t>(keyframes_.size());
  if (!writePod(f, kfCount)) return false;
  for (const auto& kf : keyframes_) {
    if (!writePod(f, kf.stampSec) || !writeSE3(f, kf.T_world_base)) return false;
    uint32_t kpCount = static_cast<uint32_t>(kf.keypoints.size());
    if (!writePod(f, kpCount)) return false;
    for (const auto& kp : kf.keypoints) {
      if (!writePod(f, kp.pCam.x) || !writePod(f, kp.pCam.y) || !writePod(f, kp.pCam.z)) return false;
      f.write(reinterpret_cast<const char*>(kp.desc.data()), sizeof(kp.desc));
      if (!f) return false;
    }
    uint32_t lidarCount = static_cast<uint32_t>(kf.lidarPts.size());
    if (!writePod(f, lidarCount)) return false;
    for (const auto& lp : kf.lidarPts) {
      if (!writePod(f, lp.x) || !writePod(f, lp.y) || !writePod(f, lp.nx) || !writePod(f, lp.ny)) return false;
    }
  }

  uint32_t edgeCount = static_cast<uint32_t>(edges_.size());
  if (!writePod(f, edgeCount)) return false;
  for (const auto& e : edges_) {
    uint8_t isLoop = e.isLoop ? 1 : 0;
    if (!writePod(f, e.fromIdx) || !writePod(f, e.toIdx) || !writeSE3(f, e.T_from_to) ||
        !writePod(f, e.infoTrans) || !writePod(f, e.infoRot) || !writePod(f, isLoop)) {
      return false;
    }
  }

  uint32_t smCount = static_cast<uint32_t>(submaps_.size());
  if (!writePod(f, smCount)) return false;
  for (const auto& sm : submaps_) {
    uint32_t vCount = static_cast<uint32_t>(sm.voxels.size());
    if (!writePod(f, sm.anchorKfIdx) || !writeSE3(f, sm.T_world_submap) || !writePod(f, vCount)) {
      return false;
    }
    for (const auto& kv : sm.voxels) {
      const VoxelKey& k = kv.first;
      const Voxel& v = kv.second;
      if (!writePod(f, k.x) || !writePod(f, k.y) || !writePod(f, k.z) ||
          !writePod(f, v.x) || !writePod(f, v.y) || !writePod(f, v.z) ||
          !writePod(f, v.nx) || !writePod(f, v.ny) || !writePod(f, v.nz) ||
          !writePod(f, v.r) || !writePod(f, v.g) || !writePod(f, v.b) ||
          !writePod(f, v.weight)) {
        return false;
      }
    }
  }

  f.flush();
  f.close();
  return !f.fail();
}

bool MapBackend::loadMapBinary(const std::string& path) {
  std::ifstream f(path, std::ios::binary);
  if (!f.is_open()) return false;

  uint32_t magic = 0, ver = 0;
  float voxelSize = 0.0f;
  int loops = 0;
  if (!readPod(f, magic) || magic != kMapMagic) return false;
  if (!readPod(f, ver) || ver != kMapVersion) return false;
  if (!readPod(f, voxelSize) || !std::isfinite(voxelSize) || voxelSize < 0.005f || voxelSize > 1.0f) return false;
  if (!readPod(f, loops) || loops < 0) return false;

  uint32_t kfCount = 0;
  if (!readPod(f, kfCount) || kfCount > 100000) return false;
  std::vector<Keyframe> kfs(kfCount);
  for (uint32_t i = 0; i < kfCount; ++i) {
    uint32_t kpCount = 0;
    if (!readPod(f, kfs[i].stampSec) || !std::isfinite(kfs[i].stampSec) ||
        !readSE3(f, kfs[i].T_world_base) || !readPod(f, kpCount) || kpCount > 2000) {
      return false;
    }
    kfs[i].keypoints.resize(kpCount);
    for (uint32_t j = 0; j < kpCount; ++j) {
      auto& kp = kfs[i].keypoints[j];
      if (!readPod(f, kp.pCam.x) || !readPod(f, kp.pCam.y) || !readPod(f, kp.pCam.z) || !kp.pCam.isFinite()) {
        return false;
      }
      f.read(reinterpret_cast<char*>(kp.desc.data()), sizeof(kp.desc));
      if (!f) return false;
    }
    uint32_t lidarCount = 0;
    if (!readPod(f, lidarCount) || lidarCount > 512) return false;
    kfs[i].lidarPts.resize(lidarCount);
    for (uint32_t j = 0; j < lidarCount; ++j) {
      auto& lp = kfs[i].lidarPts[j];
      if (!readPod(f, lp.x) || !readPod(f, lp.y) || !readPod(f, lp.nx) || !readPod(f, lp.ny) ||
          !std::isfinite(lp.x) || !std::isfinite(lp.y) || !std::isfinite(lp.nx) || !std::isfinite(lp.ny)) {
        return false;
      }
    }
  }

  uint32_t edgeCount = 0;
  if (!readPod(f, edgeCount) || edgeCount > 500000) return false;
  std::vector<PoseGraphEdge> edges(edgeCount);
  for (uint32_t i = 0; i < edgeCount; ++i) {
    uint8_t isLoop = 0;
    if (!readPod(f, edges[i].fromIdx) || !readPod(f, edges[i].toIdx) ||
        !readSE3(f, edges[i].T_from_to) || !readPod(f, edges[i].infoTrans) ||
        !readPod(f, edges[i].infoRot) || !readPod(f, isLoop)) {
      return false;
    }
    if (edges[i].fromIdx < 0 || edges[i].toIdx < 0 ||
        static_cast<uint32_t>(edges[i].fromIdx) >= kfCount ||
        static_cast<uint32_t>(edges[i].toIdx) >= kfCount ||
        !std::isfinite(edges[i].infoTrans) || !std::isfinite(edges[i].infoRot) ||
        edges[i].infoTrans <= 0.0f || edges[i].infoRot <= 0.0f) {
      return false;
    }
    edges[i].isLoop = (isLoop != 0);
  }

  uint32_t smCount = 0;
  if (!readPod(f, smCount) || smCount > 50000) return false;
  std::vector<Submap> sms(smCount);
  size_t loadedVoxels = 0;
  for (uint32_t i = 0; i < smCount; ++i) {
    uint32_t vCount = 0;
    if (!readPod(f, sms[i].anchorKfIdx) || !readSE3(f, sms[i].T_world_submap) || !readPod(f, vCount)) {
      return false;
    }
    if (kfCount > 0 && (sms[i].anchorKfIdx < 0 || static_cast<uint32_t>(sms[i].anchorKfIdx) >= kfCount)) {
      return false;
    }
    if (vCount > maxVoxels_ || loadedVoxels + vCount > maxVoxels_) return false;
    sms[i].voxels.reserve(std::min<size_t>(vCount, 65536));
    for (uint32_t j = 0; j < vCount; ++j) {
      VoxelKey k{};
      Voxel v{};
      if (!readPod(f, k.x) || !readPod(f, k.y) || !readPod(f, k.z) ||
          !readPod(f, v.x) || !readPod(f, v.y) || !readPod(f, v.z) ||
          !readPod(f, v.nx) || !readPod(f, v.ny) || !readPod(f, v.nz) ||
          !readPod(f, v.r) || !readPod(f, v.g) || !readPod(f, v.b) ||
          !readPod(f, v.weight)) {
        return false;
      }
      if (!std::isfinite(v.x) || !std::isfinite(v.y) || !std::isfinite(v.z) ||
          !std::isfinite(v.nx) || !std::isfinite(v.ny) || !std::isfinite(v.nz) ||
          !std::isfinite(v.r) || !std::isfinite(v.g) || !std::isfinite(v.b)) {
        return false;
      }
      sms[i].voxels.emplace(k, v);
      extendBounds(sms[i], {v.x, v.y, v.z});
      ++loadedVoxels;
    }
  }

  voxelSizeM_ = voxelSize;
  invVoxelSize_ = 1.0f / voxelSize;
  loopCount_ = loops;
  lastLoopKfIdx_ = -1000;
  keyframes_ = std::move(kfs);
  edges_ = std::move(edges);
  submaps_ = std::move(sms);
  currentBasePose_ = keyframes_.empty() ? SE3::identity() : keyframes_.back().T_world_base;
  ++version_;
  ++staticVersion_;
  return true;
}

bool MapBackend::exportPly(const std::string& path, uint16_t minWeight) const {
  uint16_t effectiveMin = (keyframes_.size() <= 1) ? 1 : minWeight;

  size_t vertCount = 0;
  for (const auto& sm : submaps_) {
    for (const auto& kv : sm.voxels) {
      if (kv.second.weight >= effectiveMin) ++vertCount;
    }
  }

  std::ofstream f(path, std::ios::binary | std::ios::trunc);
  if (!f.is_open()) return false;

  std::ostringstream hdr;
  hdr << "ply\n"
      << "format binary_little_endian 1.0\n"
      << "comment Generated by ROSpider Tablet RGB-D VSLAM\n"
      << "element vertex " << vertCount << "\n"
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
  if (!f) return false;

  // Stream vertices in 64 KB chunks to avoid huge temporary allocations & per-vertex syscalls
  constexpr size_t kRecordBytes = 27;  // 6 * float + 3 * uint8
  constexpr size_t kBufCap = 2400 * kRecordBytes;
  std::vector<uint8_t> outBuf;
  outBuf.reserve(kBufCap);

  auto flushBuf = [&]() -> bool {
    if (outBuf.empty()) return true;
    f.write(reinterpret_cast<const char*>(outBuf.data()), static_cast<std::streamsize>(outBuf.size()));
    outBuf.clear();
    return static_cast<bool>(f);
  };

  for (const auto& sm : submaps_) {
    const SE3& T = sm.T_world_submap;
    for (const auto& kv : sm.voxels) {
      const Voxel& v = kv.second;
      if (v.weight < effectiveMin) continue;
      Vec3f pw = T.transform({v.x, v.y, v.z});
      Vec3f nw = (T.R * Vec3f{v.nx, v.ny, v.nz}).normalized();
      float floats[6] = {pw.x, pw.y, pw.z, nw.x, nw.y, nw.z};
      uint8_t cols[3] = {
          static_cast<uint8_t>(std::clamp(v.r, 0.0f, 255.0f)),
          static_cast<uint8_t>(std::clamp(v.g, 0.0f, 255.0f)),
          static_cast<uint8_t>(std::clamp(v.b, 0.0f, 255.0f)),
      };
      const uint8_t* fb = reinterpret_cast<const uint8_t*>(floats);
      outBuf.insert(outBuf.end(), fb, fb + sizeof(floats));
      outBuf.insert(outBuf.end(), cols, cols + sizeof(cols));
      if (outBuf.size() >= kBufCap && !flushBuf()) return false;
    }
  }
  if (!flushBuf()) return false;
  f.flush();
  f.close();
  return !f.fail();
}

}  // namespace vslam
