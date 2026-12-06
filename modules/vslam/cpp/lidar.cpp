#include "lidar.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <unordered_map>

namespace vslam {
namespace {

constexpr float kPi = 3.14159265358979323846f;
constexpr float kTwoPi = 2.0f * kPi;

inline uint64_t packCell2D(int32_t cx, int32_t cy) {
  return (static_cast<uint64_t>(static_cast<uint32_t>(cx)) << 32) |
         static_cast<uint64_t>(static_cast<uint32_t>(cy));
}

inline int32_t quant2D(float v, float invCell) {
  float s = std::clamp(v * invCell, -1e6f, 1e6f);
  return static_cast<int32_t>(std::floor(s));
}

inline float wrapPi(float a) {
  if (!std::isfinite(a)) return 0.0f;
  return std::remainder(a, kTwoPi);
}

bool solveSPD3x3(const double A[3][3], const double b[3], double x[3]) {
  double L[3][3] = {{0}};
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j <= i; ++j) {
      double sum = A[i][j];
      for (int k = 0; k < j; ++k) sum -= L[i][k] * L[j][k];
      if (i == j) {
        if (!std::isfinite(sum) || sum <= 1e-12) return false;
        L[i][j] = std::sqrt(sum);
      } else {
        L[i][j] = sum / L[j][j];
      }
    }
  }
  double y[3] = {0};
  for (int i = 0; i < 3; ++i) {
    double sum = b[i];
    for (int k = 0; k < i; ++k) sum -= L[i][k] * y[k];
    y[i] = sum / L[i][i];
  }
  for (int i = 2; i >= 0; --i) {
    double sum = y[i];
    for (int k = i + 1; k < 3; ++k) sum -= L[k][i] * x[k];
    x[i] = sum / L[i][i];
    if (!std::isfinite(x[i])) return false;
  }
  return true;
}

struct SpatialGrid2D {
  float invCell = 5.0f;
  std::unordered_map<uint64_t, uint32_t> head;
  std::vector<uint32_t> next;

  void build(const std::vector<LidarPoint2D>& pts, float cellSize) {
    invCell = 1.0f / std::max(0.05f, cellSize);
    head.clear();
    head.reserve(pts.size());
    next.assign(pts.size(), UINT32_MAX);
    for (uint32_t i = 0; i < static_cast<uint32_t>(pts.size()); ++i) {
      uint64_t k = packCell2D(quant2D(pts[i].x, invCell), quant2D(pts[i].y, invCell));
      auto it = head.find(k);
      if (it == head.end()) {
        head.emplace(k, i);
      } else {
        next[i] = it->second;
        it->second = i;
      }
    }
  }

  int findNearest(const std::vector<LidarPoint2D>& pts, float qx, float qy, float maxDistSq, float& outDistSq) const {
    const int32_t cx = quant2D(qx, invCell);
    const int32_t cy = quant2D(qy, invCell);
    int bestIdx = -1;
    float bestD2 = maxDistSq;
    for (int32_t dy = -1; dy <= 1; ++dy) {
      for (int32_t dx = -1; dx <= 1; ++dx) {
        auto it = head.find(packCell2D(cx + dx, cy + dy));
        if (it == head.end()) continue;
        for (uint32_t idx = it->second; idx != UINT32_MAX; idx = next[idx]) {
          float ex = pts[idx].x - qx;
          float ey = pts[idx].y - qy;
          float d2 = ex * ex + ey * ey;
          if (d2 < bestD2) {
            bestD2 = d2;
            bestIdx = static_cast<int>(idx);
          }
        }
      }
    }
    outDistSq = bestD2;
    return bestIdx;
  }
};

}  // namespace

bool buildLidarScan2D(
    const RosLaserScan& raw,
    const SE3& T_base_lidar,
    float minRangeM,
    float maxRangeM,
    LidarScan2D& out) {
  out.pts.clear();
  out.stampSec = raw.stampSec;
  out.zHeight = std::isfinite(T_base_lidar.t.z) ? T_base_lidar.t.z : 0.16f;

  if (raw.ranges.empty() || !std::isfinite(raw.angleMin) || !std::isfinite(raw.angleIncrement) ||
      std::abs(raw.angleIncrement) < 1e-6f || !T_base_lidar.isFinite()) {
    return false;
  }

  if (!std::isfinite(minRangeM) || !std::isfinite(maxRangeM) || maxRangeM <= 0.05f) {
    return false;
  }
  float rMin = std::max(0.05f, minRangeM);
  if (std::isfinite(raw.rangeMin) && raw.rangeMin > rMin) rMin = raw.rangeMin;
  float rMax = maxRangeM;
  if (std::isfinite(raw.rangeMax) && raw.rangeMax > 0.0f) rMax = std::min(rMax, raw.rangeMax);
  if (!std::isfinite(rMin) || !std::isfinite(rMax) || rMin >= rMax) return false;

  const size_t N = raw.ranges.size();
  std::vector<LidarPoint2D> dense;
  dense.reserve(N);

  for (size_t i = 0; i < N; ++i) {
    float r = raw.ranges[i];
    if (!std::isfinite(r) || r < rMin || r > rMax) continue;
    float a = raw.angleMin + static_cast<float>(i) * raw.angleIncrement;
    Vec3f pLidar{r * std::cos(a), r * std::sin(a), 0.0f};
    Vec3f pBase = T_base_lidar.transform(pLidar);
    if (!std::isfinite(pBase.x) || !std::isfinite(pBase.y)) continue;
    LidarPoint2D pt;
    pt.x = pBase.x;
    pt.y = pBase.y;
    dense.push_back(pt);
  }

  if (dense.size() < 12) return false;

  // Compute local 2D surface normals from immediate angular neighbors (rejecting depth jumps > 0.28 m)
  const size_t M = dense.size();
  const float maxNeighborDistSq = 0.28f * 0.28f;
  for (size_t i = 0; i < M; ++i) {
    const auto& p = dense[i];
    const auto& prev = dense[(i + M - 1) % M];
    const auto& next = dense[(i + 1) % M];
    float dPrevSq = (p.x - prev.x) * (p.x - prev.x) + (p.y - prev.y) * (p.y - prev.y);
    float dNextSq = (next.x - p.x) * (next.x - p.x) + (next.y - p.y) * (next.y - p.y);

    float tx = 0.0f, ty = 0.0f;
    if (dPrevSq <= maxNeighborDistSq && dNextSq <= maxNeighborDistSq) {
      tx = next.x - prev.x;
      ty = next.y - prev.y;
    } else if (dNextSq <= maxNeighborDistSq) {
      tx = next.x - p.x;
      ty = next.y - p.y;
    } else if (dPrevSq <= maxNeighborDistSq) {
      tx = p.x - prev.x;
      ty = p.y - prev.y;
    }

    float len = std::sqrt(tx * tx + ty * ty);
    if (len > 0.01f) {
      float nx = -ty / len;
      float ny = tx / len;
      // Orient normal toward the LiDAR sensor origin
      if (nx * (T_base_lidar.t.x - p.x) + ny * (T_base_lidar.t.y - p.y) < 0.0f) {
        nx = -nx;
        ny = -ny;
      }
      dense[i].nx = nx;
      dense[i].ny = ny;
    }
  }

  // Keep up to 360 evenly spaced beams in angular order
  constexpr size_t kMaxScanPts = 360;
  if (dense.size() <= kMaxScanPts) {
    out.pts = std::move(dense);
  } else {
    out.pts.reserve(kMaxScanPts);
    for (size_t k = 0; k < kMaxScanPts; ++k) {
      size_t idx = (k * dense.size()) / kMaxScanPts;
      out.pts.push_back(dense[idx]);
    }
  }
  return out.pts.size() >= 12;
}

void downsampleScanForKeyframe(const LidarScan2D& scan, std::vector<LidarPoint2D>& out, size_t maxPts) {
  out.clear();
  if (scan.pts.empty() || maxPts == 0) return;
  if (scan.pts.size() <= maxPts) {
    out = scan.pts;
    return;
  }
  out.reserve(maxPts);
  for (size_t k = 0; k < maxPts; ++k) {
    size_t idx = (k * scan.pts.size()) / maxPts;
    out.push_back(scan.pts[idx]);
  }
}

bool matchScanToReference2D(
    const std::vector<LidarPoint2D>& refPts,
    const LidarScan2D& curScan,
    float initDx,
    float initDy,
    float initDyaw,
    float maxCorrDistM,
    int maxIters,
    LidarMatchResult& out) {
  out = LidarMatchResult{};
  out.dx = initDx;
  out.dy = initDy;
  out.dyaw = initDyaw;

  if (refPts.size() < 12 || curScan.pts.size() < 12 ||
      !std::isfinite(initDx) || !std::isfinite(initDy) || !std::isfinite(initDyaw) ||
      !std::isfinite(maxCorrDistM) || maxCorrDistM <= 0.02f) {
    return false;
  }

  const float cellSize = std::max(0.15f, maxCorrDistM);
  SpatialGrid2D grid;
  grid.build(refPts, cellSize);

  float tx = initDx;
  float ty = initDy;
  float yaw = wrapPi(initDyaw);

  float bestTx = tx, bestTy = ty, bestYaw = yaw;
  int bestInliers = 0;
  float bestRmse = 1e9f;
  float bestMinTransEig = 0.0f;

  const float maxDistSq = maxCorrDistM * maxCorrDistM;
  constexpr float kHuber = 0.05f;
  const int minInliers = std::max(16, static_cast<int>(curScan.pts.size() / 4));

  // Run maxIters GN updates + 1 final evaluation pass at the post-step pose
  for (int iter = 0; iter <= maxIters; ++iter) {
    const float c = std::cos(yaw);
    const float s = std::sin(yaw);

    double H[3][3] = {{0}};
    double g[3] = {0};
    int inliers = 0;
    double sqErr = 0.0;

    for (const auto& p : curScan.pts) {
      const float rx = c * p.x - s * p.y;
      const float ry = s * p.x + c * p.y;
      const float wx = rx + tx;
      const float wy = ry + ty;

      float d2 = 0.0f;
      int idx = grid.findNearest(refPts, wx, wy, maxDistSq, d2);
      if (idx < 0) continue;

      const auto& q = refPts[idx];
      const float qnSq = q.nx * q.nx + q.ny * q.ny;
      if (qnSq > 0.5f) {
        const float pnSq = p.nx * p.nx + p.ny * p.ny;
        if (pnSq > 0.5f) {
          float rnx = c * p.nx - s * p.ny;
          float rny = s * p.nx + c * p.ny;
          if (rnx * q.nx + rny * q.ny < 0.45f) continue;
        }

        const float res = q.nx * (wx - q.x) + q.ny * (wy - q.y);
        const float absRes = std::abs(res);
        const float w = (absRes <= kHuber) ? 1.0f : (kHuber / absRes);

        const double J[3] = {q.nx, q.ny, -q.nx * ry + q.ny * rx};
        for (int a = 0; a < 3; ++a) {
          g[a] -= w * J[a] * res;
          for (int b = a; b < 3; ++b) H[a][b] += w * J[a] * J[b];
        }
        ++inliers;
        sqErr += res * res;
      } else {
        // Point-to-point fallback for isolated corners/posts
        const float ex = wx - q.x;
        const float ey = wy - q.y;
        const float dist = std::sqrt(d2);
        const float w = 0.25f * ((dist <= kHuber) ? 1.0f : (kHuber / std::max(dist, 1e-4f)));

        const double Jx[3] = {1.0, 0.0, -ry};
        const double Jy[3] = {0.0, 1.0, rx};
        for (int a = 0; a < 3; ++a) {
          g[a] -= w * (Jx[a] * ex + Jy[a] * ey);
          for (int b = a; b < 3; ++b) H[a][b] += w * (Jx[a] * Jx[b] + Jy[a] * Jy[b]);
        }
        ++inliers;
        sqErr += d2;
      }
    }

    if (inliers < minInliers) break;
    const float rmse = static_cast<float>(std::sqrt(sqErr / inliers));
    const double trH = H[0][0] + H[1][1];
    const double diffH = H[0][0] - H[1][1];
    const double minEig = 0.5 * (trH - std::sqrt(diffH * diffH + 4.0 * H[0][1] * H[0][1]));

    const bool betterRmse = (rmse < bestRmse) && (inliers >= (bestInliers * 85) / 100);
    const bool betterSupport = (inliers > bestInliers) && (rmse < bestRmse * 1.05f);
    if (bestInliers == 0 || betterRmse || betterSupport) {
      bestTx = tx;
      bestTy = ty;
      bestYaw = yaw;
      bestInliers = inliers;
      bestRmse = rmse;
      bestMinTransEig = static_cast<float>(std::max(0.0, minEig));
    }

    if (iter == maxIters) break;

    for (int a = 0; a < 3; ++a) {
      for (int b = 0; b < a; ++b) H[a][b] = H[b][a];
      H[a][a] += 2e-2;
    }

    double step[3] = {0};
    if (!solveSPD3x3(H, g, step)) break;

    float dtx = std::clamp(static_cast<float>(step[0]), -0.35f, 0.35f);
    float dty = std::clamp(static_cast<float>(step[1]), -0.35f, 0.35f);
    float dth = std::clamp(static_cast<float>(step[2]), -0.35f, 0.35f);
    tx += dtx;
    ty += dty;
    yaw = wrapPi(yaw + dth);

    if (std::sqrt(dtx * dtx + dty * dty) + std::abs(dth) < 1e-4f) break;
  }

  if (bestInliers >= minInliers && bestRmse < 0.08f &&
      std::isfinite(bestTx) && std::isfinite(bestTy) && std::isfinite(bestYaw)) {
    out.dx = bestTx;
    out.dy = bestTy;
    out.dyaw = bestYaw;
    out.inliers = bestInliers;
    out.rmseM = bestRmse;
    out.minTransEig = bestMinTransEig;
    out.ok = true;
    return true;
  }
  return false;
}

bool matchScanLoopClosure360(
    const std::vector<LidarPoint2D>& candPts,
    const LidarScan2D& curScan,
    float initDx,
    float initDy,
    float initDyaw,
    LidarMatchResult& out) {
  out = LidarMatchResult{};
  if (candPts.size() < 32 || curScan.pts.size() < 32 ||
      !std::isfinite(initDx) || !std::isfinite(initDy) || !std::isfinite(initDyaw)) {
    return false;
  }

  // Build coarse 2D score table (14 cm cells, center=2, 4-neighbors=1)
  constexpr float kCoarseCell = 0.14f;
  const float invCell = 1.0f / kCoarseCell;
  std::unordered_map<uint64_t, uint8_t> occ;
  occ.reserve(candPts.size() * 4);
  for (const auto& p : candPts) {
    int32_t cx = quant2D(p.x, invCell);
    int32_t cy = quant2D(p.y, invCell);
    occ[packCell2D(cx, cy)] = 2;
    const int32_t nb[4][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
    for (const auto& d : nb) {
      auto& v = occ[packCell2D(cx + d[0], cy + d[1])];
      if (v < 1) v = 1;
    }
  }

  // Subsample query points to <= 120 for ultra-fast coarse correlation
  std::vector<LidarPoint2D> query;
  downsampleScanForKeyframe(curScan, query, 120);

  struct Hyp {
    float dx;
    float dy;
    float yaw;
    int score;
  };
  constexpr int kNumYaws = 24;
  std::vector<Hyp> hyps;
  hyps.reserve(kNumYaws);

  // Evaluate 24 headings x 3x3 local translation offsets (±0.40 m around prior)
  for (int yi = 0; yi < kNumYaws; ++yi) {
    const float yaw = wrapPi(initDyaw + static_cast<float>(yi) * (kTwoPi / kNumYaws));
    const float c = std::cos(yaw);
    const float s = std::sin(yaw);

    std::vector<std::pair<float, float>> rot(query.size());
    for (size_t i = 0; i < query.size(); ++i) {
      rot[i] = {c * query[i].x - s * query[i].y, s * query[i].x + c * query[i].y};
    }

    int bestScoreForYaw = -1;
    float bestDx = initDx, bestDy = initDy;
    for (int ox = -1; ox <= 1; ++ox) {
      for (int oy = -1; oy <= 1; ++oy) {
        const float tx = initDx + ox * 0.40f;
        const float ty = initDy + oy * 0.40f;
        int sc = 0;
        for (const auto& rp : rot) {
          auto it = occ.find(packCell2D(quant2D(rp.first + tx, invCell), quant2D(rp.second + ty, invCell)));
          if (it != occ.end()) sc += it->second;
        }
        if (sc > bestScoreForYaw) {
          bestScoreForYaw = sc;
          bestDx = tx;
          bestDy = ty;
        }
      }
    }
    hyps.push_back({bestDx, bestDy, yaw, bestScoreForYaw});
  }

  std::sort(hyps.begin(), hyps.end(), [](const Hyp& a, const Hyp& b) { return a.score > b.score; });

  const int minLoopInliers = std::max(32, static_cast<int>((curScan.pts.size() * 45) / 100));
  constexpr float kMinCorridorTransEig = 6.0f;  // rejects rank-deficient straight corridors

  // Refine up to 4 well-separated yaw peaks so symmetric rooms are detected and rejected cleanly
  std::vector<float> testedYaws;
  std::vector<LidarMatchResult> accepted;
  for (size_t i = 0; i < hyps.size() && testedYaws.size() < 4; ++i) {
    if (hyps[i].score < static_cast<int>(query.size()) / 3) break;
    bool tooClose = false;
    for (float ty : testedYaws) {
      if (std::abs(wrapPi(hyps[i].yaw - ty)) < 0.40f) {
        tooClose = true;
        break;
      }
    }
    if (tooClose) continue;
    testedYaws.push_back(hyps[i].yaw);

    LidarMatchResult res;
    if (matchScanToReference2D(candPts, curScan, hyps[i].dx, hyps[i].dy, hyps[i].yaw, 0.45f, 14, res)) {
      if (res.inliers >= minLoopInliers && res.rmseM < 0.055f && res.minTransEig >= kMinCorridorTransEig) {
        accepted.push_back(res);
      }
    }
  }

  if (accepted.empty()) return false;

  std::sort(accepted.begin(), accepted.end(), [](const LidarMatchResult& a, const LidarMatchResult& b) {
    if (a.inliers != b.inliers) return a.inliers > b.inliers;
    return a.rmseM < b.rmseM;
  });

  const LidarMatchResult& best = accepted[0];
  // Reject rotationally ambiguous symmetric rooms where a distinct heading matches nearly as well
  for (size_t i = 1; i < accepted.size(); ++i) {
    if (std::abs(wrapPi(accepted[i].dyaw - best.dyaw)) > 0.35f &&
        accepted[i].inliers >= (best.inliers * 90) / 100 &&
        accepted[i].rmseM <= best.rmseM * 1.15f + 0.005f) {
      return false;
    }
  }

  out = best;
  return true;
}

}  // namespace vslam
