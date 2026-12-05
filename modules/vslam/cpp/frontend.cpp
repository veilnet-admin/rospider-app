#include "frontend.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace vslam {
namespace {

struct BriefPattern {
  int8_t x1[256];
  int8_t y1[256];
  int8_t x2[256];
  int8_t y2[256];

  BriefPattern() {
    uint32_t s = 0x5A17BEEFu;
    auto next = [&]() -> int8_t {
      s = s * 1664525u + 1013904223u;
      int a = static_cast<int>((s >> 16) % 13) - 6;
      s = s * 1664525u + 1013904223u;
      int b = static_cast<int>((s >> 16) % 11) - 5;
      return static_cast<int8_t>(a + b);
    };
    for (int i = 0; i < 256; ++i) {
      x1[i] = next();
      y1[i] = next();
      x2[i] = next();
      y2[i] = next();
      if (x1[i] == x2[i] && y1[i] == y2[i]) {
        x2[i] = static_cast<int8_t>((x2[i] + 3) % 11);
      }
    }
  }
};

const BriefPattern& briefPattern() {
  static const BriefPattern p;
  return p;
}

inline int hamming256(const std::array<uint64_t, 4>& a, const std::array<uint64_t, 4>& b) {
  return __builtin_popcountll(a[0] ^ b[0]) +
         __builtin_popcountll(a[1] ^ b[1]) +
         __builtin_popcountll(a[2] ^ b[2]) +
         __builtin_popcountll(a[3] ^ b[3]);
}

constexpr int kFastDx[16] = {0, 1, 2, 3, 3, 3, 2, 1, 0, -1, -2, -3, -3, -3, -2, -1};
constexpr int kFastDy[16] = {-3, -3, -2, -1, 0, 1, 2, 3, 3, 3, 2, 1, 0, -1, -2, -3};

float fast9Score(const uint8_t* img, int w, int x, int y, int threshold) {
  const int c = img[y * w + x];
  const int hi = c + threshold;
  const int lo = c - threshold;

  int p0 = img[(y - 3) * w + x];
  int p4 = img[y * w + (x + 3)];
  int p8 = img[(y + 3) * w + x];
  int p12 = img[y * w + (x - 3)];
  int hiCount = (p0 > hi) + (p4 > hi) + (p8 > hi) + (p12 > hi);
  int loCount = (p0 < lo) + (p4 < lo) + (p8 < lo) + (p12 < lo);
  if (hiCount < 3 && loCount < 3) return 0.0f;

  int ring[16];
  for (int i = 0; i < 16; ++i) {
    ring[i] = img[(y + kFastDy[i]) * w + (x + kFastDx[i])];
  }

  int bestHi = 0, runHi = 0;
  int bestLo = 0, runLo = 0;
  int score = 0;
  for (int i = 0; i < 32; ++i) {
    int v = ring[i & 15];
    if (v > hi) {
      if (++runHi > bestHi) bestHi = runHi;
    } else {
      runHi = 0;
    }
    if (v < lo) {
      if (++runLo > bestLo) bestLo = runLo;
    } else {
      runLo = 0;
    }
  }
  if (bestHi < 9 && bestLo < 9) return 0.0f;
  for (int i = 0; i < 16; ++i) score += std::abs(ring[i] - c);
  return static_cast<float>(score);
}

// Fast unrolled 3x3 box sum; caller guarantees 1 <= x <= w-2 and 1 <= y <= h-2.
inline int sampleBox3x3Unchecked(const uint8_t* gray, int w, int x, int y) {
  const uint8_t* r0 = gray + (y - 1) * w + x;
  const uint8_t* r1 = r0 + w;
  const uint8_t* r2 = r1 + w;
  return r0[-1] + r0[0] + r0[1] +
         r1[-1] + r1[0] + r1[1] +
         r2[-1] + r2[0] + r2[1];
}

void computeRbrief(const uint8_t* gray, int w, int h, int cx, int cy, std::array<uint64_t, 4>& desc) {
  // Intensity centroid orientation over radius 6
  float m10 = 0.0f, m01 = 0.0f;
  for (int dy = -6; dy <= 6; ++dy) {
    const uint8_t* row = gray + (cy + dy) * w + cx;
    for (int dx = -6; dx <= 6; ++dx) {
      if (dx * dx + dy * dy <= 36) {
        float val = static_cast<float>(row[dx]);
        m10 += dx * val;
        m01 += dy * val;
      }
    }
  }
  float angle = std::atan2(m01, m10);
  float ca = std::cos(angle);
  float sa = std::sin(angle);

  const auto& pat = briefPattern();
  desc = {0, 0, 0, 0};
  const int maxX = w - 2;
  const int maxY = h - 2;
  for (int i = 0; i < 256; ++i) {
    int rx1 = std::clamp(cx + static_cast<int>(std::lround(pat.x1[i] * ca - pat.y1[i] * sa)), 1, maxX);
    int ry1 = std::clamp(cy + static_cast<int>(std::lround(pat.x1[i] * sa + pat.y1[i] * ca)), 1, maxY);
    int rx2 = std::clamp(cx + static_cast<int>(std::lround(pat.x2[i] * ca - pat.y2[i] * sa)), 1, maxX);
    int ry2 = std::clamp(cy + static_cast<int>(std::lround(pat.x2[i] * sa + pat.y2[i] * ca)), 1, maxY);
    if (sampleBox3x3Unchecked(gray, w, rx1, ry1) < sampleBox3x3Unchecked(gray, w, rx2, ry2)) {
      desc[i >> 6] |= (uint64_t(1) << (i & 63));
    }
  }
}

inline uint16_t readU16LE(const uint8_t* p) {
  return static_cast<uint16_t>(uint16_t(p[0]) | (uint16_t(p[1]) << 8));
}

}  // namespace

bool buildRgbdFrame(
    double stampSec,
    const uint8_t* rawRgb,
    uint32_t rgbStepBytes,
    int rawWidth,
    int rawHeight,
    bool isBgr,
    const uint8_t* rawDepthBytes,
    uint32_t depthStepBytes,
    const Intrinsics& fullK,
    float minDepthM,
    float maxDepthM,
    RgbdFrame& out) {
  constexpr int kMargin = 14;
  constexpr int kGridX = 8;
  constexpr int kGridY = 5;

  const int w = rawWidth / 2;
  const int h = rawHeight / 2;
  if (!rawRgb || !rawDepthBytes || rawWidth < 2 * (2 * kMargin + kGridX) || rawHeight < 2 * (2 * kMargin + kGridY)) {
    return false;
  }
  if (!std::isfinite(fullK.fx) || !std::isfinite(fullK.fy) || fullK.fx <= 1.0f || fullK.fy <= 1.0f) {
    return false;
  }
  if (rgbStepBytes < static_cast<uint32_t>(rawWidth) * 3u || depthStepBytes < static_cast<uint32_t>(rawWidth) * 2u) {
    return false;
  }

  out.stampSec = stampSec;
  out.width = w;
  out.height = h;
  out.K = {w, h, fullK.fx * 0.5f, fullK.fy * 0.5f, (fullK.cx - 0.5f) * 0.5f, (fullK.cy - 0.5f) * 0.5f};

  const size_t n = static_cast<size_t>(w) * h;
  out.gray.resize(n);
  out.rgb.resize(n * 3);
  out.depth.assign(n, 0.0f);
  out.vertices.assign(n, Vec3f{0, 0, 0});
  out.normals.assign(n, Vec3f{0, 0, 0});
  out.keypoints.clear();

  const uint16_t minMm = static_cast<uint16_t>(std::clamp(minDepthM * 1000.0f, 1.0f, 65000.0f));
  const uint16_t maxMm = static_cast<uint16_t>(std::clamp(maxDepthM * 1000.0f, 2.0f, 65000.0f));

  const float invFx = 1.0f / out.K.fx;
  const float invFy = 1.0f / out.K.fy;

  // 2x2 downsample RGB (box) and Depth (valid median with edge-jump rejection)
  for (int y = 0; y < h; ++y) {
    const int sy = y * 2;
    const uint8_t* rgbRow0 = rawRgb + static_cast<size_t>(sy) * rgbStepBytes;
    const uint8_t* rgbRow1 = rgbRow0 + rgbStepBytes;
    const uint8_t* depRow0 = rawDepthBytes + static_cast<size_t>(sy) * depthStepBytes;
    const uint8_t* depRow1 = depRow0 + depthStepBytes;

    for (int x = 0; x < w; ++x) {
      const int sx = x * 2;
      const uint8_t* c00 = rgbRow0 + sx * 3;
      const uint8_t* c01 = c00 + 3;
      const uint8_t* c10 = rgbRow1 + sx * 3;
      const uint8_t* c11 = c10 + 3;

      int rSum, gSum, bSum;
      if (isBgr) {
        bSum = c00[0] + c01[0] + c10[0] + c11[0];
        gSum = c00[1] + c01[1] + c10[1] + c11[1];
        rSum = c00[2] + c01[2] + c10[2] + c11[2];
      } else {
        rSum = c00[0] + c01[0] + c10[0] + c11[0];
        gSum = c00[1] + c01[1] + c10[1] + c11[1];
        bSum = c00[2] + c01[2] + c10[2] + c11[2];
      }

      uint16_t dVals[4];
      int dCount = 0;
      const uint16_t dRaw[4] = {
          readU16LE(depRow0 + sx * 2),
          readU16LE(depRow0 + (sx + 1) * 2),
          readU16LE(depRow1 + sx * 2),
          readU16LE(depRow1 + (sx + 1) * 2),
      };
      for (int k = 0; k < 4; ++k) {
        if (dRaw[k] >= minMm && dRaw[k] <= maxMm) dVals[dCount++] = dRaw[k];
      }

      const size_t idx = static_cast<size_t>(y) * w + x;
      const uint8_t R = static_cast<uint8_t>(rSum >> 2);
      const uint8_t G = static_cast<uint8_t>(gSum >> 2);
      const uint8_t B = static_cast<uint8_t>(bSum >> 2);
      out.rgb[idx * 3 + 0] = R;
      out.rgb[idx * 3 + 1] = G;
      out.rgb[idx * 3 + 2] = B;
      out.gray[idx] = static_cast<uint8_t>((77 * R + 150 * G + 29 * B) >> 8);

      if (dCount >= 2) {
        for (int a = 1; a < dCount; ++a) {
          uint16_t key = dVals[a];
          int b = a - 1;
          while (b >= 0 && dVals[b] > key) {
            dVals[b + 1] = dVals[b];
            --b;
          }
          dVals[b + 1] = key;
        }
        if (dVals[dCount - 1] - dVals[0] <= 80) {
          float z = static_cast<float>(dVals[dCount / 2]) * 0.001f;
          out.depth[idx] = z;
          out.vertices[idx] = {
              (static_cast<float>(x) - out.K.cx) * z * invFx,
              (static_cast<float>(y) - out.K.cy) * z * invFy,
              z,
          };
        }
      }
    }
  }

  // Surface normals via central differences with depth-discontinuity rejection
  for (int y = 1; y < h - 1; ++y) {
    for (int x = 1; x < w - 1; ++x) {
      const size_t idx = static_cast<size_t>(y) * w + x;
      const float z = out.depth[idx];
      if (z <= 0.0f) continue;
      const float zL = out.depth[idx - 1];
      const float zR = out.depth[idx + 1];
      const float zU = out.depth[idx - w];
      const float zD = out.depth[idx + w];
      if (zL <= 0.0f || zR <= 0.0f || zU <= 0.0f || zD <= 0.0f) continue;
      if (std::abs(zR - zL) > 0.15f || std::abs(zD - zU) > 0.15f) continue;

      Vec3f dx = out.vertices[idx + 1] - out.vertices[idx - 1];
      Vec3f dy = out.vertices[idx + w] - out.vertices[idx - w];
      Vec3f nrm = dy.cross(dx);
      float len = nrm.norm();
      if (len > 1e-6f) {
        nrm = nrm / len;
        if (nrm.z > 0.0f) nrm = nrm * -1.0f;
        out.normals[idx] = nrm;
      }
    }
  }

  // Grid-bucketed FAST-9 + rBRIEF keypoints with valid metric depth
  constexpr int kMaxPerCell = 8;
  constexpr int kFastThresh = 16;

  out.scoreScratch.assign(n, 0.0f);
  for (int y = kMargin; y < h - kMargin; ++y) {
    for (int x = kMargin; x < w - kMargin; ++x) {
      const size_t idx = static_cast<size_t>(y) * w + x;
      if (out.depth[idx] <= 0.0f) continue;
      out.scoreScratch[idx] = fast9Score(out.gray.data(), w, x, y, kFastThresh);
    }
  }

  const int cellW = (w - 2 * kMargin) / kGridX;
  const int cellH = (h - 2 * kMargin) / kGridY;

  struct Cand { int x; int y; float s; };
  std::vector<Cand> cellCands;
  cellCands.reserve(64);

  for (int gy = 0; gy < kGridY; ++gy) {
    int y0 = kMargin + gy * cellH;
    int y1 = (gy == kGridY - 1) ? (h - kMargin) : (y0 + cellH);
    for (int gx = 0; gx < kGridX; ++gx) {
      int x0 = kMargin + gx * cellW;
      int x1 = (gx == kGridX - 1) ? (w - kMargin) : (x0 + cellW);
      cellCands.clear();
      for (int y = y0; y < y1; ++y) {
        for (int x = x0; x < x1; ++x) {
          float s = out.scoreScratch[static_cast<size_t>(y) * w + x];
          if (s <= 0.0f) continue;
          bool isMax = true;
          for (int ny = -1; ny <= 1 && isMax; ++ny) {
            for (int nx = -1; nx <= 1; ++nx) {
              if (nx == 0 && ny == 0) continue;
              if (out.scoreScratch[static_cast<size_t>(y + ny) * w + (x + nx)] > s) {
                isMax = false;
                break;
              }
            }
          }
          if (isMax) cellCands.push_back({x, y, s});
        }
      }
      if (cellCands.size() > kMaxPerCell) {
        std::partial_sort(
            cellCands.begin(),
            cellCands.begin() + kMaxPerCell,
            cellCands.end(),
            [](const Cand& a, const Cand& b) { return a.s > b.s; });
        cellCands.resize(kMaxPerCell);
      }
      for (const auto& c : cellCands) {
        Keypoint3D kp;
        kp.pCam = out.vertices[static_cast<size_t>(c.y) * w + c.x];
        computeRbrief(out.gray.data(), w, h, c.x, c.y, kp.desc);
        out.keypoints.push_back(kp);
      }
    }
  }
  return true;
}

bool matchKeypointsRansac(
    const std::vector<Keypoint3D>& refKps,
    const std::vector<Keypoint3D>& curKps,
    float inlierThreshM,
    int maxIters,
    int minInliers,
    SE3& outT_ref_cur,
    int& outInliers,
    float& outRmse) {
  outInliers = 0;
  outRmse = 0.0f;
  if (minInliers < 3 || refKps.size() < static_cast<size_t>(minInliers) ||
      curKps.size() < static_cast<size_t>(minInliers)) {
    return false;
  }

  // Brute-force Hamming matching with Lowe ratio 0.85 (integer arithmetic: 20 * best <= 17 * second)
  std::vector<Vec3f> matchedCur;
  std::vector<Vec3f> matchedRef;
  matchedCur.reserve(curKps.size());
  matchedRef.reserve(curKps.size());

  for (size_t i = 0; i < curKps.size(); ++i) {
    int bestD = 256, secondD = 256, bestJ = -1;
    for (size_t j = 0; j < refKps.size(); ++j) {
      int d = hamming256(curKps[i].desc, refKps[j].desc);
      if (d < bestD) {
        secondD = bestD;
        bestD = d;
        bestJ = static_cast<int>(j);
      } else if (d < secondD) {
        secondD = d;
      }
    }
    if (bestJ >= 0 && bestD <= 64 && bestD * 20 <= secondD * 17) {
      matchedCur.push_back(curKps[i].pCam);
      matchedRef.push_back(refKps[bestJ].pCam);
    }
  }

  const size_t M = matchedCur.size();
  if (static_cast<int>(M) < minInliers) return false;

  const float threshSq = inlierThreshM * inlierThreshM;
  const float edgeTol = inlierThreshM * 1.5f;
  const int earlyExitCount = std::max(minInliers, static_cast<int>(M * 3 / 4));
  uint32_t rng = 0x13579BDFu;
  auto randIdx = [&]() -> size_t {
    rng = rng * 1664525u + 1013904223u;
    return (rng >> 8) % M;
  };

  SE3 bestT = SE3::identity();
  int bestCount = 0;
  std::vector<Vec3f> s3(3), d3(3);

  for (int it = 0; it < maxIters; ++it) {
    size_t i0 = randIdx();
    size_t i1 = randIdx();
    size_t i2 = randIdx();
    if (i0 == i1 || i1 == i2 || i0 == i2) continue;

    s3[0] = matchedCur[i0]; s3[1] = matchedCur[i1]; s3[2] = matchedCur[i2];
    d3[0] = matchedRef[i0]; d3[1] = matchedRef[i1]; d3[2] = matchedRef[i2];

    // Check all 3 triangle side lengths + non-collinearity before solving Horn/Kabsch
    float ds01 = (s3[1] - s3[0]).norm(), dd01 = (d3[1] - d3[0]).norm();
    if (ds01 < 0.05f || dd01 < 0.05f || std::abs(ds01 - dd01) > edgeTol) continue;
    float ds12 = (s3[2] - s3[1]).norm(), dd12 = (d3[2] - d3[1]).norm();
    if (ds12 < 0.05f || dd12 < 0.05f || std::abs(ds12 - dd12) > edgeTol) continue;
    float ds02 = (s3[2] - s3[0]).norm(), dd02 = (d3[2] - d3[0]).norm();
    if (ds02 < 0.05f || dd02 < 0.05f || std::abs(ds02 - dd02) > edgeTol) continue;
    if ((s3[1] - s3[0]).cross(s3[2] - s3[0]).normSq() < 1e-4f) continue;

    SE3 cand;
    if (!estimateRigid3D(s3, d3, cand)) continue;

    int count = 0;
    for (size_t k = 0; k < M; ++k) {
      if ((cand.transform(matchedCur[k]) - matchedRef[k]).normSq() <= threshSq) ++count;
    }
    if (count > bestCount) {
      bestCount = count;
      bestT = cand;
      if (bestCount >= earlyExitCount) break;
    }
  }

  if (bestCount < minInliers) return false;

  std::vector<Vec3f> inSrc, inDst;
  inSrc.reserve(bestCount);
  inDst.reserve(bestCount);
  for (size_t k = 0; k < M; ++k) {
    if ((bestT.transform(matchedCur[k]) - matchedRef[k]).normSq() <= threshSq) {
      inSrc.push_back(matchedCur[k]);
      inDst.push_back(matchedRef[k]);
    }
  }
  if (static_cast<int>(inSrc.size()) < minInliers) return false;
  if (!estimateRigid3D(inSrc, inDst, outT_ref_cur)) return false;

  double sqErr = 0.0;
  for (size_t k = 0; k < inSrc.size(); ++k) {
    sqErr += (outT_ref_cur.transform(inSrc[k]) - inDst[k]).normSq();
  }
  outInliers = static_cast<int>(inSrc.size());
  outRmse = static_cast<float>(std::sqrt(sqErr / inSrc.size()));
  return std::isfinite(outRmse);
}

void refinePoseIcp(
    const RgbdFrame& ref,
    const RgbdFrame& cur,
    const SE3& T_init,
    const SE3& T_prior,
    float priorTransWeight,
    float priorRotWeight,
    SE3& outT_ref_cur,
    int& outInliers,
    float& outRmse) {
  outT_ref_cur = T_init;
  outInliers = 0;
  outRmse = 0.0f;
  if (ref.width < 4 || ref.height < 4 || cur.width < 4 || cur.height < 4) return;

  SE3 T = T_init;
  SE3 bestT = T_init;
  int bestInliers = 0;
  float bestRmse = 1e9f;

  constexpr int kStep = 4;
  constexpr int kIters = 6;
  constexpr float kMaxDistSq = 0.12f * 0.12f;
  constexpr float kMinCosNorm = 0.75f;
  constexpr float kHuber = 0.03f;

  const int rw = ref.width;
  const int rh = ref.height;
  const float fx = ref.K.fx, fy = ref.K.fy, cx = ref.K.cx, cy = ref.K.cy;

  for (int iter = 0; iter < kIters; ++iter) {
    double H[6][6] = {{0}};
    double g[6] = {0};
    int inliers = 0;
    double sqSum = 0.0;

    for (int y = 2; y < cur.height - 2; y += kStep) {
      for (int x = 2; x < cur.width - 2; x += kStep) {
        const size_t cIdx = static_cast<size_t>(y) * cur.width + x;
        if (cur.depth[cIdx] <= 0.0f) continue;
        const Vec3f& nCur = cur.normals[cIdx];
        if (nCur.normSq() < 0.5f) continue;

        Vec3f pW = T.transform(cur.vertices[cIdx]);
        if (!pW.isFinite() || pW.z <= 0.1f) continue;

        float uf = pW.x * fx / pW.z + cx;
        float vf = pW.y * fy / pW.z + cy;
        if (!std::isfinite(uf) || !std::isfinite(vf) || uf < 1.0f || uf >= rw - 1.5f || vf < 1.0f || vf >= rh - 1.5f) {
          continue;
        }
        int u = static_cast<int>(uf + 0.5f);
        int v = static_cast<int>(vf + 0.5f);

        const size_t rIdx = static_cast<size_t>(v) * rw + u;
        if (ref.depth[rIdx] <= 0.0f) continue;
        const Vec3f& nRef = ref.normals[rIdx];
        if (nRef.normSq() < 0.5f) continue;

        Vec3f diff = pW - ref.vertices[rIdx];
        if (diff.normSq() > kMaxDistSq) continue;
        if ((T.R * nCur).dot(nRef) < kMinCosNorm) continue;

        float res = nRef.dot(diff);
        float absRes = std::abs(res);
        float w = (absRes <= kHuber) ? 1.0f : (kHuber / absRes);

        Vec3f pxn = pW.cross(nRef);
        double J[6] = {nRef.x, nRef.y, nRef.z, pxn.x, pxn.y, pxn.z};
        for (int a = 0; a < 6; ++a) {
          g[a] -= w * J[a] * res;
          for (int b = a; b < 6; ++b) {
            H[a][b] += w * J[a] * J[b];
          }
        }
        ++inliers;
        sqSum += res * res;
      }
    }

    if (inliers < 40) break;

    float curRmse = static_cast<float>(std::sqrt(sqSum / inliers));
    if (curRmse < bestRmse || (inliers > bestInliers && curRmse < bestRmse * 1.05f)) {
      bestT = T;
      bestInliers = inliers;
      bestRmse = curRmse;
    }

    for (int a = 0; a < 6; ++a) {
      for (int b = 0; b < a; ++b) H[a][b] = H[b][a];
    }

    SE3 errPrior = T * T_prior.inverse();
    auto xiPrior = errPrior.log();
    for (int a = 0; a < 3; ++a) {
      H[a][a] += priorTransWeight;
      g[a] -= priorTransWeight * xiPrior[a];
    }
    for (int a = 3; a < 6; ++a) {
      H[a][a] += priorRotWeight;
      g[a] -= priorRotWeight * xiPrior[a];
    }
    for (int a = 0; a < 6; ++a) H[a][a] += 1e-3;

    double dx[6] = {0};
    if (!solveSPD6x6(H, g, dx)) break;

    std::array<float, 6> step = {
        static_cast<float>(dx[0]), static_cast<float>(dx[1]), static_cast<float>(dx[2]),
        static_cast<float>(dx[3]), static_cast<float>(dx[4]), static_cast<float>(dx[5]),
    };
    SE3 nextT = SE3::exp(step) * T;
    nextT.R = nextT.R.orthonormalized();
    if (!nextT.isFinite()) break;
    T = nextT;

    float stepNorm = std::sqrt(step[0] * step[0] + step[1] * step[1] + step[2] * step[2]) +
                     std::sqrt(step[3] * step[3] + step[4] * step[4] + step[5] * step[5]);
    if (stepNorm < 1e-4f) {
      bestT = T;
      bestInliers = inliers;
      bestRmse = curRmse;
      break;
    }
  }

  outT_ref_cur = bestT;
  outInliers = bestInliers;
  outRmse = (bestInliers > 0) ? bestRmse : 0.0f;
}

TrackingResult trackFrameToReference(
    const RgbdFrame& ref,
    const RgbdFrame& cur,
    const SE3& T_ref_cur_prior) {
  TrackingResult res;
  res.T_ref_cur = T_ref_cur_prior;

  SE3 T_vis = T_ref_cur_prior;
  int visInliers = 0;
  float visRmse = 0.0f;
  bool visOk = matchKeypointsRansac(ref.keypoints, cur.keypoints, 0.04f, 80, 10, T_vis, visInliers, visRmse);

  if (visOk) {
    SE3 diff = T_ref_cur_prior.inverse() * T_vis;
    if (diff.t.norm() > 0.6f || logSO3(diff.R).norm() > 0.8f) visOk = false;
  }

  SE3 T_init = visOk ? T_vis : T_ref_cur_prior;
  res.usedVisual = visOk;
  res.visualInliers = visOk ? visInliers : 0;

  // Stronger prior weight when visual match is unavailable (e.g. shiny floor / blank wall)
  float priorTW = visOk ? 4.0f : 35.0f;
  float priorRW = visOk ? 4.0f : 35.0f;
  SE3 T_icp = T_init;
  int icpInliers = 0;
  float icpRmse = 0.0f;
  refinePoseIcp(ref, cur, T_init, T_ref_cur_prior, priorTW, priorRW, T_icp, icpInliers, icpRmse);

  bool icpOk = (icpInliers >= 50 && icpRmse < 0.06f && T_icp.isFinite());
  if (icpOk) {
    SE3 diff = T_ref_cur_prior.inverse() * T_icp;
    if (diff.t.norm() > 0.6f || logSO3(diff.R).norm() > 0.8f) icpOk = false;
  }

  if (icpOk) {
    res.T_ref_cur = T_icp;
    res.usedIcp = true;
    res.icpInliers = icpInliers;
    res.rmseM = icpRmse;
  } else if (visOk) {
    res.T_ref_cur = T_vis;
    res.rmseM = visRmse;
  } else {
    res.T_ref_cur = T_ref_cur_prior;
  }
  return res;
}

}  // namespace vslam
