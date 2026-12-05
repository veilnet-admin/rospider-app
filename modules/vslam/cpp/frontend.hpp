#pragma once

#include <array>
#include <cstdint>
#include <vector>

#include "math3d.hpp"

namespace vslam {

struct Intrinsics {
  int width = 320;
  int height = 200;
  float fx = 211.0f;
  float fy = 211.5f;
  float cx = 158.9f;
  float cy = 101.0f;
};

struct Keypoint3D {
  Vec3f pCam{};                    // 3D point in camera optical frame (m)
  std::array<uint64_t, 4> desc{};  // 256-bit rBRIEF descriptor
};

struct RgbdFrame {
  double stampSec = 0.0;
  int width = 0;
  int height = 0;
  Intrinsics K{};
  std::vector<uint8_t> gray;   // width * height
  std::vector<uint8_t> rgb;    // width * height * 3 (R, G, B)
  std::vector<float> depth;    // width * height (metres, 0 = invalid)
  std::vector<Vec3f> vertices; // width * height in camera optical frame
  std::vector<Vec3f> normals;  // width * height unit normals in camera optical frame (0 if invalid)
  std::vector<Keypoint3D> keypoints;
  std::vector<float> scoreScratch;  // reusable FAST score scratch buffer
};

struct TrackingResult {
  SE3 T_ref_cur = SE3::identity();
  int visualInliers = 0;
  int icpInliers = 0;
  float rmseM = 0.0f;
  bool usedVisual = false;
  bool usedIcp = false;
};

// Build a downsampled (2x2) RGB-D frame with median-filtered metric depth, vertices, normals, and FAST+rBRIEF keypoints.
// Respects row strides (`rgbStepBytes`, `depthStepBytes`) and reads little-endian 16-bit depth without strict-aliasing UB.
// Returns false on invalid dimensions or intrinsics.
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
    RgbdFrame& out);

// Match two sets of 3D keypoints with Lowe's ratio test (0.85) and estimate T_ref_cur via 3-point Kabsch RANSAC.
bool matchKeypointsRansac(
    const std::vector<Keypoint3D>& refKps,
    const std::vector<Keypoint3D>& curKps,
    float inlierThreshM,
    int maxIters,
    int minInliers,
    SE3& outT_ref_cur,
    int& outInliers,
    float& outRmse);

// Refine T_ref_cur (camera optical frame) via projective point-to-plane ICP regularized toward T_prior.
void refinePoseIcp(
    const RgbdFrame& ref,
    const RgbdFrame& cur,
    const SE3& T_init,
    const SE3& T_prior,
    float priorTransWeight,
    float priorRotWeight,
    SE3& outT_ref_cur,
    int& outInliers,
    float& outRmse);

// Full hybrid RGB-D tracker: /odom prior -> FAST+rBRIEF 3D RANSAC -> point-to-plane ICP refinement.
TrackingResult trackFrameToReference(
    const RgbdFrame& ref,
    const RgbdFrame& cur,
    const SE3& T_ref_cur_prior);

}  // namespace vslam
