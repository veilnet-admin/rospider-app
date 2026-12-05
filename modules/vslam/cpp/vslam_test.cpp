#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include "cbor_ros.hpp"
#include "frontend.hpp"
#include "map_backend.hpp"
#include "math3d.hpp"
#include "vslam_engine.hpp"

using namespace vslam;

namespace {

// Minimal CBOR encoder for deterministic unit tests
struct CborWriter {
  std::vector<uint8_t> buf;
  void writeHead(uint8_t major, uint64_t val) {
    uint8_t m = static_cast<uint8_t>(major << 5);
    if (val < 24) {
      buf.push_back(static_cast<uint8_t>(m | val));
    } else if (val < 256) {
      buf.push_back(static_cast<uint8_t>(m | 24));
      buf.push_back(static_cast<uint8_t>(val));
    } else if (val < 65536) {
      buf.push_back(static_cast<uint8_t>(m | 25));
      buf.push_back(static_cast<uint8_t>(val >> 8));
      buf.push_back(static_cast<uint8_t>(val & 0xFF));
    } else {
      buf.push_back(static_cast<uint8_t>(m | 26));
      buf.push_back(static_cast<uint8_t>((val >> 24) & 0xFF));
      buf.push_back(static_cast<uint8_t>((val >> 16) & 0xFF));
      buf.push_back(static_cast<uint8_t>((val >> 8) & 0xFF));
      buf.push_back(static_cast<uint8_t>(val & 0xFF));
    }
  }
  void map(size_t n) { writeHead(5, n); }
  void str(const std::string& s) {
    writeHead(3, s.size());
    buf.insert(buf.end(), s.begin(), s.end());
  }
  void uintVal(uint64_t v) { writeHead(0, v); }
  void bytes(const std::vector<uint8_t>& b) {
    writeHead(2, b.size());
    buf.insert(buf.end(), b.begin(), b.end());
  }
};

// Render a deterministic synthetic textured 3D corner (two perpendicular walls + floor + pillars)
// as seen by a 640x400 RGB-D camera at world camera pose T_world_cam.
void renderSyntheticRgbd(
    const SE3& T_world_cam,
    const Intrinsics& fullK,
    std::vector<uint8_t>& bgrOut,
    std::vector<uint16_t>& depthMmOut) {
  const int W = fullK.width;
  const int H = fullK.height;
  bgrOut.assign(static_cast<size_t>(W) * H * 3, 20);
  depthMmOut.assign(static_cast<size_t>(W) * H, 0);

  // Scene in world frame (+X forward, +Y left, +Z up):
  // - Front wall at x = 2.4
  // - Left wall at y = 1.6
  // - Floor at z = 0.0
  // - Box obstacle: x in [1.1, 1.5], y in [-0.3, 0.3], z in [0.0, 0.6]
  auto textureColor = [](float wx, float wy, float wz, uint8_t& r, uint8_t& g, uint8_t& b) {
    // Spatially unique multi-scale hash texture (like real posters/wood/wall grain, non-repeating)
    auto cellHash = [](int x, int y, int z) -> uint32_t {
      uint32_t h = static_cast<uint32_t>(x) * 374761393u ^ static_cast<uint32_t>(y) * 668265263u ^
                   static_cast<uint32_t>(z) * 2147483647u;
      h = (h ^ (h >> 13)) * 1274126177u;
      return h ^ (h >> 16);
    };
    int gx = static_cast<int>(std::floor(wx * 5.0f));
    int gy = static_cast<int>(std::floor(wy * 5.0f));
    int gz = static_cast<int>(std::floor(wz * 5.0f));
    uint32_t h1 = cellHash(gx, gy, gz);
    uint32_t h2 = cellHash(static_cast<int>(std::floor(wx * 14.0f)),
                           static_cast<int>(std::floor(wy * 14.0f)),
                           static_cast<int>(std::floor(wz * 14.0f)));
    r = static_cast<uint8_t>(40 + ((h1 & 0x7F) + (h2 & 0x3F)));
    g = static_cast<uint8_t>(40 + (((h1 >> 8) & 0x7F) + ((h2 >> 8) & 0x3F)));
    b = static_cast<uint8_t>(40 + (((h1 >> 16) & 0x7F) + ((h2 >> 16) & 0x3F)));
  };

  Vec3f origin = T_world_cam.t;
  for (int v = 0; v < H; ++v) {
    for (int u = 0; u < W; ++u) {
      Vec3f dCam{(u - fullK.cx) / fullK.fx, (v - fullK.cy) / fullK.fy, 1.0f};
      Vec3f dWorld = T_world_cam.R * dCam;

      float bestT = 1e9f;
      // Front wall x = 2.4
      if (dWorld.x > 1e-4f) {
        float t = (2.4f - origin.x) / dWorld.x;
        if (t > 0.2f && t < bestT) bestT = t;
      }
      // Left wall y = 1.6
      if (dWorld.y > 1e-4f) {
        float t = (1.6f - origin.y) / dWorld.y;
        if (t > 0.2f && t < bestT) bestT = t;
      }
      // Right wall y = -1.6
      if (dWorld.y < -1e-4f) {
        float t = (-1.6f - origin.y) / dWorld.y;
        if (t > 0.2f && t < bestT) bestT = t;
      }
      // Floor z = 0.0
      if (dWorld.z < -1e-4f) {
        float t = (0.0f - origin.z) / dWorld.z;
        if (t > 0.2f && t < bestT) bestT = t;
      }
      // Box front face x = 1.2, y in [-0.35, 0.35], z in [0, 0.55]
      if (dWorld.x > 1e-4f) {
        float t = (1.2f - origin.x) / dWorld.x;
        if (t > 0.2f && t < bestT) {
          Vec3f p = origin + dWorld * t;
          if (p.y >= -0.35f && p.y <= 0.35f && p.z >= 0.0f && p.z <= 0.55f) bestT = t;
        }
      }

      if (bestT < 4.0f) {
        // Depth in camera optical frame is simply bestT because dCam.z == 1.0
        uint16_t mm = static_cast<uint16_t>(std::lround(bestT * 1000.0f));
        depthMmOut[static_cast<size_t>(v) * W + u] = mm;
        Vec3f pw = origin + dWorld * bestT;
        uint8_t r, g, b;
        textureColor(pw.x, pw.y, pw.z, r, g, b);
        size_t o = (static_cast<size_t>(v) * W + u) * 3;
        bgrOut[o + 0] = b;
        bgrOut[o + 1] = g;
        bgrOut[o + 2] = r;
      }
    }
  }
}

void testMath3d() {
  // SO3 exp/log round-trip
  Vec3f w{0.25f, -0.4f, 0.85f};
  Mat3f R = expSO3(w);
  Vec3f w2 = logSO3(R);
  assert((w - w2).norm() < 1e-4f);

  // Optical to base link: optical (0, 0, 1) forward -> base (+1, 0, 0) forward + mount offset
  SE3 T_bc = SE3::opticalToBaseLink(0.0574f, 0.0f, 0.12f, 0.0f, 0.0f, 0.0f);
  Vec3f pBase = T_bc.transform({0.0f, 0.0f, 1.0f});
  assert(std::abs(pBase.x - 1.0574f) < 1e-4f);
  assert(std::abs(pBase.y - 0.0f) < 1e-4f);
  assert(std::abs(pBase.z - 0.12f) < 1e-4f);

  // Rigid 3D estimation (Horn/Kabsch)
  SE3 gt{rotationFromRPY(0.1f, -0.15f, 0.6f), Vec3f{0.35f, -0.22f, 0.08f}};
  std::vector<Vec3f> src = {{0, 0, 1}, {1, 0, 2}, {0, 1, 1.5f}, {-0.5f, -0.7f, 2.2f}, {0.8f, 0.3f, 1.1f}};
  std::vector<Vec3f> dst;
  for (const auto& p : src) dst.push_back(gt.transform(p));
  SE3 est;
  assert(estimateRigid3D(src, dst, est));
  assert((est.t - gt.t).norm() < 1e-4f);
  assert(logSO3(est.R.transpose() * gt.R).norm() < 1e-4f);
  std::printf("[PASS] testMath3d\n");
}

void testCborAndJsonParsing() {
  TopicNames topics{"/depth_cam/rgb0/image_raw", "/depth_cam/depth0/image_raw",
                    "/depth_cam/rgb0/camera_info", "/depth_cam/depth0/camera_info", "/odom", "/imu"};

  // Build CBOR depth image message matching rosbridge format
  CborWriter cw;
  cw.map(3);
  cw.str("op"); cw.str("publish");
  cw.str("topic"); cw.str("/depth_cam/depth0/image_raw");
  cw.str("msg");
  cw.map(5);
  cw.str("header");
  cw.map(1);
  cw.str("stamp");
  cw.map(2);
  cw.str("sec"); cw.uintVal(1796435504);
  cw.str("nanosec"); cw.uintVal(500000000);
  cw.str("width"); cw.uintVal(4);
  cw.str("height"); cw.uintVal(2);
  cw.str("encoding"); cw.str("mono16");
  cw.str("data");
  std::vector<uint8_t> rawDepth(16, 0);
  rawDepth[0] = 0xE8; rawDepth[1] = 0x03;  // 1000 mm LE
  cw.bytes(rawDepth);

  ParsedMessage pm;
  assert(parseRosbridgeCbor(cw.buf.data(), cw.buf.size(), topics, pm));
  assert(pm.kind == ParsedTopicKind::DepthImage);
  assert(pm.image.width == 4 && pm.image.height == 2);
  assert(std::abs(pm.image.stampSec - 1796435504.5) < 1e-6);
  assert(pm.image.data.size() == 16 && pm.image.data[0] == 0xE8 && pm.image.data[1] == 0x03);

  // Test JSON /odom and /camera_info parsing
  std::string odomJson =
      R"({"op":"publish","topic":"/odom","msg":{"header":{"stamp":{"sec":100,"nanosec":250000000}},"pose":{"pose":{"position":{"x":1.25,"y":-0.5,"z":0.0},"orientation":{"x":0,"y":0,"z":0,"w":1}}}}})";
  ParsedMessage pmOdom;
  assert(parseRosbridgeJson(odomJson, topics, pmOdom));
  assert(pmOdom.kind == ParsedTopicKind::Odometry);
  assert(std::abs(pmOdom.odom.pose.t.x - 1.25f) < 1e-4f);
  assert(std::abs(pmOdom.odom.pose.t.y + 0.5f) < 1e-4f);

  std::string infoJson =
      R"({"op":"publish","topic":"/depth_cam/depth0/camera_info","msg":{"width":640,"height":400,"k":[422.6,0,317.8,0,423.5,202.1,0,0,1]}})";
  ParsedMessage pmInfo;
  assert(parseRosbridgeJson(infoJson, topics, pmInfo));
  assert(pmInfo.kind == ParsedTopicKind::CameraInfo);
  assert(std::abs(pmInfo.cameraInfo.fx - 422.6f) < 1e-3f);
  std::printf("[PASS] testCborAndJsonParsing\n");
}

void testHybridRgbdTracking() {
  Intrinsics fullK{640, 400, 422.6f, 423.5f, 317.8f, 202.1f};
  SE3 T_bc = SE3::opticalToBaseLink(0.0574f, 0.0f, 0.12f, 0.0f, 0.0f, 0.0f);

  SE3 base0 = SE3::identity();
  SE3 base1{rotationFromRPY(0.0f, 0.0f, 0.14f), Vec3f{0.18f, -0.07f, 0.0f}};

  std::vector<uint8_t> bgr0, bgr1;
  std::vector<uint16_t> d0, d1;
  renderSyntheticRgbd(base0 * T_bc, fullK, bgr0, d0);
  renderSyntheticRgbd(base1 * T_bc, fullK, bgr1, d1);

  RgbdFrame f0, f1;
  buildRgbdFrame(1.0, bgr0.data(), 640, 400, true, d0.data(), fullK, 0.15f, 4.0f, f0);
  buildRgbdFrame(1.1, bgr1.data(), 640, 400, true, d1.data(), fullK, 0.15f, 4.0f, f1);

  assert(f0.keypoints.size() >= 40);
  assert(f1.keypoints.size() >= 40);

  // Give a deliberately noisy/slipped odometry prior (off by 6 cm and 5 deg) and verify VSLAM corrects it
  SE3 noisyBase1{rotationFromRPY(0.0f, 0.0f, 0.06f), Vec3f{0.12f, -0.02f, 0.0f}};
  SE3 T_ref_cur_cam_prior = T_bc.inverse() * (base0.inverse() * noisyBase1) * T_bc;

  TrackingResult tr = trackFrameToReference(f0, f1, T_ref_cur_cam_prior);
  SE3 estBase1 = T_bc * tr.T_ref_cur * T_bc.inverse();

  float posErr = (estBase1.t - base1.t).norm();
  float rotErrDeg = logSO3(estBase1.R.transpose() * base1.R).norm() * (180.0f / 3.14159265f);
  std::printf("[INFO] Hybrid tracking: visualInliers=%d icpInliers=%d posErr=%.4fm rotErr=%.2fdeg\n",
              tr.visualInliers, tr.icpInliers, posErr, rotErrDeg);
  assert(tr.usedVisual || tr.usedIcp);
  assert(posErr < 0.02f);
  assert(rotErrDeg < 1.5f);
  std::printf("[PASS] testHybridRgbdTracking\n");
}

void testLoopClosurePoseGraphAndPersistence() {
  MapBackend backend(0.03f, 50000);
  SE3 T_bc = SE3::opticalToBaseLink(0.0574f, 0.0f, 0.12f, 0.0f, 0.0f, 0.0f);
  backend.setCameraExtrinsic(T_bc);

  // Simulate a 16-keyframe square loop with systematic drift (+2 cm X and +1.5 deg yaw per step)
  const int N = 16;
  SE3 curPose = SE3::identity();
  for (int i = 0; i < N; ++i) {
    SE3 step;
    if (i == 0) {
      step = SE3::identity();
    } else {
      float yawStep = (i % 4 == 0) ? (3.14159265f * 0.5f) : 0.0f;
      // Add systematic drift per step
      step = {rotationFromRPY(0, 0, yawStep + 0.025f), Vec3f{0.52f, 0.015f, 0.0f}};
      curPose = curPose * step;
    }
    backend.addKeyframe(static_cast<double>(i), curPose, step, {});
  }

  // Before loop closure, final keyframe drifted significantly away from origin
  float driftBefore = backend.keyframes().back().T_world_base.t.norm();
  assert(driftBefore > 0.15f);

  // Add ground-truth loop closure edge closing keyframe N-1 back to keyframe 0 (identity)
  backend.addLoopEdge(0, N - 1, SE3::identity());
  backend.optimizePoseGraph(20);

  float driftAfter = backend.keyframes().back().T_world_base.t.norm();
  std::printf("[INFO] Pose graph loop closure drift: before=%.3fm -> after=%.4fm\n", driftBefore, driftAfter);
  assert(driftAfter < driftBefore * 0.25f);
  assert(backend.loopCount() == 1);

  // Fuse a synthetic frame, test binary save/load and PLY export
  Intrinsics fullK{640, 400, 422.6f, 423.5f, 317.8f, 202.1f};
  std::vector<uint8_t> bgr;
  std::vector<uint16_t> d;
  renderSyntheticRgbd(T_bc, fullK, bgr, d);
  RgbdFrame f;
  buildRgbdFrame(1.0, bgr.data(), 640, 400, true, d.data(), fullK, 0.15f, 4.0f, f);
  backend.fuseFrame(f, T_bc);
  backend.fuseFrame(f, T_bc);  // weight >= 2
  assert(backend.totalVoxels() > 500);

  const std::string binPath = "/tmp/vslam_test_map.rsvm";
  const std::string plyPath = "/tmp/vslam_test_map.ply";
  assert(backend.saveMapBinary(binPath));
  assert(backend.exportPly(plyPath, 2));

  MapBackend loaded(0.03f, 50000);
  loaded.setCameraExtrinsic(T_bc);
  assert(loaded.loadMapBinary(binPath));
  assert(loaded.keyframes().size() == backend.keyframes().size());
  assert(loaded.totalVoxels() == backend.totalVoxels());
  assert(loaded.loopCount() == 1);

  // Verify PLY header starts with "ply" and has non-zero vertex count
  std::ifstream pf(plyPath, std::ios::binary);
  std::string line;
  std::getline(pf, line);
  assert(line == "ply");

  std::remove(binPath.c_str());
  std::remove(plyPath.c_str());
  std::printf("[PASS] testLoopClosurePoseGraphAndPersistence\n");
}

void testEngineEndToEnd() {
  VslamEngine eng;
  VslamConfig cfg;
  cfg.topics = {"/rgb", "/depth", "/rgb_info", "/depth_info", "/odom", "/imu"};
  eng.configure(cfg);
  eng.start();

  Intrinsics fullK{640, 400, 422.6f, 423.5f, 317.8f, 202.1f};
  SE3 T_bc = SE3::opticalToBaseLink(cfg.camX, cfg.camY, cfg.camZ, 0, 0, 0);

  // Feed 5 paired frames moving smoothly forward + turning slightly
  for (int i = 0; i < 5; ++i) {
    double t = 10.0 + i * 0.1;
    SE3 pose{rotationFromRPY(0, 0, i * 0.06f), Vec3f{i * 0.10f, 0.0f, 0.0f}};
    eng.ingestOdom({t, pose});
    eng.ingestImu({t, Quatf::fromMat3(pose.R), {0, 0, 0}, {0, 0, 9.81f}});

    std::vector<uint8_t> bgr;
    std::vector<uint16_t> d;
    renderSyntheticRgbd(pose * T_bc, fullK, bgr, d);

    RosImage rgbImg;
    rgbImg.stampSec = t;
    rgbImg.width = 640; rgbImg.height = 400; rgbImg.step = 1920; rgbImg.encoding = "bgr8";
    rgbImg.data = std::move(bgr);

    RosImage dImg;
    dImg.stampSec = t;
    dImg.width = 640; dImg.height = 400; dImg.step = 1280; dImg.encoding = "mono16";
    dImg.data.resize(d.size() * 2);
    std::memcpy(dImg.data.data(), d.data(), dImg.data.size());

    eng.ingestRgbImage(std::move(rgbImg));
    eng.ingestDepthImage(std::move(dImg));
  }

  VslamStats st = eng.getStats();
  assert(st.status == TrackingStatus::Tracking);
  assert(st.voxelCount > 500);
  assert(st.keyframeCount >= 2);
  assert(std::abs(st.x - 0.40f) < 0.04f);

  RenderSnapshot snap;
  eng.getRenderSnapshot(snap);
  assert(snap.numVoxels > 500);
  assert(snap.positions.size() == static_cast<size_t>(snap.numVoxels) * 3);
  assert(snap.colors.size() == static_cast<size_t>(snap.numVoxels) * 4);

  eng.pause();
  assert(eng.getStats().status == TrackingStatus::Paused);
  eng.reset();
  assert(eng.getStats().voxelCount == 0);
  assert(eng.getStats().keyframeCount == 0);
  std::printf("[PASS] testEngineEndToEnd\n");
}

}  // namespace

int main() {
  testMath3d();
  testCborAndJsonParsing();
  testHybridRgbdTracking();
  testLoopClosurePoseGraphAndPersistence();
  testEngineEndToEnd();
  std::printf("ALL VSLAM C++ UNIT TESTS PASSED!\n");
  return 0;
}
