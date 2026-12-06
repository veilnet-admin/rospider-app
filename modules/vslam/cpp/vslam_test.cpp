#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

#include "cbor_ros.hpp"
#include "frontend.hpp"
#include "lidar.hpp"
#include "map_backend.hpp"
#include "math3d.hpp"
#include "vslam_engine.hpp"

using namespace vslam;

#define CHECK(cond)                                                                           \
  do {                                                                                        \
    if (!(cond)) {                                                                            \
      std::fprintf(stderr, "CHECK FAILED at %s:%d: %s\n", __FILE__, __LINE__, #cond);         \
      std::exit(1);                                                                           \
    }                                                                                         \
  } while (0)

namespace {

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
  void tag(uint64_t t) { writeHead(6, t); }
  void float32(float v) {
    uint32_t bits = 0;
    std::memcpy(&bits, &v, 4);
    buf.push_back(0xFA);
    buf.push_back(static_cast<uint8_t>((bits >> 24) & 0xFF));
    buf.push_back(static_cast<uint8_t>((bits >> 16) & 0xFF));
    buf.push_back(static_cast<uint8_t>((bits >> 8) & 0xFF));
    buf.push_back(static_cast<uint8_t>(bits & 0xFF));
  }
};

// Raycast an asymmetric L-shaped room with an interior pillar for 2D LiDAR testing.
RosLaserScan renderSyntheticLaserScan(double stampSec, const SE3& T_world_base, const SE3& T_base_lidar) {
  RosLaserScan scan;
  scan.stampSec = stampSec;
  constexpr int kBeams = 360;
  scan.angleMin = 0.0f;
  scan.angleIncrement = 2.0f * 3.1415926535f / kBeams;
  scan.rangeMin = 0.12f;
  scan.rangeMax = 10.0f;
  scan.ranges.assign(kBeams, std::numeric_limits<float>::infinity());

  struct Seg { float x0, y0, x1, y1; };
  // Asymmetric L-room + pillar so 0..360 headings are uniquely identifiable
  const Seg walls[] = {
      {-2.2f, -1.8f, 3.4f, -1.8f},   // south wall
      {3.4f, -1.8f, 3.4f, 0.8f},     // east lower wall
      {3.4f, 0.8f, 1.4f, 0.8f},      // alcove step
      {1.4f, 0.8f, 1.4f, 2.6f},      // east upper wall
      {1.4f, 2.6f, -2.2f, 2.6f},     // north wall
      {-2.2f, 2.6f, -2.2f, -1.8f},   // west wall
      // Rectangular pillar at (-0.9..-0.4, 0.7..1.3)
      {-0.9f, 0.7f, -0.4f, 0.7f},
      {-0.4f, 0.7f, -0.4f, 1.3f},
      {-0.4f, 1.3f, -0.9f, 1.3f},
      {-0.9f, 1.3f, -0.9f, 0.7f},
  };

  SE3 T_world_lidar = T_world_base * T_base_lidar;
  const float ox = T_world_lidar.t.x;
  const float oy = T_world_lidar.t.y;

  for (int i = 0; i < kBeams; ++i) {
    float a = scan.angleMin + i * scan.angleIncrement;
    Vec3f dirW = T_world_lidar.R * Vec3f{std::cos(a), std::sin(a), 0.0f};
    float dx = dirW.x, dy = dirW.y;
    float dLen = std::sqrt(dx * dx + dy * dy);
    if (dLen < 1e-6f) continue;
    dx /= dLen; dy /= dLen;

    float bestT = 1e9f;
    for (const auto& s : walls) {
      float sx = s.x1 - s.x0;
      float sy = s.y1 - s.y0;
      float denom = dx * sy - dy * sx;
      if (std::abs(denom) < 1e-6f) continue;
      float qpx = s.x0 - ox;
      float qpy = s.y0 - oy;
      float t = (qpx * sy - qpy * sx) / denom;
      float u = (qpx * dy - qpy * dx) / denom;
      if (t > scan.rangeMin && t < bestT && u >= 0.0f && u <= 1.0f) {
        bestT = t;
      }
    }
    if (bestT < scan.rangeMax) scan.ranges[i] = bestT;
  }
  return scan;
}

void renderSyntheticRgbd(
    const SE3& T_world_cam,
    const Intrinsics& fullK,
    std::vector<uint8_t>& bgrOut,
    std::vector<uint8_t>& depthBytesOut) {
  const int W = fullK.width;
  const int H = fullK.height;
  bgrOut.assign(static_cast<size_t>(W) * H * 3, 20);
  depthBytesOut.assign(static_cast<size_t>(W) * H * 2, 0);

  auto textureColor = [](float wx, float wy, float wz, uint8_t& r, uint8_t& g, uint8_t& b) {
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
      if (dWorld.x > 1e-4f) {
        float t = (2.4f - origin.x) / dWorld.x;
        if (t > 0.2f && t < bestT) bestT = t;
      }
      if (dWorld.y > 1e-4f) {
        float t = (1.6f - origin.y) / dWorld.y;
        if (t > 0.2f && t < bestT) bestT = t;
      }
      if (dWorld.y < -1e-4f) {
        float t = (-1.6f - origin.y) / dWorld.y;
        if (t > 0.2f && t < bestT) bestT = t;
      }
      if (dWorld.z < -1e-4f) {
        float t = (0.0f - origin.z) / dWorld.z;
        if (t > 0.2f && t < bestT) bestT = t;
      }
      if (dWorld.x > 1e-4f) {
        float t = (1.2f - origin.x) / dWorld.x;
        if (t > 0.2f && t < bestT) {
          Vec3f p = origin + dWorld * t;
          if (p.y >= -0.35f && p.y <= 0.35f && p.z >= 0.0f && p.z <= 0.55f) bestT = t;
        }
      }

      if (bestT < 4.0f) {
        uint16_t mm = static_cast<uint16_t>(std::lround(bestT * 1000.0f));
        size_t dOff = (static_cast<size_t>(v) * W + u) * 2;
        depthBytesOut[dOff + 0] = static_cast<uint8_t>(mm & 0xFF);
        depthBytesOut[dOff + 1] = static_cast<uint8_t>((mm >> 8) & 0xFF);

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
  // General SO3 exp/log round-trip
  Vec3f w{0.25f, -0.4f, 0.85f};
  Mat3f R = expSO3(w);
  CHECK((w - logSO3(R)).norm() < 1e-4f);

  // Near-pi rotation with mixed-sign axis (must preserve relative signs)
  Vec3f axisPi = Vec3f{1.0f, -1.0f, 0.0f}.normalized() * 3.14159265f;
  Mat3f Rpi = expSO3(axisPi);
  Mat3f RpiRecovered = expSO3(logSO3(Rpi));
  for (int i = 0; i < 9; ++i) CHECK(std::abs(Rpi.m[i] - RpiRecovered.m[i]) < 1e-3f);

  // solveSPD rejects NaN and singular matrices
  std::vector<double> nanA = {std::numeric_limits<double>::quiet_NaN(), 0, 0, 1};
  std::vector<double> b2 = {1, 1}, x2;
  CHECK(!solveSPD(nanA, b2, x2, 2));
  std::vector<double> zeroA = {0, 0, 0, 0};
  CHECK(!solveSPD(zeroA, b2, x2, 2));

  // Optical to base link transform
  SE3 T_bc = SE3::opticalToBaseLink(0.0574f, 0.0f, 0.12f, 0.0f, 0.0f, 0.0f);
  Vec3f pBase = T_bc.transform({0.0f, 0.0f, 1.0f});
  CHECK(std::abs(pBase.x - 1.0574f) < 1e-4f);
  CHECK(std::abs(pBase.y - 0.0f) < 1e-4f);
  CHECK(std::abs(pBase.z - 0.12f) < 1e-4f);

  // Horn/Kabsch rigid solver + collinear rejection
  SE3 gt{rotationFromRPY(0.1f, -0.15f, 0.6f), Vec3f{0.35f, -0.22f, 0.08f}};
  std::vector<Vec3f> src = {{0, 0, 1}, {1, 0, 2}, {0, 1, 1.5f}, {-0.5f, -0.7f, 2.2f}, {0.8f, 0.3f, 1.1f}};
  std::vector<Vec3f> dst;
  for (const auto& p : src) dst.push_back(gt.transform(p));
  SE3 est;
  CHECK(estimateRigid3D(src, dst, est));
  CHECK((est.t - gt.t).norm() < 1e-4f);
  CHECK(logSO3(est.R.transpose() * gt.R).norm() < 1e-4f);

  std::vector<Vec3f> collinear = {{0, 0, 0}, {1, 0, 0}, {2, 0, 0}};
  CHECK(!estimateRigid3D(collinear, collinear, est));
  std::printf("[PASS] testMath3d\n");
}

void testCborAndJsonParsing() {
  TopicNames topics{"/depth_cam/rgb0/image_raw", "/depth_cam/depth0/image_raw",
                    "/depth_cam/rgb0/camera_info", "/depth_cam/depth0/camera_info", "/odom", "/imu", "/scan_raw"};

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
  rawDepth[0] = 0xE8; rawDepth[1] = 0x03;
  cw.bytes(rawDepth);

  ParsedMessage pm;
  CHECK(parseRosbridgeCbor(cw.buf.data(), cw.buf.size(), topics, pm));
  CHECK(pm.kind == ParsedTopicKind::DepthImage);
  CHECK(pm.image.width == 4 && pm.image.height == 2);
  CHECK(std::abs(pm.image.stampSec - 1796435504.5) < 1e-6);

  // Adversarial CBOR: deeply nested tags must safely return false instead of overflowing stack
  std::vector<uint8_t> deepNest(200, 0xC0);
  CHECK(!parseRosbridgeCbor(deepNest.data(), deepNest.size(), topics, pm));

  // Adversarial CBOR: huge major-4 array header must safely return false instead of OOM
  std::vector<uint8_t> hugeArr = {0xA3, 0x62, 'o', 'p', 0x67, 'p', 'u', 'b', 'l', 'i', 's', 'h',
                                  0x65, 't', 'o', 'p', 'i', 'c', 0x78, 25};
  std::string tname = "/depth_cam/depth0/image_raw";
  hugeArr[hugeArr.size() - 1] = static_cast<uint8_t>(tname.size());
  hugeArr.insert(hugeArr.end(), tname.begin(), tname.end());
  // msg: {"data": array of 0xFFFFFFFF items}
  std::vector<uint8_t> tail = {0x63, 'm', 's', 'g', 0xA1, 0x64, 'd', 'a', 't', 'a', 0x9A, 0xFF, 0xFF, 0xFF, 0xFF};
  hugeArr.insert(hugeArr.end(), tail.begin(), tail.end());
  CHECK(!parseRosbridgeCbor(hugeArr.data(), hugeArr.size(), topics, pm));

  // JSON /odom and /camera_info parsing
  std::string odomJson =
      R"({"op":"publish","topic":"/odom","msg":{"header":{"stamp":{"sec":100,"nanosec":250000000}},"pose":{"pose":{"position":{"x":1.25,"y":-0.5,"z":0.0},"orientation":{"x":0,"y":0,"z":0,"w":1}}}}})";
  ParsedMessage pmOdom;
  CHECK(parseRosbridgeJson(odomJson, topics, pmOdom));
  CHECK(pmOdom.kind == ParsedTopicKind::Odometry);
  CHECK(std::abs(pmOdom.odom.pose.t.x - 1.25f) < 1e-4f);
  CHECK(std::abs(pmOdom.odom.pose.t.y + 0.5f) < 1e-4f);

  std::string infoJson =
      R"({"op":"publish","topic":"/depth_cam/depth0/camera_info","msg":{"width":640,"height":400,"k":[422.6,0,317.8,0,423.5,202.1,0,0,1]}})";
  ParsedMessage pmInfo;
  CHECK(parseRosbridgeJson(infoJson, topics, pmInfo));
  CHECK(pmInfo.kind == ParsedTopicKind::CameraInfo);
  CHECK(std::abs(pmInfo.cameraInfo.fx - 422.6f) < 1e-3f);
  std::printf("[PASS] testCborAndJsonParsing\n");
}

void testHybridRgbdTracking() {
  Intrinsics fullK{640, 400, 422.6f, 423.5f, 317.8f, 202.1f};
  SE3 T_bc = SE3::opticalToBaseLink(0.0574f, 0.0f, 0.12f, 0.0f, 0.0f, 0.0f);

  // Small / invalid image dimensions must return false safely without OOB
  RgbdFrame smallF;
  std::vector<uint8_t> tinyRgb(32 * 32 * 3, 0), tinyDep(32 * 32 * 2, 0);
  CHECK(!buildRgbdFrame(0.0, tinyRgb.data(), 96, 32, 32, true, tinyDep.data(), 64, fullK, 0.15f, 4.0f, smallF));

  SE3 base0 = SE3::identity();
  SE3 base1{rotationFromRPY(0.0f, 0.0f, 0.14f), Vec3f{0.18f, -0.07f, 0.0f}};

  std::vector<uint8_t> bgr0, bgr1, d0, d1;
  renderSyntheticRgbd(base0 * T_bc, fullK, bgr0, d0);
  renderSyntheticRgbd(base1 * T_bc, fullK, bgr1, d1);

  RgbdFrame f0, f1;
  CHECK(buildRgbdFrame(1.0, bgr0.data(), 640 * 3, 640, 400, true, d0.data(), 640 * 2, fullK, 0.15f, 4.0f, f0));
  CHECK(buildRgbdFrame(1.1, bgr1.data(), 640 * 3, 640, 400, true, d1.data(), 640 * 2, fullK, 0.15f, 4.0f, f1));

  CHECK(f0.keypoints.size() >= 40);
  CHECK(f1.keypoints.size() >= 40);

  SE3 noisyBase1{rotationFromRPY(0.0f, 0.0f, 0.06f), Vec3f{0.12f, -0.02f, 0.0f}};
  SE3 T_ref_cur_cam_prior = T_bc.inverse() * (base0.inverse() * noisyBase1) * T_bc;

  TrackingResult tr = trackFrameToReference(f0, f1, T_ref_cur_cam_prior);
  SE3 estBase1 = T_bc * tr.T_ref_cur * T_bc.inverse();

  float posErr = (estBase1.t - base1.t).norm();
  float rotErrDeg = logSO3(estBase1.R.transpose() * base1.R).norm() * (180.0f / 3.14159265f);
  std::printf("[INFO] Hybrid tracking: visualInliers=%d icpInliers=%d posErr=%.4fm rotErr=%.2fdeg\n",
              tr.visualInliers, tr.icpInliers, posErr, rotErrDeg);
  CHECK(tr.usedVisual || tr.usedIcp);
  CHECK(posErr < 0.02f);
  CHECK(rotErrDeg < 1.5f);
  std::printf("[PASS] testHybridRgbdTracking\n");
}

void testLoopClosurePoseGraphAndPersistence() {
  MapBackend backend(0.03f, 50000);
  SE3 T_bc = SE3::opticalToBaseLink(0.0574f, 0.0f, 0.12f, 0.0f, 0.0f, 0.0f);
  backend.setCameraExtrinsic(T_bc);

  const int N = 16;
  SE3 curPose = SE3::identity();
  for (int i = 0; i < N; ++i) {
    SE3 step = SE3::identity();
    if (i > 0) {
      float yawStep = (i % 4 == 0) ? (3.14159265f * 0.5f) : 0.0f;
      step = {rotationFromRPY(0, 0, yawStep + 0.025f), Vec3f{0.52f, 0.015f, 0.0f}};
      curPose = curPose * step;
    }
    backend.addKeyframe(static_cast<double>(i), curPose, step, {});
  }

  float driftBefore = backend.keyframes().back().T_world_base.t.norm();
  CHECK(driftBefore > 0.15f);

  backend.addLoopEdge(0, N - 1, SE3::identity());
  backend.optimizePoseGraph(20);

  float driftAfter = backend.keyframes().back().T_world_base.t.norm();
  std::printf("[INFO] Pose graph loop closure drift: before=%.3fm -> after=%.4fm\n", driftBefore, driftAfter);
  CHECK(driftAfter < driftBefore * 0.25f);
  CHECK(backend.loopCount() == 1);

  Intrinsics fullK{640, 400, 422.6f, 423.5f, 317.8f, 202.1f};
  std::vector<uint8_t> bgr, d;
  renderSyntheticRgbd(T_bc, fullK, bgr, d);
  RgbdFrame f;
  CHECK(buildRgbdFrame(1.0, bgr.data(), 640 * 3, 640, 400, true, d.data(), 640 * 2, fullK, 0.15f, 4.0f, f));
  backend.fuseFrame(f, T_bc);
  backend.fuseFrame(f, T_bc);
  CHECK(backend.totalVoxels() > 500);

  auto tmpDir = std::filesystem::temp_directory_path() / "vslam_unit_test_tmp";
  std::filesystem::create_directories(tmpDir);
  const std::string binPath = (tmpDir / "map.rsvm").string();
  const std::string plyPath = (tmpDir / "map.ply").string();
  const std::string badPath = (tmpDir / "corrupt.rsvm").string();

  CHECK(backend.saveMapBinary(binPath));
  CHECK(backend.exportPly(plyPath, 2));

  MapBackend loaded(0.03f, 50000);
  loaded.setCameraExtrinsic(T_bc);
  CHECK(loaded.loadMapBinary(binPath));
  CHECK(loaded.keyframes().size() == backend.keyframes().size());
  CHECK(loaded.totalVoxels() == backend.totalVoxels());
  CHECK(loaded.loopCount() == 1);

  // Corrupt binary file with out-of-bounds edge index must be rejected cleanly
  {
    std::ofstream bf(badPath, std::ios::binary);
    uint32_t magic = 0x4D565352u, ver = 3, kfCount = 1, kpCount = 0, lidarCount = 0, edgeCount = 1;
    float vs = 0.03f;
    int loops = 0;
    double ts = 0.0;
    SE3 id = SE3::identity();
    int badFrom = 0, badTo = 999;
    float info = 100.0f;
    uint8_t isLoop = 0;
    bf.write(reinterpret_cast<const char*>(&magic), 4);
    bf.write(reinterpret_cast<const char*>(&ver), 4);
    bf.write(reinterpret_cast<const char*>(&vs), 4);
    bf.write(reinterpret_cast<const char*>(&loops), 4);
    bf.write(reinterpret_cast<const char*>(&kfCount), 4);
    bf.write(reinterpret_cast<const char*>(&ts), 8);
    bf.write(reinterpret_cast<const char*>(id.R.m), sizeof(id.R.m));
    bf.write(reinterpret_cast<const char*>(&id.t.x), 4);
    bf.write(reinterpret_cast<const char*>(&id.t.y), 4);
    bf.write(reinterpret_cast<const char*>(&id.t.z), 4);
    bf.write(reinterpret_cast<const char*>(&kpCount), 4);
    bf.write(reinterpret_cast<const char*>(&lidarCount), 4);
    bf.write(reinterpret_cast<const char*>(&edgeCount), 4);
    bf.write(reinterpret_cast<const char*>(&badFrom), 4);
    bf.write(reinterpret_cast<const char*>(&badTo), 4);
    bf.write(reinterpret_cast<const char*>(id.R.m), sizeof(id.R.m));
    bf.write(reinterpret_cast<const char*>(&id.t.x), 4);
    bf.write(reinterpret_cast<const char*>(&id.t.y), 4);
    bf.write(reinterpret_cast<const char*>(&id.t.z), 4);
    bf.write(reinterpret_cast<const char*>(&info), 4);
    bf.write(reinterpret_cast<const char*>(&info), 4);
    bf.write(reinterpret_cast<const char*>(&isLoop), 1);
  }
  CHECK(!loaded.loadMapBinary(badPath));

  // Verify PLY header + exact binary payload byte length (27 bytes/vertex)
  std::ifstream pf(plyPath, std::ios::binary);
  std::string line;
  size_t declaredVerts = 0;
  std::getline(pf, line);
  CHECK(line == "ply");
  while (std::getline(pf, line)) {
    if (line.rfind("element vertex ", 0) == 0) declaredVerts = std::stoul(line.substr(15));
    if (line == "end_header") break;
  }
  CHECK(declaredVerts > 500);
  auto bodyStart = pf.tellg();
  pf.seekg(0, std::ios::end);
  auto bodyBytes = static_cast<size_t>(pf.tellg() - bodyStart);
  CHECK(bodyBytes == declaredVerts * 27);

  std::filesystem::remove_all(tmpDir);
  std::printf("[PASS] testLoopClosurePoseGraphAndPersistence\n");
}

void testEngineEndToEndAndResumeAfterLoad() {
  VslamEngine eng;
  VslamConfig cfg;
  cfg.topics = {"/rgb", "/depth", "/rgb_info", "/depth_info", "/odom", "/imu", "/scan"};
  eng.configure(cfg);
  eng.start();

  Intrinsics fullK{640, 400, 422.6f, 423.5f, 317.8f, 202.1f};
  SE3 T_bc = SE3::opticalToBaseLink(cfg.camX, cfg.camY, cfg.camZ, 0, 0, 0);

  auto feedPose = [&](double t, const SE3& pose) {
    eng.ingestOdom({t, pose});
    eng.ingestImu({t, Quatf::fromMat3(pose.R)});
    std::vector<uint8_t> bgr, d;
    renderSyntheticRgbd(pose * T_bc, fullK, bgr, d);

    RosImage rgbImg;
    rgbImg.stampSec = t;
    rgbImg.width = 640; rgbImg.height = 400; rgbImg.step = 1920; rgbImg.encoding = "bgr8";
    rgbImg.data = std::move(bgr);

    RosImage dImg;
    dImg.stampSec = t;
    dImg.width = 640; dImg.height = 400; dImg.step = 1280; dImg.encoding = "mono16";
    dImg.data = std::move(d);

    eng.ingestRgbImage(std::move(rgbImg));
    eng.ingestDepthImage(std::move(dImg));
  };

  for (int i = 0; i < 5; ++i) {
    feedPose(10.0 + i * 0.1, {rotationFromRPY(0, 0, i * 0.06f), Vec3f{i * 0.10f, 0.0f, 0.0f}});
  }

  VslamStats st = eng.getStats();
  CHECK(st.status == TrackingStatus::Tracking);
  CHECK(st.voxelCount > 500);
  CHECK(st.keyframeCount >= 2);
  CHECK(std::abs(st.x - 0.40f) < 0.04f);

  // Verify loadMap() -> configure() -> start() preserves loaded map and resumes live tracking cleanly
  auto tmpFile = (std::filesystem::temp_directory_path() / "vslam_resume_test.rsvm").string();
  CHECK(eng.saveMap(tmpFile));
  int savedVoxels = st.voxelCount;

  VslamEngine eng2;
  CHECK(eng2.loadMap(tmpFile));
  eng2.configure(cfg);
  eng2.start();
  CHECK(eng2.getStats().voxelCount == savedVoxels);

  // Feed 2 new frames after resuming on eng2 and verify tracking stays active and keeps/grows map
  for (int i = 5; i < 7; ++i) {
    double t = 10.0 + i * 0.1;
    SE3 pose{rotationFromRPY(0, 0, i * 0.06f), Vec3f{i * 0.10f, 0.0f, 0.0f}};
    eng2.ingestOdom({t, pose});
    eng2.ingestImu({t, Quatf::fromMat3(pose.R)});
    std::vector<uint8_t> bgr, d;
    renderSyntheticRgbd(pose * T_bc, fullK, bgr, d);
    RosImage rgbImg{t, 640, 400, 1920, "bgr8", std::move(bgr)};
    RosImage dImg{t, 640, 400, 1280, "mono16", std::move(d)};
    eng2.ingestRgbImage(std::move(rgbImg));
    eng2.ingestDepthImage(std::move(dImg));
  }
  CHECK(eng2.getStats().status == TrackingStatus::Tracking);
  CHECK(eng2.getStats().voxelCount >= savedVoxels);

  // Also test estimateRigid3D when src[0] is exactly at the centroid
  std::vector<Vec3f> centeredSrc = {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {-1, -1, 0}};
  SE3 centeredEst;
  CHECK(estimateRigid3D(centeredSrc, centeredSrc, centeredEst));

  std::filesystem::remove(tmpFile);

  RenderSnapshot snap;
  eng.getRenderSnapshot(snap);
  CHECK(snap.numVoxels > 500);
  CHECK(snap.positions.size() == static_cast<size_t>(snap.numVoxels) * 3);
  CHECK(snap.colors.size() == static_cast<size_t>(snap.numVoxels) * 4);

  eng.pause();
  CHECK(eng.getStats().status == TrackingStatus::Paused);
  eng.reset();
  CHECK(eng.getStats().voxelCount == 0);
  CHECK(eng.getStats().keyframeCount == 0);
  std::printf("[PASS] testEngineEndToEndAndResumeAfterLoad\n");
}

void testSubmapNoisePruningAndDeduplication() {
  MapBackend backend(0.025f, 400000);
  SE3 T_bc = SE3::opticalToBaseLink(0.0574f, 0.0f, 0.12f, 0.0f, 0.0f, 0.0f);
  backend.setCameraExtrinsic(T_bc);

  Intrinsics fullK{640, 400, 422.6f, 423.5f, 317.8f, 202.1f};
  std::vector<uint8_t> bgrA, dA, bgrB, dB;
  SE3 poseA = SE3::identity();
  SE3 poseB{rotationFromRPY(0, 0, 0.55f), Vec3f{0.0f, 0.0f, 0.0f}};
  renderSyntheticRgbd(poseA * T_bc, fullK, bgrA, dA);
  renderSyntheticRgbd(poseB * T_bc, fullK, bgrB, dB);

  RgbdFrame fA, fB;
  CHECK(buildRgbdFrame(1.0, bgrA.data(), 640 * 3, 640, 400, true, dA.data(), 640 * 2, fullK, 0.15f, 4.0f, fA));
  CHECK(buildRgbdFrame(1.1, bgrB.data(), 640 * 3, 640, 400, true, dB.data(), 640 * 2, fullK, 0.15f, 4.0f, fB));

  // Keyframe 0 opens submap 0; fuse fA twice (weight>=2) and fB once (adds weight==1 speckles + some close multi-pixel voxels)
  backend.addKeyframe(1.0, poseA, SE3::identity(), {});
  backend.fuseFrame(fA, poseA * T_bc);
  backend.fuseFrame(fA, poseA * T_bc);
  size_t solidCount = backend.totalVoxels();
  CHECK(solidCount > 500);

  backend.fuseFrame(fB, poseB * T_bc);
  size_t withNoiseCount = backend.totalVoxels();
  RenderSnapshot snapBeforeSeal;
  backend.extractRenderSnapshot(snapBeforeSeal, 2);
  // Note: keyframes_.size()==1 uses effectiveMinWeight=1, so add kf 1 first to inspect true weight>=2 count
  SE3 cur = poseA;
  SE3 step0{rotationFromRPY(0, 0, 0.01f), Vec3f{0.02f, 0.0f, 0.0f}};
  cur = cur * step0;
  backend.addKeyframe(1.1, cur, step0, {});
  backend.extractRenderSnapshot(snapBeforeSeal, 2);
  size_t expectedSolidAfterNoise = static_cast<size_t>(snapBeforeSeal.numVoxels);
  CHECK(withNoiseCount > expectedSolidAfterNoise + 50);

  // Add keyframes 2..11 (must NOT seal submap 0 at keyframe 6; submap window is 12)
  uint64_t svBeforeKf12 = backend.staticMapVersion();
  for (int i = 2; i <= 11; ++i) {
    SE3 step{rotationFromRPY(0, 0, 0.01f), Vec3f{0.02f, 0.0f, 0.0f}};
    cur = cur * step;
    backend.addKeyframe(1.0 + i * 0.1, cur, step, {});
  }
  CHECK(backend.staticMapVersion() == svBeforeKf12);
  CHECK(backend.totalVoxels() == withNoiseCount);

  // Keyframe 12 seals submap 0 and opens submap 1
  {
    SE3 step{rotationFromRPY(0, 0, 0.01f), Vec3f{0.02f, 0.0f, 0.0f}};
    cur = cur * step;
    backend.addKeyframe(2.2, cur, step, {});
  }
  CHECK(backend.staticMapVersion() > svBeforeKf12);

  // Sealing submap 0 must drop every weight==1 speckle while preserving all weight>=2 voxels
  size_t afterSeal0 = backend.totalVoxels();
  CHECK(afterSeal0 == expectedSolidAfterNoise);

  // Re-observe the exact same scene fA in submap 1, then seal submap 1 (keyframes 13..24)
  backend.fuseFrame(fA, poseA * T_bc);
  backend.fuseFrame(fA, poseA * T_bc);
  size_t beforeSeal1 = backend.totalVoxels();
  CHECK(beforeSeal1 > afterSeal0 + 500);

  for (int i = 13; i <= 24; ++i) {
    SE3 step{rotationFromRPY(0, 0, 0.01f), Vec3f{0.02f, 0.0f, 0.0f}};
    cur = cur * step;
    backend.addKeyframe(1.0 + i * 0.1, cur, step, {});
  }

  // Cross-submap deduplication must eliminate repeated voxels of the same surface
  size_t afterSeal1 = backend.totalVoxels();
  std::printf("[INFO] Submap prune+dedup: solid=%zu withNoise=%zu afterSeal0=%zu beforeSeal1=%zu afterSeal1=%zu\n",
              solidCount, withNoiseCount, afterSeal0, beforeSeal1, afterSeal1);
  CHECK(afterSeal1 < afterSeal0 + solidCount / 10);
  std::printf("[PASS] testSubmapNoisePruningAndDeduplication\n");
}

void testDefaultCapAndAutoCompaction() {
  // Default budget is 2,000,000 voxels at 2.5 cm resolution
  VslamConfig defaultCfg;
  CHECK(std::abs(defaultCfg.voxelSizeM - 0.025f) < 1e-6f);
  CHECK(defaultCfg.maxVoxels == 2000000);
  MapBackend defaultBackend;
  CHECK(std::abs(defaultBackend.voxelSizeM() - 0.025f) < 1e-6f);
  CHECK(defaultBackend.maxVoxels() == 2000000);

  // Small budget forces compaction when moving from region A (x~0..2.4m) to new region B (x~5..7.4m)
  MapBackend backend(0.025f, 5000);
  SE3 T_bc = SE3::opticalToBaseLink(0.0574f, 0.0f, 0.12f, 0.0f, 0.0f, 0.0f);
  backend.setCameraExtrinsic(T_bc);

  Intrinsics fullK{640, 400, 422.6f, 423.5f, 317.8f, 202.1f};
  std::vector<uint8_t> bgrA, dA;
  renderSyntheticRgbd(T_bc, fullK, bgrA, dA);
  RgbdFrame fA;
  CHECK(buildRgbdFrame(1.0, bgrA.data(), 640 * 3, 640, 400, true, dA.data(), 640 * 2, fullK, 0.15f, 4.0f, fA));

  // Region A at origin
  backend.addKeyframe(1.0, SE3::identity(), SE3::identity(), {});
  backend.fuseFrame(fA, T_bc);
  backend.fuseFrame(fA, T_bc);
  CHECK(backend.totalVoxels() <= 5000);

  // Move to a brand-new region B at x = 6.0m (same synthetic frame fused in world frame at x+6m)
  SE3 poseB{Mat3f::identity(), Vec3f{6.0f, 0.0f, 0.0f}};
  backend.addKeyframe(2.0, poseB, poseB, {});
  backend.fuseFrame(fA, poseB * T_bc);
  backend.fuseFrame(fA, poseB * T_bc);

  // Budget must stay respected, voxel size stepped up, and BOTH region A and new region B must be present
  CHECK(backend.totalVoxels() <= 5000);
  CHECK(backend.voxelSizeM() > 0.025f);
  RenderSnapshot snap;
  backend.extractRenderSnapshot(snap, 2);
  int countA = 0, countB = 0;
  for (int i = 0; i < snap.numVoxels; ++i) {
    float x = snap.positions[static_cast<size_t>(i) * 3 + 0];
    if (x < 3.0f) ++countA;
    if (x > 5.5f) ++countB;
  }
  std::printf("[INFO] Auto-compaction under 5k cap: voxelSize=%.3fm total=%zu render=%d regionA=%d regionB=%d\n",
              backend.voxelSizeM(), backend.totalVoxels(), snap.numVoxels, countA, countB);
  CHECK(countA > 200);
  CHECK(countB > 200);

  // Save/load round-trip preserves compacted map and voxel size cleanly
  auto tmpFile = (std::filesystem::temp_directory_path() / "vslam_compact_test.rsvm").string();
  CHECK(backend.saveMapBinary(tmpFile));
  MapBackend loaded(0.025f, 2000000);
  CHECK(loaded.loadMapBinary(tmpFile));
  CHECK(loaded.totalVoxels() == backend.totalVoxels());
  CHECK(std::abs(loaded.voxelSizeM() - backend.voxelSizeM()) < 1e-5f);
  std::filesystem::remove(tmpFile);

  // Reset restores initial 2.5 cm resolution
  backend.reset();
  CHECK(std::abs(backend.voxelSizeM() - 0.025f) < 1e-6f);
  CHECK(backend.totalVoxels() == 0);

  // Stage 1 multi-submap compaction (dedup after loop closure shifts submaps into overlap):
  // must stay at 0.025m AND bump staticVersion when sealed submap voxels are removed
  {
    MapBackend stage1(0.025f, 14000);
    stage1.setCameraExtrinsic(T_bc);
    stage1.addKeyframe(0.0, SE3::identity(), SE3::identity(), {});
    stage1.fuseFrame(fA, T_bc);
    stage1.fuseFrame(fA, T_bc);
    // Shift submap 1 far away initially so sealing doesn't dedup against submap 0
    SE3 farPose{Mat3f::identity(), Vec3f{10.0f, 0.0f, 0.0f}};
    for (int i = 1; i <= 12; ++i) {
      SE3 p = (i == 12) ? farPose : SE3::identity();
      stage1.addKeyframe(static_cast<double>(i), p, SE3::identity(), {});
    }
    stage1.fuseFrame(fA, farPose * T_bc);
    stage1.fuseFrame(fA, farPose * T_bc);
    // Seal submap 1 into sealed set while still far away (no dedup yet)
    for (int i = 13; i <= 24; ++i) {
      stage1.addKeyframe(static_cast<double>(i), farPose, SE3::identity(), {});
    }
    size_t twoSealedVoxels = stage1.totalVoxels();
    CHECK(twoSealedVoxels > 11000 && twoSealedVoxels < 14000);

    // Pull submap 1 back onto submap 0 via loop closure so the two sealed submaps now overlap
    stage1.addLoopEdge(0, 12, SE3::identity());
    stage1.optimizePoseGraph(15);
    uint64_t svBeforeStage1 = stage1.staticMapVersion();

    // Fuse into active submap 2 at x=20m until total crosses 14000 -> triggers Stage 1 dedup early return
    SE3 activePose{Mat3f::identity(), Vec3f{20.0f, 0.0f, 0.0f}};
    stage1.fuseFrame(fA, activePose * T_bc);
    CHECK(stage1.voxelSizeM() <= 0.0251f);
    CHECK(stage1.totalVoxels() <= 14000);
    CHECK(stage1.staticMapVersion() > svBeforeStage1);
  }

  // Stage 3 fallback at max voxel size (0.50m) must restore headroom without livelock
  {
    MapBackend tiny(0.50f, 1000);
    tiny.setCameraExtrinsic(T_bc);
    tiny.addKeyframe(0.0, SE3::identity(), SE3::identity(), {});
    for (int s = 0; s < 35; ++s) {
      SE3 p{Mat3f::identity(), Vec3f{static_cast<float>(s) * 4.0f, 0.0f, 0.0f}};
      if (s > 0 && s % 12 == 0) tiny.addKeyframe(static_cast<double>(s), p, SE3::identity(), {});
      tiny.fuseFrame(fA, p * T_bc);
      tiny.fuseFrame(fA, p * T_bc);
    }
    CHECK(tiny.totalVoxels() <= 1000);
    CHECK(tiny.totalVoxels() > 300);
    // Verify the newest far region was actually recorded (no livelock)
    RenderSnapshot snapFar;
    tiny.extractRenderSnapshot(snapFar, 2);
    float maxX = -1e9f;
    for (int i = 0; i < snapFar.numVoxels; ++i) {
      maxX = std::max(maxX, snapFar.positions[static_cast<size_t>(i) * 3 + 0]);
    }
    CHECK(maxX > 100.0f);
  }

  std::printf("[PASS] testDefaultCapAndAutoCompaction\n");
}

void testIncrementalStaticActiveSnapshots() {
  MapBackend backend(0.025f, 5000);
  SE3 T_bc = SE3::opticalToBaseLink(0.0574f, 0.0f, 0.12f, 0.0f, 0.0f, 0.0f);
  backend.setCameraExtrinsic(T_bc);

  Intrinsics fullK{640, 400, 422.6f, 423.5f, 317.8f, 202.1f};
  std::vector<uint8_t> bgrA, dA;
  renderSyntheticRgbd(T_bc, fullK, bgrA, dA);
  RgbdFrame fA;
  CHECK(buildRgbdFrame(1.0, bgrA.data(), 640 * 3, 640, 400, true, dA.data(), 640 * 2, fullK, 0.15f, 4.0f, fA));

  // Initial keyframe + fusion inside submap 0 must NOT bump staticVersion during normal fuseFrame
  backend.addKeyframe(1.0, SE3::identity(), SE3::identity(), {});
  uint64_t sVer0 = backend.staticMapVersion();
  backend.fuseFrame(fA, T_bc);
  // Compaction ran under 5k cap here only if fA > 5000; test normal non-compacting fuse with a larger cap
  MapBackend smooth(0.025f, 200000);
  smooth.setCameraExtrinsic(T_bc);
  smooth.addKeyframe(1.0, SE3::identity(), SE3::identity(), {});
  uint64_t svInit = smooth.staticMapVersion();
  uint64_t vInit = smooth.mapVersion();
  smooth.fuseFrame(fA, T_bc);
  smooth.fuseFrame(fA, T_bc);
  CHECK(smooth.mapVersion() > vInit);
  CHECK(smooth.staticMapVersion() == svInit);

  // First incremental snapshot sees staticVersion changed from 0 -> svInit (0 static points, all points active)
  RenderSnapshot inc1;
  smooth.extractIncrementalRenderSnapshot(0, inc1, 2);
  CHECK(inc1.hasStaticData);
  CHECK(inc1.numStaticVoxels == 0);
  CHECK(inc1.numVoxels > 500);

  // Subsequent normal fuseFrame keeps staticVersion unchanged -> hasStaticData == false
  smooth.fuseFrame(fA, T_bc);
  RenderSnapshot inc2;
  smooth.extractIncrementalRenderSnapshot(inc1.staticVersion, inc2, 2);
  CHECK(!inc2.hasStaticData);
  CHECK(inc2.staticPositions.empty());
  CHECK(inc2.numStaticVoxels == 0);
  CHECK(inc2.numVoxels > 500);

  // Sealing submap 0 at keyframe 12 MUST bump staticVersion and move submap 0 points into static cloud
  SE3 cur = SE3::identity();
  for (int i = 1; i <= 12; ++i) {
    SE3 step{rotationFromRPY(0, 0, 0.02f), Vec3f{0.05f, 0.0f, 0.0f}};
    cur = cur * step;
    smooth.addKeyframe(1.0 + i * 0.1, cur, step, {});
  }
  CHECK(smooth.staticMapVersion() > svInit);
  RenderSnapshot incSeal;
  smooth.extractIncrementalRenderSnapshot(inc2.staticVersion, incSeal, 2);
  CHECK(incSeal.hasStaticData);
  CHECK(incSeal.numStaticVoxels > 500);
  CHECK(incSeal.numVoxels == 0);

  // Fusing in active submap 1 leaves staticVersion unchanged and only populates active points
  uint64_t svAfterSeal = incSeal.staticVersion;
  SE3 poseNew{Mat3f::identity(), Vec3f{3.0f, 0.0f, 0.0f}};
  smooth.fuseFrame(fA, poseNew * T_bc);
  smooth.fuseFrame(fA, poseNew * T_bc);
  CHECK(smooth.staticMapVersion() == svAfterSeal);
  RenderSnapshot incActive;
  smooth.extractIncrementalRenderSnapshot(svAfterSeal, incActive, 2);
  CHECK(!incActive.hasStaticData);
  CHECK(incActive.numVoxels > 500);

  // Total points across static + active equals full extractRenderSnapshot
  RenderSnapshot fullSnap;
  smooth.extractRenderSnapshot(fullSnap, 2);
  CHECK(incSeal.numStaticVoxels + incActive.numVoxels == fullSnap.numVoxels);

  // Loop closure pose-graph optimization MUST bump staticVersion and shift exported static coordinates
  RenderSnapshot beforeOpt;
  smooth.extractIncrementalRenderSnapshot(0, beforeOpt, 2);
  smooth.addLoopEdge(0, 12, SE3{Mat3f::identity(), Vec3f{0.5f, 0.0f, 0.0f}});
  smooth.optimizePoseGraph(8);
  CHECK(smooth.staticMapVersion() > svAfterSeal);
  RenderSnapshot afterOpt;
  smooth.extractIncrementalRenderSnapshot(svAfterSeal, afterOpt, 2);
  CHECK(afterOpt.hasStaticData);
  CHECK(afterOpt.numStaticVoxels == beforeOpt.numStaticVoxels);

  // Compaction MUST bump staticVersion (tested on `backend` with 5k cap)
  CHECK(backend.staticMapVersion() > sVer0);

  // VslamEngine::getIncrementalRenderSnapshotIfChanged with Kotlin initial sentinel UINT64_MAX (-1L)
  // plus loadMap -> configure(customCfg) -> reset applying customCfg
  {
    VslamEngine eng;
    VslamConfig cfg;
    cfg.topics = {"/rgb", "/depth", "/rgb_info", "/depth_info", "/odom", "/imu", "/scan"};
    eng.configure(cfg);
    eng.start();
    RosImage rgbImg{1.0, 640, 400, 1920, "bgr8", bgrA};
    RosImage dImg{1.0, 640, 400, 1280, "mono16", dA};
    eng.ingestRgbImage(std::move(rgbImg));
    eng.ingestDepthImage(std::move(dImg));

    constexpr uint64_t kSentinel = static_cast<uint64_t>(-1LL);
    RenderSnapshot eSnap;
    CHECK(eng.getIncrementalRenderSnapshotIfChanged(kSentinel, kSentinel, eSnap));
    CHECK(eSnap.hasStaticData);
    CHECK(eSnap.numVoxels > 500);
    // Unchanged versions must return false
    CHECK(!eng.getIncrementalRenderSnapshotIfChanged(eSnap.version, eSnap.staticVersion, eSnap));

    // loadMap -> configure(customCfg) -> reset must apply customCfg.maxVoxels on reset
    auto tmpEngineMap = (std::filesystem::temp_directory_path() / "vslam_eng_cfg_reset.rsvm").string();
    CHECK(eng.saveMap(tmpEngineMap));
    VslamEngine eng2;
    CHECK(eng2.loadMap(tmpEngineMap));
    VslamConfig customCfg = cfg;
    customCfg.voxelSizeM = 0.05f;
    customCfg.maxVoxels = 2000;
    eng2.configure(customCfg);
    eng2.reset();
    eng2.start();
    RosImage rgb2{2.0, 640, 400, 1920, "bgr8", bgrA};
    RosImage d2{2.0, 640, 400, 1280, "mono16", dA};
    eng2.ingestRgbImage(std::move(rgb2));
    eng2.ingestDepthImage(std::move(d2));
    CHECK(eng2.getStats().voxelCount > 0 && eng2.getStats().voxelCount <= 2000);
    std::filesystem::remove(tmpEngineMap);
  }

  // Save/load and reset MUST bump staticVersion
  auto tmpFile = (std::filesystem::temp_directory_path() / "vslam_split_test.rsvm").string();
  CHECK(smooth.saveMapBinary(tmpFile));
  uint64_t svBeforeLoad = smooth.staticMapVersion();
  CHECK(smooth.loadMapBinary(tmpFile));
  CHECK(smooth.staticMapVersion() > svBeforeLoad);
  std::filesystem::remove(tmpFile);

  uint64_t svBeforeReset = smooth.staticMapVersion();
  smooth.reset();
  CHECK(smooth.staticMapVersion() > svBeforeReset);
  RenderSnapshot incReset;
  smooth.extractIncrementalRenderSnapshot(svBeforeReset, incReset, 2);
  CHECK(incReset.hasStaticData);
  CHECK(incReset.numStaticVoxels == 0);
  CHECK(incReset.numVoxels == 0);

  std::printf("[PASS] testIncrementalStaticActiveSnapshots\n");
}

void testLaserScanAndImuGyroParsingAnd2dIcp() {
  TopicNames topics{"/rgb", "/depth", "/rgb_info", "/depth_info", "/odom", "/imu", "/scan_raw"};

  // 1. CBOR Tag-85 (float32 LE) LaserScan with valid, NaN, and +Inf ranges
  CborWriter cw;
  cw.map(3);
  cw.str("op"); cw.str("publish");
  cw.str("topic"); cw.str("/scan_raw");
  cw.str("msg");
  cw.map(6);
  cw.str("header"); cw.map(1); cw.str("stamp"); cw.map(2);
  cw.str("sec"); cw.uintVal(100); cw.str("nanosec"); cw.uintVal(500000000);
  cw.str("angle_min"); cw.float32(0.0f);
  cw.str("angle_increment"); cw.float32(0.01745329f);
  cw.str("range_min"); cw.float32(0.15f);
  cw.str("range_max"); cw.float32(10.0f);
  cw.str("ranges");
  float rawRanges[4] = {1.25f, std::numeric_limits<float>::infinity(), std::numeric_limits<float>::quiet_NaN(), 2.5f};
  std::vector<uint8_t> rawBytes(sizeof(rawRanges));
  std::memcpy(rawBytes.data(), rawRanges, sizeof(rawRanges));
  cw.tag(85);
  cw.bytes(rawBytes);

  ParsedMessage pm;
  CHECK(parseRosbridgeCbor(cw.buf.data(), cw.buf.size(), topics, pm));
  CHECK(pm.kind == ParsedTopicKind::LaserScan);
  CHECK(std::abs(pm.scan.stampSec - 100.5) < 1e-6);
  CHECK(pm.scan.ranges.size() == 4);
  CHECK(std::abs(pm.scan.ranges[0] - 1.25f) < 1e-4f);
  CHECK(pm.scan.ranges[1] == 0.0f);  // Inf sanitized to 0
  CHECK(pm.scan.ranges[2] == 0.0f);  // NaN sanitized to 0
  CHECK(std::abs(pm.scan.ranges[3] - 2.5f) < 1e-4f);

  // 2. JSON LaserScan with null beams
  std::string scanJson =
      R"({"op":"publish","topic":"/scan_raw","msg":{"header":{"stamp":{"sec":50,"nanosec":0}},"angle_min":0.0,"angle_increment":0.02,"range_min":0.15,"range_max":10.0,"ranges":[1.5,null,2.75,null]}})";
  ParsedMessage pmJson;
  CHECK(parseRosbridgeJson(scanJson, topics, pmJson));
  CHECK(pmJson.kind == ParsedTopicKind::LaserScan);
  CHECK(pmJson.scan.ranges.size() == 4);
  CHECK(std::abs(pmJson.scan.ranges[0] - 1.5f) < 1e-4f);
  CHECK(pmJson.scan.ranges[1] == 0.0f);
  CHECK(std::abs(pmJson.scan.ranges[2] - 2.75f) < 1e-4f);

  // 3. JSON IMU with angular_velocity
  std::string imuJson =
      R"({"op":"publish","topic":"/imu","msg":{"header":{"stamp":{"sec":50,"nanosec":100000000}},"orientation":{"x":0,"y":0,"z":0,"w":1},"angular_velocity":{"x":0.01,"y":-0.02,"z":0.45}}})";
  ParsedMessage pmImu;
  CHECK(parseRosbridgeJson(imuJson, topics, pmImu));
  CHECK(pmImu.kind == ParsedTopicKind::Imu);
  CHECK(pmImu.imu.hasGyro);
  CHECK(std::abs(pmImu.imu.gyroZ - 0.45f) < 1e-4f);

  // 4. 2D LiDAR ICP scan alignment with 25 deg rotation + translation from noisy prior
  SE3 T_bl{Mat3f::identity(), Vec3f{0.0115f, 0.0001f, 0.1644f}};
  SE3 pose0 = SE3::identity();
  float trueYaw = 25.0f * 3.14159265f / 180.0f;
  SE3 pose1{rotationFromRPY(0, 0, trueYaw), Vec3f{0.24f, -0.16f, 0.0f}};

  LidarScan2D s0, s1;
  CHECK(buildLidarScan2D(renderSyntheticLaserScan(1.0, pose0, T_bl), T_bl, 0.15f, 10.0f, s0));
  CHECK(buildLidarScan2D(renderSyntheticLaserScan(1.1, pose1, T_bl), T_bl, 0.15f, 10.0f, s1));
  CHECK(s0.pts.size() >= 300);

  LidarMatchResult res;
  // Noisy prior off by ~9 cm and ~8 deg
  CHECK(matchScanToReference2D(s0.pts, s1, 0.16f, -0.09f, trueYaw - 0.14f, 0.45f, 16, res));
  float posErr = std::hypot(res.dx - 0.24f, res.dy + 0.16f);
  float yawErrDeg = std::abs(wrapAngleDiff(res.dyaw, trueYaw)) * 180.0f / 3.14159265f;
  std::printf("[INFO] 2D LiDAR ICP: inliers=%d rmse=%.4fm posErr=%.4fm yawErr=%.2fdeg\n",
              res.inliers, res.rmseM, posErr, yawErrDeg);
  CHECK(posErr < 0.015f);
  CHECK(yawErrDeg < 0.5f);

  // 5. 360-degree heading-invariant LiDAR loop closure (175 deg reversed revisit from 0 deg initial guess!)
  float revYaw = 175.0f * 3.14159265f / 180.0f;
  SE3 poseRev{rotationFromRPY(0, 0, revYaw), Vec3f{0.22f, -0.18f, 0.0f}};
  LidarScan2D sRev;
  CHECK(buildLidarScan2D(renderSyntheticLaserScan(20.0, poseRev, T_bl), T_bl, 0.15f, 10.0f, sRev));

  std::vector<LidarPoint2D> candDown;
  downsampleScanForKeyframe(s0, candDown, 180);
  LidarMatchResult loopRes;
  CHECK(matchScanLoopClosure360(candDown, sRev, 0.0f, 0.0f, 0.0f, loopRes));
  float loopPosErr = std::hypot(loopRes.dx - 0.22f, loopRes.dy + 0.18f);
  float loopYawErrDeg = std::abs(wrapAngleDiff(loopRes.dyaw, revYaw)) * 180.0f / 3.14159265f;
  std::printf("[INFO] 360 LiDAR loop match: inliers=%d rmse=%.4fm posErr=%.4fm yawErr=%.2fdeg\n",
              loopRes.inliers, loopRes.rmseM, loopPosErr, loopYawErrDeg);
  CHECK(loopPosErr < 0.025f);
  CHECK(loopYawErrDeg < 1.0f);

  // 3b. Adversarial JSON/CBOR LaserScan & partial IMU angular_velocity checks
  {
    // "ranges": null must NOT fall through into "intensities": [...]
    std::string nullRanges =
        R"({"op":"publish","topic":"/scan_raw","msg":{"angle_min":0.0,"angle_increment":0.02,"ranges":null,"intensities":[1.0,2.0,3.0]}})";
    ParsedMessage pmBad;
    CHECK(!parseRosbridgeJson(nullRanges, topics, pmBad));

    // Double > FLT_MAX must not leak Inf into angle_increment
    std::string infAngle =
        R"({"op":"publish","topic":"/scan_raw","msg":{"angle_min":0.0,"angle_increment":1e100,"ranges":[1.0,2.0]}})";
    CHECK(!parseRosbridgeJson(infAngle, topics, pmBad));

    // Partial angular_velocity without valid z must NOT set hasGyro = true
    std::string partialGyro =
        R"({"op":"publish","topic":"/imu","msg":{"orientation":{"x":0,"y":0,"z":0,"w":1},"angular_velocity":{"x":0.1,"y":0.2,"z":null}}})";
    ParsedMessage pmPartImu;
    CHECK(parseRosbridgeJson(partialGyro, topics, pmPartImu));
    CHECK(!pmPartImu.imu.hasGyro);

    // Symmetric rectangular room & parallel corridor must be rejected by 360 loop matcher (no false loops!)
    LidarScan2D symScan;
    symScan.stampSec = 1.0;
    for (int i = 0; i < 120; ++i) {
      float t = -2.0f + 4.0f * (static_cast<float>(i) / 119.0f);
      symScan.pts.push_back({t, 1.5f, 0.0f, -1.0f});
      symScan.pts.push_back({t, -1.5f, 0.0f, 1.0f});
    }
    // Straight parallel corridor (unconstrained X axis): must reject!
    LidarMatchResult corrRes;
    CHECK(!matchScanLoopClosure360(symScan.pts, symScan, 0.0f, 0.0f, 0.0f, corrRes));

    // Perfectly symmetric 4m x 3m box: 0 deg and 180 deg match identically -> ambiguous -> must reject!
    for (int i = 0; i < 80; ++i) {
      float t = -1.5f + 3.0f * (static_cast<float>(i) / 79.0f);
      symScan.pts.push_back({2.0f, t, -1.0f, 0.0f});
      symScan.pts.push_back({-2.0f, t, 1.0f, 0.0f});
    }
    LidarMatchResult symRes;
    CHECK(!matchScanLoopClosure360(symScan.pts, symScan, 0.0f, 0.0f, 0.0f, symRes));
  }

  std::printf("[PASS] testLaserScanAndImuGyroParsingAnd2dIcp\n");
}

void testLidarTrackingBlankWallAnd180LoopClosure() {
  // 1. Featureless blank-wall tracking with noisy odom + IMU gyro + 2D LiDAR stays locked
  VslamEngine eng;
  VslamConfig cfg;
  cfg.topics = {"/rgb", "/depth", "/rgb_info", "/depth_info", "/odom", "/imu", "/scan_raw"};
  eng.configure(cfg);
  eng.start();

  SE3 T_bl{Mat3f::identity(), Vec3f{cfg.lidarX, cfg.lidarY, cfg.lidarZ}};

  // Completely blank RGB + zero depth (RGB-D visual & ICP cannot lock)
  std::vector<uint8_t> blankRgb(640 * 400 * 3, 128);
  std::vector<uint8_t> emptyDepth(640 * 400 * 2, 0);

  const float yawRate = 0.8f;  // rad/s
  for (int i = 0; i < 6; ++i) {
    double t = 10.0 + i * 0.1;
    SE3 gt{rotationFromRPY(0, 0, i * 0.1f * yawRate), Vec3f{i * 0.08f, -i * 0.03f, 0.0f}};
    // Deliberately slip/under-report wheel odom by 30%
    SE3 noisyOdom{rotationFromRPY(0, 0, i * 0.05f * yawRate), Vec3f{i * 0.06f, -i * 0.02f, 0.0f}};
    eng.ingestOdom({t, noisyOdom});
    RosImu imu;
    imu.stampSec = t;
    imu.orientation = Quatf::fromMat3(gt.R);
    imu.gyroZ = yawRate;
    imu.hasGyro = true;
    eng.ingestImu(imu);
    eng.ingestLaserScan(renderSyntheticLaserScan(t, gt, T_bl));

    RosImage rgb{t, 640, 400, 1920, "bgr8", blankRgb};
    RosImage dep{t, 640, 400, 1280, "mono16", emptyDepth};
    eng.ingestRgbImage(std::move(rgb));
    eng.ingestDepthImage(std::move(dep));
  }

  VslamStats st = eng.getStats();
  float gtX = 5 * 0.08f, gtY = -5 * 0.03f, gtYaw = 5 * 0.1f * yawRate;
  float posErr = std::hypot(st.x - gtX, st.y - gtY);
  float yawErrDeg = std::abs(wrapAngleDiff(st.yaw, gtYaw)) * 180.0f / 3.14159265f;
  std::printf("[INFO] Blank-wall LiDAR+gyro tracking: status=%d posErr=%.4fm yawErr=%.2fdeg\n",
              static_cast<int>(st.status), posErr, yawErrDeg);
  CHECK(st.status == TrackingStatus::Tracking);
  CHECK(posErr < 0.02f);
  CHECK(yawErrDeg < 1.0f);

  // 2. 180-degree reversed revisit loop closure purely via 2D LiDAR (0 visual keypoints!)
  MapBackend backend(0.025f, 200000);
  SE3 T_bc = SE3::opticalToBaseLink(cfg.camX, cfg.camY, cfg.camZ, 0, 0, 0);
  backend.setCameraExtrinsic(T_bc);

  // Build 13 ground-truth poses forming a loop back near origin facing 180 deg reversed,
  // while feeding drifted odometry poses (+3 cm/step drift) into addKeyframe.
  std::vector<SE3> gtPoses = {
      {rotationFromRPY(0, 0, 0.0f), Vec3f{0.0f, 0.0f, 0.0f}},
      {rotationFromRPY(0, 0, 0.0f), Vec3f{0.5f, 0.0f, 0.0f}},
      {rotationFromRPY(0, 0, 0.0f), Vec3f{1.0f, 0.0f, 0.0f}},
      {rotationFromRPY(0, 0, 0.4f), Vec3f{1.5f, 0.0f, 0.0f}},
      {rotationFromRPY(0, 0, 1.57f), Vec3f{1.5f, -0.5f, 0.0f}},
      {rotationFromRPY(0, 0, 1.57f), Vec3f{1.5f, -1.0f, 0.0f}},
      {rotationFromRPY(0, 0, 3.14f), Vec3f{1.0f, -1.0f, 0.0f}},
      {rotationFromRPY(0, 0, 3.14f), Vec3f{0.5f, -1.0f, 0.0f}},
      {rotationFromRPY(0, 0, 3.14f), Vec3f{0.0f, -1.0f, 0.0f}},
      {rotationFromRPY(0, 0, 2.35f), Vec3f{-0.5f, -0.8f, 0.0f}},
      {rotationFromRPY(0, 0, 1.57f), Vec3f{-0.5f, -0.4f, 0.0f}},
      {rotationFromRPY(0, 0, 3.14f), Vec3f{-0.2f, -0.1f, 0.0f}},
      {rotationFromRPY(0, 0, 3.14f), Vec3f{0.1f, 0.05f, 0.0f}},  // 180 deg reversed right next to kf 0!
  };

  SE3 drifted = SE3::identity();
  bool loopTriggered = false;
  float driftBefore = 0.0f;
  float driftAfter = 0.0f;
  for (size_t i = 0; i < gtPoses.size(); ++i) {
    SE3 step = SE3::identity();
    if (i > 0) {
      step = gtPoses[i - 1].inverse() * gtPoses[i];
      // Inject systematic odom drift (+0.03m, +0.02m, +0.015rad per keyframe)
      step.t.x += 0.03f;
      step.t.y += 0.02f;
      step.R = step.R * rotationFromRPY(0, 0, 0.015f);
      drifted = drifted * step;
    }
    LidarScan2D ls;
    CHECK(buildLidarScan2D(renderSyntheticLaserScan(static_cast<double>(i), gtPoses[i], T_bl), T_bl, 0.15f, 10.0f, ls));
    std::vector<LidarPoint2D> down;
    downsampleScanForKeyframe(ls, down, 180);
    float preErr = (drifted.t - gtPoses[i].t).norm();
    if (backend.addKeyframe(static_cast<double>(i), drifted, step, {}, down)) {
      loopTriggered = true;
      driftBefore = preErr;
      drifted = backend.currentRobotPose();
      driftAfter = (drifted.t - gtPoses[i].t).norm();
    }
  }

  std::printf("[INFO] 180-deg LiDAR loop closure: triggered=%d loops=%d driftBefore=%.3fm -> driftAfter=%.4fm\n",
              loopTriggered ? 1 : 0, backend.loopCount(), driftBefore, driftAfter);
  CHECK(loopTriggered);
  CHECK(backend.loopCount() >= 1);
  CHECK(driftBefore > 0.10f);
  CHECK(driftAfter < driftBefore * 0.25f);

  // 3. v3 .rsvm save/load preserves keyframe LiDAR scans
  auto tmpFile = (std::filesystem::temp_directory_path() / "vslam_v3_lidar.rsvm").string();
  CHECK(backend.saveMapBinary(tmpFile));
  MapBackend loaded;
  CHECK(loaded.loadMapBinary(tmpFile));
  CHECK(loaded.keyframes().size() == backend.keyframes().size());
  CHECK(loaded.keyframes()[0].lidarPts.size() == backend.keyframes()[0].lidarPts.size());
  CHECK(loaded.keyframes()[0].lidarPts.size() >= 100);
  std::filesystem::remove(tmpFile);

  std::printf("[PASS] testLidarTrackingBlankWallAnd180LoopClosure\n");
}

void testFusionQualityOptimizations() {
  // 1. Grazing-angle pixel rejection & depth-confidence weighting in MapBackend::fuseFrame
  MapBackend backend(0.05f, 50000);
  backend.addKeyframe(0.0, SE3::identity(), SE3::identity(), {});

  // Build synthetic 12x12 RgbdFrame with one grazing pixel (normal perpendicular to view ray)
  // and one frontal pixel observed first far (3.5 m, red) then close (0.75 m, blue).
  auto makeTinyFrame = [](float z, Vec3f normal, uint8_t r, uint8_t g, uint8_t b) {
    RgbdFrame f;
    f.width = 12;
    f.height = 12;
    size_t n = 144;
    f.depth.assign(n, 0.0f);
    f.vertices.assign(n, Vec3f{0, 0, 0});
    f.normals.assign(n, Vec3f{0, 0, 0});
    f.rgb.assign(n * 3, 0);
    size_t idx = 4 * 12 + 4;  // (x=4, y=4) hit by kFuseStep=2
    f.depth[idx] = z;
    f.vertices[idx] = {0.0f, 0.0f, z};
    f.normals[idx] = normal;
    f.rgb[idx * 3 + 0] = r;
    f.rgb[idx * 3 + 1] = g;
    f.rgb[idx * 3 + 2] = b;
    return f;
  };

  // Grazing surface (normal = (1,0,0), ray = (0,0,1) -> |ray.n| = 0 < 0.2) must be rejected
  RgbdFrame grazing = makeTinyFrame(1.5f, Vec3f{1.0f, 0.0f, 0.0f}, 255, 0, 0);
  backend.fuseFrame(grazing, SE3::identity());
  CHECK(backend.totalVoxels() == 0);

  // Depth-confidence weighting: observe same world point (0,0,3.5) first from origin (z=3.5m, R=200,B=0)
  // then from cam at z=2.75m (z_local=0.75m, R=0,B=200). Close observation must dominate (> 65% blue).
  RgbdFrame farObs = makeTinyFrame(3.5f, Vec3f{0.0f, 0.0f, -1.0f}, 200, 0, 0);
  RgbdFrame closeObs = makeTinyFrame(0.75f, Vec3f{0.0f, 0.0f, -1.0f}, 0, 0, 200);
  backend.fuseFrame(farObs, SE3::identity());
  backend.fuseFrame(closeObs, SE3{Mat3f::identity(), Vec3f{0.0f, 0.0f, 2.75f}});
  CHECK(backend.totalVoxels() == 1);
  RenderSnapshot snap;
  backend.extractRenderSnapshot(snap, 1);
  CHECK(snap.numVoxels == 1);
  // With equal 1/2 weighting blue would be 100; with depth-confidence weighting blue must be >= 140
  CHECK(snap.colors[2] >= 140);
  CHECK(snap.colors[0] <= 60);

  // 1b. Non-finite depth / normal in fuseFrame must be skipped safely without NaN poisoning
  {
    RgbdFrame bad = makeTinyFrame(std::numeric_limits<float>::quiet_NaN(), Vec3f{0, 0, -1}, 10, 20, 30);
    backend.fuseFrame(bad, SE3::identity());
    RgbdFrame badNorm = makeTinyFrame(1.5f, Vec3f{std::numeric_limits<float>::quiet_NaN(), 0, -1}, 10, 20, 30);
    backend.fuseFrame(badNorm, SE3{Mat3f::identity(), Vec3f{1.0f, 0.0f, 0.0f}});
    CHECK(backend.totalVoxels() == 2);
  }

  // 2. Fast-spin guard & stationary fusion throttle in VslamEngine
  VslamEngine eng;
  VslamConfig cfg;
  cfg.topics = {"/rgb", "/depth", "/rgb_info", "/depth_info", "/odom", "/imu", "/scan_raw"};
  eng.configure(cfg);
  eng.start();

  Intrinsics fullK{640, 400, 422.6f, 423.5f, 317.8f, 202.1f};
  SE3 T_bc = SE3::opticalToBaseLink(cfg.camX, cfg.camY, cfg.camZ, 0, 0, 0);
  SE3 T_bl{Mat3f::identity(), Vec3f{cfg.lidarX, cfg.lidarY, cfg.lidarZ}};

  auto feedFrame = [&](double t, const SE3& pose) {
    eng.ingestOdom({t, pose});
    RosImu imu;
    imu.stampSec = t;
    imu.orientation = Quatf::fromMat3(pose.R);
    eng.ingestImu(imu);
    eng.ingestLaserScan(renderSyntheticLaserScan(t, pose, T_bl));
    std::vector<uint8_t> bgr, dep;
    renderSyntheticRgbd(pose * T_bc, fullK, bgr, dep);
    eng.ingestRgbImage({t, 640, 400, 1920, "bgr8", std::move(bgr)});
    eng.ingestDepthImage({t, 640, 400, 1280, "mono16", std::move(dep)});
  };

  feedFrame(1.0, SE3::identity());
  int voxelsAfterInit = eng.getStats().voxelCount;
  CHECK(voxelsAfterInit > 500);

  // Sudden 0.35 rad (~20 deg) single-frame spin -> tracked cleanly by LiDAR, but RGB-D fusion skipped!
  feedFrame(1.1, {rotationFromRPY(0, 0, 0.35f), Vec3f{0, 0, 0}});
  CHECK(eng.getStats().status == TrackingStatus::Tracking);
  CHECK(eng.getStats().voxelCount == voxelsAfterInit);

  // Stationary fusion throttle: after 3 stationary frames, frame 4 must skip fuseFrame (version unchanged!)
  // First send frames without LiDAR so lidarSeq_ does not bump version
  {
    VslamEngine statEng;
    statEng.configure(cfg);
    statEng.start();
    auto feedStatic = [&](double t) {
      statEng.ingestOdom({t, SE3::identity()});
      std::vector<uint8_t> bgr, dep;
      renderSyntheticRgbd(T_bc, fullK, bgr, dep);
      statEng.ingestRgbImage({t, 640, 400, 1920, "bgr8", std::move(bgr)});
      statEng.ingestDepthImage({t, 640, 400, 1280, "mono16", std::move(dep)});
    };
    feedStatic(1.0);  // init (kf 0)
    feedStatic(1.1);  // stationaryFrames_=1 (fused)
    feedStatic(1.2);  // stationaryFrames_=2 (fused)
    feedStatic(1.3);  // stationaryFrames_=3 (fused)
    RenderSnapshot s3;
    statEng.getRenderSnapshot(s3);
    feedStatic(1.4);  // stationaryFrames_=4 -> fused (4%4==0)
    RenderSnapshot s4;
    statEng.getRenderSnapshot(s4);
    CHECK(s4.version > s3.version);
    feedStatic(1.5);  // stationaryFrames_=5 -> THROTTLED (no fuseFrame, version unchanged!)
    RenderSnapshot s5;
    statEng.getRenderSnapshot(s5);
    CHECK(s5.version == s4.version);
  }

  // First LiDAR arriving AFTER RGB-D init + robot motion must be transformed into lastKfPoseBase_ frame
  // without snapping the robot pose back to origin!
  {
    VslamEngine lateEng;
    lateEng.configure(cfg);
    lateEng.start();
    auto feedRgbdOnly = [&](double t, const SE3& p) {
      lateEng.ingestOdom({t, p});
      std::vector<uint8_t> bgr, dep;
      renderSyntheticRgbd(p * T_bc, fullK, bgr, dep);
      lateEng.ingestRgbImage({t, 640, 400, 1920, "bgr8", std::move(bgr)});
      lateEng.ingestDepthImage({t, 640, 400, 1280, "mono16", std::move(dep)});
    };
    feedRgbdOnly(1.0, SE3::identity());
    SE3 p1{Mat3f::identity(), Vec3f{0.12f, 0.0f, 0.0f}};
    // LiDAR arrives late at frame 1 (after moving +12 cm from kf 0)
    lateEng.ingestLaserScan(renderSyntheticLaserScan(1.1, p1, T_bl));
    feedRgbdOnly(1.1, p1);
    SE3 p2{Mat3f::identity(), Vec3f{0.16f, 0.0f, 0.0f}};
    lateEng.ingestLaserScan(renderSyntheticLaserScan(1.2, p2, T_bl));
    feedRgbdOnly(1.2, p2);
    VslamStats ls = lateEng.getStats();
    CHECK(std::abs(ls.x - 0.16f) < 0.03f);
  }

  // 3. Live 360-degree LiDAR ring in RenderSnapshot (world frame) + cleared on reset & ignored while paused
  {
    VslamEngine ringEng;
    ringEng.configure(cfg);
    ringEng.start();
    ringEng.ingestLaserScan(renderSyntheticLaserScan(5.0, SE3::identity(), T_bl));
    RenderSnapshot rSnap;
    constexpr uint64_t kSent = static_cast<uint64_t>(-1LL);
    CHECK(ringEng.getIncrementalRenderSnapshotIfChanged(kSent, kSent, rSnap));
    CHECK(rSnap.lidarRing.size() >= 300 * 3);
    // Z coordinate of ring points must match LiDAR mount height (~0.1644 m)
    CHECK(std::abs(rSnap.lidarRing[2] - cfg.lidarZ) < 1e-3f);
    // Reset + pause must clear lidarRing and ignore subsequent queued scans while paused
    uint64_t vBefore = rSnap.version;
    ringEng.pause();
    ringEng.reset();
    RenderSnapshot rCleared;
    CHECK(ringEng.getIncrementalRenderSnapshotIfChanged(vBefore, rSnap.staticVersion, rCleared));
    CHECK(rCleared.lidarRing.empty());
    ringEng.ingestLaserScan(renderSyntheticLaserScan(6.0, SE3::identity(), T_bl));
    RenderSnapshot rStillPaused;
    CHECK(!ringEng.getIncrementalRenderSnapshotIfChanged(rCleared.version, rCleared.staticVersion, rStillPaused));
  }

  std::printf("[PASS] testFusionQualityOptimizations\n");
}

}  // namespace

int main() {
  testMath3d();
  testCborAndJsonParsing();
  testHybridRgbdTracking();
  testLoopClosurePoseGraphAndPersistence();
  testEngineEndToEndAndResumeAfterLoad();
  testSubmapNoisePruningAndDeduplication();
  testDefaultCapAndAutoCompaction();
  testIncrementalStaticActiveSnapshots();
  testLaserScanAndImuGyroParsingAnd2dIcp();
  testLidarTrackingBlankWallAnd180LoopClosure();
  testFusionQualityOptimizations();
  std::printf("ALL VSLAM C++ UNIT TESTS PASSED!\n");
  return 0;
}
