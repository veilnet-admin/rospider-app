#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "math3d.hpp"

namespace vslam {

struct RosImage {
  double stampSec = 0.0;
  uint32_t width = 0;
  uint32_t height = 0;
  uint32_t step = 0;
  std::string encoding;
  std::vector<uint8_t> data;
};

struct RosCameraInfo {
  uint32_t width = 0;
  uint32_t height = 0;
  float fx = 0.0f;
  float fy = 0.0f;
  float cx = 0.0f;
  float cy = 0.0f;
};

struct RosOdometry {
  double stampSec = 0.0;
  SE3 pose = SE3::identity();
};

struct RosImu {
  double stampSec = 0.0;
  Quatf orientation{0.0f, 0.0f, 0.0f, 0.0f};  // all-zero indicates orientation unavailable
  float gyroX = 0.0f;
  float gyroY = 0.0f;
  float gyroZ = 0.0f;
  bool hasGyro = false;
};

struct RosLaserScan {
  double stampSec = 0.0;
  float angleMin = 0.0f;
  float angleIncrement = 0.0f;
  float rangeMin = 0.0f;
  float rangeMax = 0.0f;
  std::vector<float> ranges;
};

enum class ParsedTopicKind {
  None,
  RgbImage,
  DepthImage,
  CameraInfo,
  Odometry,
  Imu,
  LaserScan,
};

struct TopicNames {
  std::string rgb;
  std::string depth;
  std::string rgbInfo;
  std::string depthInfo;
  std::string odom;
  std::string imu;
  std::string scan;
};

struct ParsedMessage {
  ParsedTopicKind kind = ParsedTopicKind::None;
  std::string topic;
  RosImage image;
  RosCameraInfo cameraInfo;
  RosOdometry odom;
  RosImu imu;
  RosLaserScan scan;
};

// Parse a rosbridge binary CBOR WebSocket frame into a typed ROS message.
bool parseRosbridgeCbor(const uint8_t* data, size_t len, const TopicNames& topics, ParsedMessage& out);

// Parse a rosbridge JSON text WebSocket frame (for small messages like /odom, /imu, /camera_info).
bool parseRosbridgeJson(const std::string& json, const TopicNames& topics, ParsedMessage& out);

}  // namespace vslam
