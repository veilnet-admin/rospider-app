#include "cbor_ros.hpp"

#include <cmath>
#include <cstring>

namespace vslam {
namespace {

struct CborReader {
  const uint8_t* p;
  const uint8_t* end;

  bool eof() const { return p >= end; }

  bool readUint(uint8_t info, uint64_t& val) {
    if (info < 24) {
      val = info;
      return true;
    }
    if (info == 24) {
      if (end - p < 1) return false;
      val = *p++;
      return true;
    }
    if (info == 25) {
      if (end - p < 2) return false;
      val = (uint64_t(p[0]) << 8) | p[1];
      p += 2;
      return true;
    }
    if (info == 26) {
      if (end - p < 4) return false;
      val = (uint64_t(p[0]) << 24) | (uint64_t(p[1]) << 16) | (uint64_t(p[2]) << 8) | p[3];
      p += 4;
      return true;
    }
    if (info == 27) {
      if (end - p < 8) return false;
      val = 0;
      for (int i = 0; i < 8; ++i) val = (val << 8) | p[i];
      p += 8;
      return true;
    }
    return false;
  }

  bool skipItem() {
    if (eof()) return false;
    uint8_t b = *p++;
    uint8_t major = b >> 5;
    uint8_t info = b & 31;

    if (major == 6) {  // tag: skip tag number then tagged item
      uint64_t tag = 0;
      if (!readUint(info, tag)) return false;
      return skipItem();
    }
    if (major == 7) {
      if (info == 25) { if (end - p < 2) return false; p += 2; return true; }
      if (info == 26) { if (end - p < 4) return false; p += 4; return true; }
      if (info == 27) { if (end - p < 8) return false; p += 8; return true; }
      if (info == 24) { if (end - p < 1) return false; p += 1; return true; }
      return true;
    }
    if (info == 31) {
      // Indefinite length
      while (!eof()) {
        if (*p == 0xFF) { ++p; return true; }
        if (!skipItem()) return false;
      }
      return false;
    }
    uint64_t n = 0;
    if (!readUint(info, n)) return false;
    if (major == 0 || major == 1) return true;
    if (major == 2 || major == 3) {
      if (static_cast<uint64_t>(end - p) < n) return false;
      p += n;
      return true;
    }
    if (major == 4) {
      for (uint64_t i = 0; i < n; ++i) {
        if (!skipItem()) return false;
      }
      return true;
    }
    if (major == 5) {
      for (uint64_t i = 0; i < n; ++i) {
        if (!skipItem() || !skipItem()) return false;
      }
      return true;
    }
    return false;
  }

  bool readString(std::string& out) {
    if (eof()) return false;
    uint8_t b = *p++;
    if ((b >> 5) != 3) return false;
    uint64_t n = 0;
    if (!readUint(b & 31, n)) return false;
    if (static_cast<uint64_t>(end - p) < n) return false;
    out.assign(reinterpret_cast<const char*>(p), static_cast<size_t>(n));
    p += n;
    return true;
  }

  bool readBytes(std::vector<uint8_t>& out) {
    if (eof()) return false;
    uint8_t b = *p;
    // Unwrap CBOR typed-array tag (e.g. tag 64 = uint8 array, tag 69 = uint16le)
    if ((b >> 5) == 6) {
      ++p;
      uint64_t tag = 0;
      if (!readUint(b & 31, tag)) return false;
      if (eof()) return false;
      b = *p;
    }
    ++p;
    uint8_t major = b >> 5;
    uint8_t info = b & 31;
    if (major == 2) {
      uint64_t n = 0;
      if (!readUint(info, n)) return false;
      if (static_cast<uint64_t>(end - p) < n) return false;
      out.assign(p, p + n);
      p += n;
      return true;
    }
    if (major == 4) {
      // Fallback: array of uint8 integers
      uint64_t n = 0;
      if (!readUint(info, n)) return false;
      out.resize(static_cast<size_t>(n));
      for (uint64_t i = 0; i < n; ++i) {
        double v = 0;
        if (!readNumber(v)) return false;
        out[static_cast<size_t>(i)] = static_cast<uint8_t>(v);
      }
      return true;
    }
    return false;
  }

  bool readNumber(double& out) {
    if (eof()) return false;
    uint8_t b = *p++;
    uint8_t major = b >> 5;
    uint8_t info = b & 31;
    if (major == 6) {
      uint64_t tag = 0;
      if (!readUint(info, tag)) return false;
      return readNumber(out);
    }
    if (major == 0) {
      uint64_t v = 0;
      if (!readUint(info, v)) return false;
      out = static_cast<double>(v);
      return true;
    }
    if (major == 1) {
      uint64_t v = 0;
      if (!readUint(info, v)) return false;
      out = -1.0 - static_cast<double>(v);
      return true;
    }
    if (major == 7 && info == 26) {
      if (end - p < 4) return false;
      uint32_t bits = (uint32_t(p[0]) << 24) | (uint32_t(p[1]) << 16) | (uint32_t(p[2]) << 8) | p[3];
      p += 4;
      float f = 0.0f;
      std::memcpy(&f, &bits, 4);
      out = f;
      return true;
    }
    if (major == 7 && info == 27) {
      if (end - p < 8) return false;
      uint64_t bits = 0;
      for (int i = 0; i < 8; ++i) bits = (bits << 8) | p[i];
      p += 8;
      double d = 0.0;
      std::memcpy(&d, &bits, 8);
      out = d;
      return true;
    }
    return false;
  }

  bool readMapHeader(uint64_t& count) {
    if (eof()) return false;
    uint8_t b = *p++;
    if ((b >> 5) != 5) return false;
    return readUint(b & 31, count);
  }

  bool readArrayHeader(uint64_t& count) {
    if (eof()) return false;
    uint8_t b = *p++;
    if ((b >> 5) == 6) {
      uint64_t tag = 0;
      if (!readUint(b & 31, tag)) return false;
      if (eof()) return false;
      b = *p++;
    }
    if ((b >> 5) != 4) return false;
    return readUint(b & 31, count);
  }
};

bool parseHeaderStampCbor(CborReader& r, double& stampSec) {
  uint64_t count = 0;
  if (!r.readMapHeader(count)) return false;
  for (uint64_t i = 0; i < count; ++i) {
    std::string k;
    if (!r.readString(k)) return false;
    if (k == "stamp") {
      uint64_t sc = 0;
      if (!r.readMapHeader(sc)) return false;
      double sec = 0.0, nsec = 0.0;
      for (uint64_t j = 0; j < sc; ++j) {
        std::string sk;
        if (!r.readString(sk)) return false;
        double v = 0.0;
        if (sk == "sec" || sk == "secs") {
          if (!r.readNumber(v)) return false;
          sec = v;
        } else if (sk == "nanosec" || sk == "nsecs") {
          if (!r.readNumber(v)) return false;
          nsec = v;
        } else {
          if (!r.skipItem()) return false;
        }
      }
      stampSec = sec + nsec * 1e-9;
    } else {
      if (!r.skipItem()) return false;
    }
  }
  return true;
}

bool parseImageCbor(CborReader& r, RosImage& img) {
  uint64_t count = 0;
  if (!r.readMapHeader(count)) return false;
  for (uint64_t i = 0; i < count; ++i) {
    std::string k;
    if (!r.readString(k)) return false;
    if (k == "header") {
      if (!parseHeaderStampCbor(r, img.stampSec)) return false;
    } else if (k == "width") {
      double v = 0;
      if (!r.readNumber(v)) return false;
      img.width = static_cast<uint32_t>(v);
    } else if (k == "height") {
      double v = 0;
      if (!r.readNumber(v)) return false;
      img.height = static_cast<uint32_t>(v);
    } else if (k == "step") {
      double v = 0;
      if (!r.readNumber(v)) return false;
      img.step = static_cast<uint32_t>(v);
    } else if (k == "encoding") {
      if (!r.readString(img.encoding)) return false;
    } else if (k == "data") {
      if (!r.readBytes(img.data)) return false;
    } else {
      if (!r.skipItem()) return false;
    }
  }
  return img.width > 0 && img.height > 0 && !img.data.empty();
}

bool parseVec3Cbor(CborReader& r, Vec3f& v) {
  uint64_t c = 0;
  if (!r.readMapHeader(c)) return false;
  for (uint64_t i = 0; i < c; ++i) {
    std::string k;
    if (!r.readString(k)) return false;
    double val = 0;
    if (k == "x") { if (!r.readNumber(val)) return false; v.x = static_cast<float>(val); }
    else if (k == "y") { if (!r.readNumber(val)) return false; v.y = static_cast<float>(val); }
    else if (k == "z") { if (!r.readNumber(val)) return false; v.z = static_cast<float>(val); }
    else { if (!r.skipItem()) return false; }
  }
  return true;
}

bool parseQuatCbor(CborReader& r, Quatf& q) {
  uint64_t c = 0;
  if (!r.readMapHeader(c)) return false;
  for (uint64_t i = 0; i < c; ++i) {
    std::string k;
    if (!r.readString(k)) return false;
    double val = 0;
    if (k == "x") { if (!r.readNumber(val)) return false; q.x = static_cast<float>(val); }
    else if (k == "y") { if (!r.readNumber(val)) return false; q.y = static_cast<float>(val); }
    else if (k == "z") { if (!r.readNumber(val)) return false; q.z = static_cast<float>(val); }
    else if (k == "w") { if (!r.readNumber(val)) return false; q.w = static_cast<float>(val); }
    else { if (!r.skipItem()) return false; }
  }
  return true;
}

bool parsePoseCbor(CborReader& r, SE3& pose) {
  uint64_t c = 0;
  if (!r.readMapHeader(c)) return false;
  Quatf q{};
  for (uint64_t i = 0; i < c; ++i) {
    std::string k;
    if (!r.readString(k)) return false;
    if (k == "position") { if (!parseVec3Cbor(r, pose.t)) return false; }
    else if (k == "orientation") { if (!parseQuatCbor(r, q)) return false; }
    else { if (!r.skipItem()) return false; }
  }
  pose.R = q.toMat3();
  return true;
}

bool parseOdomCbor(CborReader& r, RosOdometry& odom) {
  uint64_t c = 0;
  if (!r.readMapHeader(c)) return false;
  for (uint64_t i = 0; i < c; ++i) {
    std::string k;
    if (!r.readString(k)) return false;
    if (k == "header") {
      if (!parseHeaderStampCbor(r, odom.stampSec)) return false;
    } else if (k == "pose") {
      uint64_t pc = 0;
      if (!r.readMapHeader(pc)) return false;
      for (uint64_t j = 0; j < pc; ++j) {
        std::string pk;
        if (!r.readString(pk)) return false;
        if (pk == "pose") { if (!parsePoseCbor(r, odom.pose)) return false; }
        else { if (!r.skipItem()) return false; }
      }
    } else {
      if (!r.skipItem()) return false;
    }
  }
  return true;
}

bool parseImuCbor(CborReader& r, RosImu& imu) {
  uint64_t c = 0;
  if (!r.readMapHeader(c)) return false;
  for (uint64_t i = 0; i < c; ++i) {
    std::string k;
    if (!r.readString(k)) return false;
    if (k == "header") { if (!parseHeaderStampCbor(r, imu.stampSec)) return false; }
    else if (k == "orientation") { if (!parseQuatCbor(r, imu.orientation)) return false; }
    else if (k == "angular_velocity") { if (!parseVec3Cbor(r, imu.angularVelocity)) return false; }
    else if (k == "linear_acceleration") { if (!parseVec3Cbor(r, imu.linearAcceleration)) return false; }
    else { if (!r.skipItem()) return false; }
  }
  return true;
}

bool parseCameraInfoCbor(CborReader& r, RosCameraInfo& info) {
  uint64_t c = 0;
  if (!r.readMapHeader(c)) return false;
  for (uint64_t i = 0; i < c; ++i) {
    std::string k;
    if (!r.readString(k)) return false;
    if (k == "width") {
      double v = 0;
      if (!r.readNumber(v)) return false;
      info.width = static_cast<uint32_t>(v);
    } else if (k == "height") {
      double v = 0;
      if (!r.readNumber(v)) return false;
      info.height = static_cast<uint32_t>(v);
    } else if (k == "k" || k == "K") {
      // Handle either CBOR array of 9 doubles OR tag-82 float64 typed byte string (72 bytes)
      if (!r.eof() && ((*r.p) >> 5) == 6) {
        uint8_t tb = *r.p++;
        uint64_t tag = 0;
        if (!r.readUint(tb & 31, tag)) return false;
        std::vector<uint8_t> raw;
        if (!r.readBytes(raw)) return false;
        if (raw.size() >= 72) {
          double kv[9];
          std::memcpy(kv, raw.data(), 72);
          info.fx = static_cast<float>(kv[0]);
          info.cx = static_cast<float>(kv[2]);
          info.fy = static_cast<float>(kv[4]);
          info.cy = static_cast<float>(kv[5]);
        }
      } else {
        uint64_t ac = 0;
        if (!r.readArrayHeader(ac)) return false;
        double kv[9] = {0};
        for (uint64_t j = 0; j < ac; ++j) {
          double v = 0;
          if (!r.readNumber(v)) return false;
          if (j < 9) kv[j] = v;
        }
        info.fx = static_cast<float>(kv[0]);
        info.cx = static_cast<float>(kv[2]);
        info.fy = static_cast<float>(kv[4]);
        info.cy = static_cast<float>(kv[5]);
      }
    } else {
      if (!r.skipItem()) return false;
    }
  }
  return info.fx > 0.0f && info.fy > 0.0f;
}

ParsedTopicKind classifyTopic(const std::string& topic, const TopicNames& t) {
  if (topic == t.rgb) return ParsedTopicKind::RgbImage;
  if (topic == t.depth) return ParsedTopicKind::DepthImage;
  if (topic == t.rgbInfo || topic == t.depthInfo) return ParsedTopicKind::CameraInfo;
  if (topic == t.odom) return ParsedTopicKind::Odometry;
  if (topic == t.imu) return ParsedTopicKind::Imu;
  return ParsedTopicKind::None;
}

// Lightweight JSON helpers for non-image rosbridge topics (/odom, /imu, /camera_info)
bool findJsonNumber(const std::string& s, const std::string& key, size_t startPos, size_t endPos, double& out) {
  std::string pat = "\"" + key + "\"";
  size_t pos = s.find(pat, startPos);
  if (pos == std::string::npos || pos >= endPos) return false;
  pos = s.find(':', pos + pat.size());
  if (pos == std::string::npos || pos >= endPos) return false;
  ++pos;
  while (pos < endPos && (s[pos] == ' ' || s[pos] == '\t' || s[pos] == '\n')) ++pos;
  char* endPtr = nullptr;
  out = std::strtod(s.c_str() + pos, &endPtr);
  return endPtr != s.c_str() + pos;
}

bool findJsonString(const std::string& s, const std::string& key, size_t startPos, std::string& out) {
  std::string pat = "\"" + key + "\"";
  size_t pos = s.find(pat, startPos);
  if (pos == std::string::npos) return false;
  pos = s.find(':', pos + pat.size());
  if (pos == std::string::npos) return false;
  size_t q1 = s.find('"', pos + 1);
  if (q1 == std::string::npos) return false;
  size_t q2 = s.find('"', q1 + 1);
  if (q2 == std::string::npos) return false;
  out = s.substr(q1 + 1, q2 - q1 - 1);
  return true;
}

bool findJsonBlock(const std::string& s, const std::string& key, size_t startPos, size_t& bStart, size_t& bEnd) {
  std::string pat = "\"" + key + "\"";
  size_t pos = s.find(pat, startPos);
  if (pos == std::string::npos) return false;
  pos = s.find('{', pos + pat.size());
  if (pos == std::string::npos) return false;
  int depth = 0;
  for (size_t i = pos; i < s.size(); ++i) {
    if (s[i] == '{') ++depth;
    else if (s[i] == '}') {
      --depth;
      if (depth == 0) {
        bStart = pos;
        bEnd = i + 1;
        return true;
      }
    }
  }
  return false;
}

}  // namespace

bool parseRosbridgeCbor(const uint8_t* data, size_t len, const TopicNames& topics, ParsedMessage& out) {
  if (!data || len == 0) return false;
  CborReader r{data, data + len};
  uint64_t count = 0;
  if (!r.readMapHeader(count)) return false;

  std::string op;
  std::string topic;
  const uint8_t* msgStart = nullptr;

  for (uint64_t i = 0; i < count; ++i) {
    std::string k;
    if (!r.readString(k)) return false;
    if (k == "op") {
      if (!r.readString(op)) return false;
    } else if (k == "topic") {
      if (!r.readString(topic)) return false;
    } else if (k == "msg") {
      msgStart = r.p;
      if (!r.skipItem()) return false;
    } else {
      if (!r.skipItem()) return false;
    }
  }

  if (op != "publish" || !msgStart) return false;
  ParsedTopicKind kind = classifyTopic(topic, topics);
  if (kind == ParsedTopicKind::None) return false;

  out.kind = kind;
  out.topic = topic;
  CborReader mr{msgStart, data + len};
  switch (kind) {
    case ParsedTopicKind::RgbImage:
    case ParsedTopicKind::DepthImage:
      return parseImageCbor(mr, out.image);
    case ParsedTopicKind::CameraInfo:
      return parseCameraInfoCbor(mr, out.cameraInfo);
    case ParsedTopicKind::Odometry:
      return parseOdomCbor(mr, out.odom);
    case ParsedTopicKind::Imu:
      return parseImuCbor(mr, out.imu);
    default:
      return false;
  }
}

bool parseRosbridgeJson(const std::string& json, const TopicNames& topics, ParsedMessage& out) {
  std::string op, topic;
  if (!findJsonString(json, "op", 0, op) || op != "publish") return false;
  if (!findJsonString(json, "topic", 0, topic)) return false;
  ParsedTopicKind kind = classifyTopic(topic, topics);
  if (kind == ParsedTopicKind::None) return false;

  size_t ms = 0, me = 0;
  if (!findJsonBlock(json, "msg", 0, ms, me)) return false;

  out.kind = kind;
  out.topic = topic;

  auto parseStamp = [&](double& stampSec) {
    size_t ss = 0, se = 0;
    if (findJsonBlock(json, "stamp", ms, ss, se) && se <= me) {
      double sec = 0.0, nsec = 0.0;
      if (!findJsonNumber(json, "sec", ss, se, sec)) findJsonNumber(json, "secs", ss, se, sec);
      if (!findJsonNumber(json, "nanosec", ss, se, nsec)) findJsonNumber(json, "nsecs", ss, se, nsec);
      stampSec = sec + nsec * 1e-9;
    }
  };

  if (kind == ParsedTopicKind::Odometry) {
    parseStamp(out.odom.stampSec);
    size_t ps = 0, pe = 0;
    if (!findJsonBlock(json, "position", ms, ps, pe) || pe > me) return false;
    double x = 0, y = 0, z = 0;
    findJsonNumber(json, "x", ps, pe, x);
    findJsonNumber(json, "y", ps, pe, y);
    findJsonNumber(json, "z", ps, pe, z);
    out.odom.pose.t = {static_cast<float>(x), static_cast<float>(y), static_cast<float>(z)};

    size_t os = 0, oe = 0;
    if (!findJsonBlock(json, "orientation", ms, os, oe) || oe > me) return false;
    double qx = 0, qy = 0, qz = 0, qw = 1;
    findJsonNumber(json, "x", os, oe, qx);
    findJsonNumber(json, "y", os, oe, qy);
    findJsonNumber(json, "z", os, oe, qz);
    findJsonNumber(json, "w", os, oe, qw);
    out.odom.pose.R = Quatf{static_cast<float>(qx), static_cast<float>(qy),
                            static_cast<float>(qz), static_cast<float>(qw)}.toMat3();
    return true;
  }

  if (kind == ParsedTopicKind::Imu) {
    parseStamp(out.imu.stampSec);
    size_t os = 0, oe = 0;
    if (findJsonBlock(json, "orientation", ms, os, oe) && oe <= me) {
      double qx = 0, qy = 0, qz = 0, qw = 1;
      findJsonNumber(json, "x", os, oe, qx);
      findJsonNumber(json, "y", os, oe, qy);
      findJsonNumber(json, "z", os, oe, qz);
      findJsonNumber(json, "w", os, oe, qw);
      out.imu.orientation = Quatf{static_cast<float>(qx), static_cast<float>(qy),
                                  static_cast<float>(qz), static_cast<float>(qw)}.normalized();
    }
    size_t as = 0, ae = 0;
    if (findJsonBlock(json, "linear_acceleration", ms, as, ae) && ae <= me) {
      double ax = 0, ay = 0, az = 9.81;
      findJsonNumber(json, "x", as, ae, ax);
      findJsonNumber(json, "y", as, ae, ay);
      findJsonNumber(json, "z", as, ae, az);
      out.imu.linearAcceleration = {static_cast<float>(ax), static_cast<float>(ay), static_cast<float>(az)};
    }
    return true;
  }

  if (kind == ParsedTopicKind::CameraInfo) {
    double w = 0, h = 0;
    findJsonNumber(json, "width", ms, me, w);
    findJsonNumber(json, "height", ms, me, h);
    out.cameraInfo.width = static_cast<uint32_t>(w);
    out.cameraInfo.height = static_cast<uint32_t>(h);
    size_t kp = json.find("\"k\"", ms);
    if (kp == std::string::npos || kp >= me) kp = json.find("\"K\"", ms);
    if (kp == std::string::npos || kp >= me) return false;
    size_t lb = json.find('[', kp);
    size_t rb = json.find(']', lb);
    if (lb == std::string::npos || rb == std::string::npos || rb > me) return false;
    double kv[9] = {0};
    const char* cur = json.c_str() + lb + 1;
    const char* lim = json.c_str() + rb;
    for (int i = 0; i < 9 && cur < lim; ++i) {
      while (cur < lim && (*cur == ' ' || *cur == ',' || *cur == '\n')) ++cur;
      char* next = nullptr;
      kv[i] = std::strtod(cur, &next);
      if (next == cur) break;
      cur = next;
    }
    out.cameraInfo.fx = static_cast<float>(kv[0]);
    out.cameraInfo.cx = static_cast<float>(kv[2]);
    out.cameraInfo.fy = static_cast<float>(kv[4]);
    out.cameraInfo.cy = static_cast<float>(kv[5]);
    return out.cameraInfo.fx > 0.0f && out.cameraInfo.fy > 0.0f;
  }

  return false;
}

}  // namespace vslam
