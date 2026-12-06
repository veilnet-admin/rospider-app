#include "cbor_ros.hpp"

#include <cmath>
#include <cstdlib>
#include <cstring>
#include <limits>

namespace vslam {
namespace {

constexpr int kMaxCborDepth = 32;
constexpr uint64_t kMaxImageBytes = 32ULL * 1024ULL * 1024ULL;
constexpr size_t kMaxLaserBeams = 8192;

bool safeToUint32(double v, uint32_t& out) {
  if (!std::isfinite(v) || v < 0.0 || v > static_cast<double>(std::numeric_limits<uint32_t>::max())) {
    return false;
  }
  out = static_cast<uint32_t>(v);
  return true;
}

bool safeToFloat(double v, float& out) {
  if (!std::isfinite(v) || std::abs(v) > static_cast<double>(std::numeric_limits<float>::max())) {
    return false;
  }
  out = static_cast<float>(v);
  return std::isfinite(out);
}

double decodeFloat16(uint16_t h) {
  int sign = (h >> 15) & 1;
  int exp = (h >> 10) & 0x1F;
  int mant = h & 0x3FF;
  double val = 0.0;
  if (exp == 0) {
    val = std::ldexp(static_cast<double>(mant), -24);
  } else if (exp == 31) {
    val = (mant == 0) ? std::numeric_limits<double>::infinity() : std::numeric_limits<double>::quiet_NaN();
  } else {
    val = std::ldexp(static_cast<double>(mant + 1024), exp - 25);
  }
  return sign ? -val : val;
}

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

  bool skipItem(int depth = 0) {
    if (eof() || depth > kMaxCborDepth) return false;
    uint8_t b = *p++;
    uint8_t major = b >> 5;
    uint8_t info = b & 31;

    if (major == 6) {
      uint64_t tag = 0;
      if (!readUint(info, tag)) return false;
      return skipItem(depth + 1);
    }
    if (major == 7) {
      if (info == 31) return false;  // stray break code is not a valid standalone item
      if (info == 25) { if (end - p < 2) return false; p += 2; return true; }
      if (info == 26) { if (end - p < 4) return false; p += 4; return true; }
      if (info == 27) { if (end - p < 8) return false; p += 8; return true; }
      if (info == 24) { if (end - p < 1) return false; p += 1; return true; }
      return info <= 23;
    }
    if (info == 31) {
      if (major != 2 && major != 3 && major != 4 && major != 5) return false;
      while (!eof()) {
        if (*p == 0xFF) { ++p; return true; }
        if (major == 5) {
          if (!skipItem(depth + 1) || !skipItem(depth + 1)) return false;
        } else {
          if (!skipItem(depth + 1)) return false;
        }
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
      if (n > static_cast<uint64_t>(end - p)) return false;
      for (uint64_t i = 0; i < n; ++i) {
        if (!skipItem(depth + 1)) return false;
      }
      return true;
    }
    if (major == 5) {
      if (n > static_cast<uint64_t>(end - p) / 2) return false;
      for (uint64_t i = 0; i < n; ++i) {
        if (!skipItem(depth + 1) || !skipItem(depth + 1)) return false;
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

  bool readBytes(std::vector<uint8_t>& out, uint64_t* outTag = nullptr, uint64_t maxBytes = kMaxImageBytes) {
    if (eof()) return false;
    uint8_t b = *p;
    if ((b >> 5) == 6) {
      ++p;
      uint64_t tag = 0;
      if (!readUint(b & 31, tag)) return false;
      if (outTag) *outTag = tag;
      if (eof()) return false;
      b = *p;
    }
    ++p;
    uint8_t major = b >> 5;
    uint8_t info = b & 31;
    if (major == 2) {
      uint64_t n = 0;
      if (!readUint(info, n)) return false;
      if (n > maxBytes || static_cast<uint64_t>(end - p) < n) return false;
      out.assign(p, p + n);
      p += n;
      return true;
    }
    if (major == 4) {
      uint64_t n = 0;
      if (!readUint(info, n)) return false;
      if (n > maxBytes || n > static_cast<uint64_t>(end - p)) return false;
      out.resize(static_cast<size_t>(n));
      for (size_t i = 0; i < static_cast<size_t>(n); ++i) {
        double v = 0;
        if (!readNumber(v) || !std::isfinite(v) || v < 0.0 || v > 255.0) return false;
        out[i] = static_cast<uint8_t>(v);
      }
      return true;
    }
    return false;
  }

  bool readNumber(double& out, int depth = 0) {
    if (eof() || depth > kMaxCborDepth) return false;
    uint8_t b = *p++;
    uint8_t major = b >> 5;
    uint8_t info = b & 31;
    if (major == 6) {
      uint64_t tag = 0;
      if (!readUint(info, tag)) return false;
      return readNumber(out, depth + 1);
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
    if (major == 7 && info == 25) {
      if (end - p < 2) return false;
      uint16_t h = static_cast<uint16_t>((uint16_t(p[0]) << 8) | p[1]);
      p += 2;
      out = decodeFloat16(h);
      return std::isfinite(out);
    }
    if (major == 7 && info == 26) {
      if (end - p < 4) return false;
      uint32_t bits = (uint32_t(p[0]) << 24) | (uint32_t(p[1]) << 16) | (uint32_t(p[2]) << 8) | p[3];
      p += 4;
      float f = 0.0f;
      std::memcpy(&f, &bits, 4);
      out = f;
      return std::isfinite(out);
    }
    if (major == 7 && info == 27) {
      if (end - p < 8) return false;
      uint64_t bits = 0;
      for (int i = 0; i < 8; ++i) bits = (bits << 8) | p[i];
      p += 8;
      double d = 0.0;
      std::memcpy(&d, &bits, 8);
      out = d;
      return std::isfinite(out);
    }
    return false;
  }

  // Read a numeric item, permitting NaN/Inf/null/undefined (sets *isValid = false instead of failing).
  bool readLenientFloat(float& out, bool& isValid, int depth = 0) {
    isValid = false;
    out = 0.0f;
    if (eof() || depth > kMaxCborDepth) return false;
    uint8_t b = *p++;
    uint8_t major = b >> 5;
    uint8_t info = b & 31;
    if (major == 6) {
      uint64_t tag = 0;
      if (!readUint(info, tag)) return false;
      return readLenientFloat(out, isValid, depth + 1);
    }
    if (major == 0) {
      uint64_t v = 0;
      if (!readUint(info, v)) return false;
      out = static_cast<float>(v);
      isValid = std::isfinite(out);
      return true;
    }
    if (major == 1) {
      uint64_t v = 0;
      if (!readUint(info, v)) return false;
      out = static_cast<float>(-1.0 - static_cast<double>(v));
      isValid = std::isfinite(out);
      return true;
    }
    if (major == 7) {
      if (info == 22 || info == 23) return true;  // null / undefined
      if (info == 25) {
        if (end - p < 2) return false;
        uint16_t h = static_cast<uint16_t>((uint16_t(p[0]) << 8) | p[1]);
        p += 2;
        double d = decodeFloat16(h);
        if (std::isfinite(d)) { out = static_cast<float>(d); isValid = true; }
        return true;
      }
      if (info == 26) {
        if (end - p < 4) return false;
        uint32_t bits = (uint32_t(p[0]) << 24) | (uint32_t(p[1]) << 16) | (uint32_t(p[2]) << 8) | p[3];
        p += 4;
        float f = 0.0f;
        std::memcpy(&f, &bits, 4);
        if (std::isfinite(f)) { out = f; isValid = true; }
        return true;
      }
      if (info == 27) {
        if (end - p < 8) return false;
        uint64_t bits = 0;
        for (int i = 0; i < 8; ++i) bits = (bits << 8) | p[i];
        p += 8;
        double d = 0.0;
        std::memcpy(&d, &bits, 8);
        if (safeToFloat(d, out)) isValid = true;
        return true;
      }
    }
    return false;
  }

  bool readFloatArray(std::vector<float>& out) {
    out.clear();
    if (eof()) return false;
    uint8_t b = *p;
    if ((b >> 5) == 6) {
      uint64_t tag = 0;
      std::vector<uint8_t> raw;
      if (!readBytes(raw, &tag, kMaxLaserBeams * 8ULL)) return false;
      if (tag == 85 && (raw.size() % 4) == 0) {
        // RFC 8746 tag 85: IEEE 754 binary32 little-endian array
        size_t count = raw.size() / 4;
        if (count > kMaxLaserBeams) return false;
        out.resize(count);
        for (size_t i = 0; i < count; ++i) {
          float f = 0.0f;
          std::memcpy(&f, raw.data() + i * 4, 4);
          out[i] = std::isfinite(f) ? f : 0.0f;
        }
        return true;
      }
      if (tag == 81 && (raw.size() % 4) == 0) {
        // RFC 8746 tag 81: IEEE 754 binary32 big-endian array
        size_t count = raw.size() / 4;
        if (count > kMaxLaserBeams) return false;
        out.resize(count);
        for (size_t i = 0; i < count; ++i) {
          uint32_t bits = (uint32_t(raw[i * 4 + 0]) << 24) | (uint32_t(raw[i * 4 + 1]) << 16) |
                          (uint32_t(raw[i * 4 + 2]) << 8) | raw[i * 4 + 3];
          float f = 0.0f;
          std::memcpy(&f, &bits, 4);
          out[i] = std::isfinite(f) ? f : 0.0f;
        }
        return true;
      }
      if ((tag == 86 || tag == 82) && (raw.size() % 8) == 0) {
        // RFC 8746 tag 86 (binary64 LE) / tag 82 (binary64 BE)
        size_t count = raw.size() / 8;
        if (count > kMaxLaserBeams) return false;
        out.resize(count);
        for (size_t i = 0; i < count; ++i) {
          double d = 0.0;
          if (tag == 86) {
            std::memcpy(&d, raw.data() + i * 8, 8);
          } else {
            uint64_t bits = 0;
            for (int j = 0; j < 8; ++j) bits = (bits << 8) | raw[i * 8 + j];
            std::memcpy(&d, &bits, 8);
          }
          float f = 0.0f;
          out[i] = safeToFloat(d, f) ? f : 0.0f;
        }
        return true;
      }
      return false;
    }

    ++p;
    uint8_t major = b >> 5;
    uint8_t info = b & 31;
    if (major != 4) return false;
    if (info == 31) {
      while (!eof()) {
        if (*p == 0xFF) { ++p; return true; }
        if (out.size() >= kMaxLaserBeams) return false;
        float v = 0.0f;
        bool ok = false;
        if (!readLenientFloat(v, ok)) return false;
        out.push_back(ok ? v : 0.0f);
      }
      return false;
    }
    uint64_t n = 0;
    if (!readUint(info, n)) return false;
    if (n > kMaxLaserBeams || n > static_cast<uint64_t>(end - p)) return false;
    out.resize(static_cast<size_t>(n));
    for (size_t i = 0; i < static_cast<size_t>(n); ++i) {
      float v = 0.0f;
      bool ok = false;
      if (!readLenientFloat(v, ok)) return false;
      out[i] = ok ? v : 0.0f;
    }
    return true;
  }

  bool readMapHeader(uint64_t& count) {
    if (eof()) return false;
    uint8_t b = *p++;
    if ((b >> 5) != 5) return false;
    if (!readUint(b & 31, count)) return false;
    return count <= static_cast<uint64_t>(end - p) / 2;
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
    if (!readUint(b & 31, count)) return false;
    return count <= static_cast<uint64_t>(end - p);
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
  return std::isfinite(stampSec);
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
      if (!r.readNumber(v) || !safeToUint32(v, img.width)) return false;
    } else if (k == "height") {
      double v = 0;
      if (!r.readNumber(v) || !safeToUint32(v, img.height)) return false;
    } else if (k == "step") {
      double v = 0;
      if (!r.readNumber(v) || !safeToUint32(v, img.step)) return false;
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

bool parseVec3Cbor(CborReader& r, Vec3f& v, bool* outHasZ = nullptr) {
  uint64_t c = 0;
  if (!r.readMapHeader(c)) return false;
  bool hasZ = false;
  for (uint64_t i = 0; i < c; ++i) {
    std::string k;
    if (!r.readString(k)) return false;
    double val = 0;
    float fv = 0;
    if (k == "x") { if (!r.readNumber(val) || !safeToFloat(val, fv)) return false; v.x = fv; }
    else if (k == "y") { if (!r.readNumber(val) || !safeToFloat(val, fv)) return false; v.y = fv; }
    else if (k == "z") { if (!r.readNumber(val) || !safeToFloat(val, fv)) return false; v.z = fv; hasZ = true; }
    else { if (!r.skipItem()) return false; }
  }
  if (outHasZ) *outHasZ = hasZ;
  return v.isFinite();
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
  return q.isFinite();
}

bool parsePoseCbor(CborReader& r, SE3& pose) {
  uint64_t c = 0;
  if (!r.readMapHeader(c)) return false;
  Quatf q{0, 0, 0, 1};
  for (uint64_t i = 0; i < c; ++i) {
    std::string k;
    if (!r.readString(k)) return false;
    if (k == "position") { if (!parseVec3Cbor(r, pose.t)) return false; }
    else if (k == "orientation") { if (!parseQuatCbor(r, q)) return false; }
    else { if (!r.skipItem()) return false; }
  }
  pose.R = q.toMat3();
  return pose.isFinite();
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
    if (k == "header") {
      if (!parseHeaderStampCbor(r, imu.stampSec)) return false;
    } else if (k == "orientation") {
      if (!parseQuatCbor(r, imu.orientation)) return false;
    } else if (k == "angular_velocity") {
      Vec3f g;
      bool hasZ = false;
      if (!parseVec3Cbor(r, g, &hasZ)) return false;
      if (hasZ) {
        imu.gyroX = g.x;
        imu.gyroY = g.y;
        imu.gyroZ = g.z;
        imu.hasGyro = true;
      }
    } else {
      if (!r.skipItem()) return false;
    }
  }
  return true;
}

bool parseLaserScanCbor(CborReader& r, RosLaserScan& scan) {
  uint64_t c = 0;
  if (!r.readMapHeader(c)) return false;
  bool hasAngleMin = false;
  bool hasAngleInc = false;
  for (uint64_t i = 0; i < c; ++i) {
    std::string k;
    if (!r.readString(k)) return false;
    double v = 0.0;
    float fv = 0.0f;
    if (k == "header") {
      if (!parseHeaderStampCbor(r, scan.stampSec)) return false;
    } else if (k == "angle_min") {
      if (!r.readNumber(v) || !safeToFloat(v, fv)) return false;
      scan.angleMin = fv;
      hasAngleMin = true;
    } else if (k == "angle_increment") {
      if (!r.readNumber(v) || !safeToFloat(v, fv)) return false;
      scan.angleIncrement = fv;
      hasAngleInc = true;
    } else if (k == "range_min") {
      if (!r.readNumber(v) || !safeToFloat(v, fv)) return false;
      scan.rangeMin = fv;
    } else if (k == "range_max") {
      if (!r.readNumber(v) || !safeToFloat(v, fv)) return false;
      scan.rangeMax = fv;
    } else if (k == "ranges") {
      if (!r.readFloatArray(scan.ranges)) return false;
    } else {
      if (!r.skipItem()) return false;
    }
  }
  return hasAngleMin && hasAngleInc && !scan.ranges.empty() &&
         std::isfinite(scan.angleMin) && std::isfinite(scan.angleIncrement) &&
         std::abs(scan.angleIncrement) > 1e-6f;
}

bool parseCameraInfoCbor(CborReader& r, RosCameraInfo& info) {
  uint64_t c = 0;
  if (!r.readMapHeader(c)) return false;
  for (uint64_t i = 0; i < c; ++i) {
    std::string k;
    if (!r.readString(k)) return false;
    if (k == "width") {
      double v = 0;
      if (!r.readNumber(v) || !safeToUint32(v, info.width)) return false;
    } else if (k == "height") {
      double v = 0;
      if (!r.readNumber(v) || !safeToUint32(v, info.height)) return false;
    } else if (k == "k" || k == "K") {
      if (!r.eof() && ((*r.p) >> 5) == 6) {
        uint64_t tag = 0;
        std::vector<uint8_t> raw;
        if (!r.readBytes(raw, &tag)) return false;
        if (tag == 82 && raw.size() >= 72) {
          // RFC 8746 tag 82: IEEE 754 binary64 little-endian array
          double kv[9];
          std::memcpy(kv, raw.data(), 72);
          info.fx = static_cast<float>(kv[0]);
          info.cx = static_cast<float>(kv[2]);
          info.fy = static_cast<float>(kv[4]);
          info.cy = static_cast<float>(kv[5]);
        } else if (tag == 81 && raw.size() >= 72) {
          // RFC 8746 tag 81: IEEE 754 binary64 big-endian array
          double kv[9];
          for (int idx = 0; idx < 9; ++idx) {
            uint64_t bits = 0;
            for (int b = 0; b < 8; ++b) bits = (bits << 8) | raw[idx * 8 + b];
            std::memcpy(&kv[idx], &bits, 8);
          }
          info.fx = static_cast<float>(kv[0]);
          info.cx = static_cast<float>(kv[2]);
          info.fy = static_cast<float>(kv[4]);
          info.cy = static_cast<float>(kv[5]);
        } else {
          return false;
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
  return std::isfinite(info.fx) && std::isfinite(info.fy) &&
         std::isfinite(info.cx) && std::isfinite(info.cy) &&
         info.fx > 0.0f && info.fy > 0.0f;
}

ParsedTopicKind classifyTopic(const std::string& topic, const TopicNames& t) {
  if (!t.rgb.empty() && topic == t.rgb) return ParsedTopicKind::RgbImage;
  if (!t.depth.empty() && topic == t.depth) return ParsedTopicKind::DepthImage;
  if ((!t.rgbInfo.empty() && topic == t.rgbInfo) || (!t.depthInfo.empty() && topic == t.depthInfo)) {
    return ParsedTopicKind::CameraInfo;
  }
  if (!t.odom.empty() && topic == t.odom) return ParsedTopicKind::Odometry;
  if (!t.imu.empty() && topic == t.imu) return ParsedTopicKind::Imu;
  if (!t.scan.empty() && topic == t.scan) return ParsedTopicKind::LaserScan;
  return ParsedTopicKind::None;
}

bool isWs(char c) {
  return c == ' ' || c == '\t' || c == '\n' || c == '\r';
}

bool findJsonNumber(const std::string& s, const std::string& key, size_t startPos, size_t endPos, double& out) {
  if (endPos > s.size() || startPos >= endPos) return false;
  std::string pat = "\"" + key + "\"";
  size_t pos = s.find(pat, startPos);
  if (pos == std::string::npos || pos + pat.size() >= endPos) return false;
  pos += pat.size();
  while (pos < endPos && isWs(s[pos])) ++pos;
  if (pos >= endPos || s[pos] != ':') return false;
  ++pos;
  while (pos < endPos && isWs(s[pos])) ++pos;
  if (pos >= endPos) return false;
  size_t numEnd = pos;
  while (numEnd < endPos && !isWs(s[numEnd]) && s[numEnd] != ',' && s[numEnd] != '}' && s[numEnd] != ']') {
    ++numEnd;
  }
  if (numEnd == pos) return false;
  std::string token = s.substr(pos, numEnd - pos);
  char* endPtr = nullptr;
  double val = std::strtod(token.c_str(), &endPtr);
  if (endPtr != token.c_str() + token.size() || !std::isfinite(val)) return false;
  out = val;
  return true;
}

bool findJsonString(const std::string& s, const std::string& key, size_t startPos, std::string& out) {
  std::string pat = "\"" + key + "\"";
  size_t pos = s.find(pat, startPos);
  if (pos == std::string::npos) return false;
  pos += pat.size();
  while (pos < s.size() && isWs(s[pos])) ++pos;
  if (pos >= s.size() || s[pos] != ':') return false;
  ++pos;
  while (pos < s.size() && isWs(s[pos])) ++pos;
  if (pos >= s.size() || s[pos] != '"') return false;
  size_t q1 = pos;
  size_t q2 = s.find('"', q1 + 1);
  if (q2 == std::string::npos) return false;
  out = s.substr(q1 + 1, q2 - q1 - 1);
  return true;
}

bool findJsonBlock(const std::string& s, const std::string& key, size_t startPos, size_t& bStart, size_t& bEnd) {
  std::string pat = "\"" + key + "\"";
  size_t pos = s.find(pat, startPos);
  if (pos == std::string::npos) return false;
  pos += pat.size();
  while (pos < s.size() && isWs(s[pos])) ++pos;
  if (pos >= s.size() || s[pos] != ':') return false;
  ++pos;
  while (pos < s.size() && isWs(s[pos])) ++pos;
  if (pos >= s.size() || s[pos] != '{') return false;

  int depth = 0;
  bool inString = false;
  bool escaped = false;
  for (size_t i = pos; i < s.size(); ++i) {
    char c = s[i];
    if (inString) {
      if (escaped) escaped = false;
      else if (c == '\\') escaped = true;
      else if (c == '"') inString = false;
      continue;
    }
    if (c == '"') inString = true;
    else if (c == '{') ++depth;
    else if (c == '}') {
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
  out = ParsedMessage{};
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
    case ParsedTopicKind::LaserScan:
      return parseLaserScanCbor(mr, out.scan);
    default:
      return false;
  }
}

bool parseRosbridgeJson(const std::string& json, const TopicNames& topics, ParsedMessage& out) {
  out = ParsedMessage{};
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
    return out.odom.pose.isFinite();
  }

  if (kind == ParsedTopicKind::Imu) {
    parseStamp(out.imu.stampSec);
    size_t os = 0, oe = 0;
    if (findJsonBlock(json, "orientation", ms, os, oe) && oe <= me) {
      double qx = 0, qy = 0, qz = 0, qw = 0;
      findJsonNumber(json, "x", os, oe, qx);
      findJsonNumber(json, "y", os, oe, qy);
      findJsonNumber(json, "z", os, oe, qz);
      findJsonNumber(json, "w", os, oe, qw);
      out.imu.orientation = {static_cast<float>(qx), static_cast<float>(qy),
                             static_cast<float>(qz), static_cast<float>(qw)};
    }
    size_t gs = 0, ge = 0;
    if (findJsonBlock(json, "angular_velocity", ms, gs, ge) && ge <= me) {
      double gx = 0, gy = 0, gz = 0;
      findJsonNumber(json, "x", gs, ge, gx);
      findJsonNumber(json, "y", gs, ge, gy);
      bool okZ = findJsonNumber(json, "z", gs, ge, gz);
      float fgx = 0, fgy = 0, fgz = 0;
      if (okZ && safeToFloat(gx, fgx) && safeToFloat(gy, fgy) && safeToFloat(gz, fgz)) {
        out.imu.gyroX = fgx;
        out.imu.gyroY = fgy;
        out.imu.gyroZ = fgz;
        out.imu.hasGyro = true;
      }
    }
    return out.imu.orientation.isFinite();
  }

  if (kind == ParsedTopicKind::LaserScan) {
    parseStamp(out.scan.stampSec);
    double aMin = 0, aInc = 0, rMin = 0, rMax = 0;
    if (!findJsonNumber(json, "angle_min", ms, me, aMin) || !safeToFloat(aMin, out.scan.angleMin)) return false;
    if (!findJsonNumber(json, "angle_increment", ms, me, aInc) || !safeToFloat(aInc, out.scan.angleIncrement) ||
        std::abs(out.scan.angleIncrement) < 1e-6f) {
      return false;
    }
    if (findJsonNumber(json, "range_min", ms, me, rMin)) {
      if (!safeToFloat(rMin, out.scan.rangeMin)) return false;
    }
    if (findJsonNumber(json, "range_max", ms, me, rMax)) {
      if (!safeToFloat(rMax, out.scan.rangeMax)) return false;
    }

    size_t rp = json.find("\"ranges\"", ms);
    if (rp == std::string::npos || rp >= me) return false;
    size_t pos = rp + 8;
    while (pos < me && isWs(json[pos])) ++pos;
    if (pos >= me || json[pos] != ':') return false;
    ++pos;
    while (pos < me && isWs(json[pos])) ++pos;
    if (pos >= me || json[pos] != '[') return false;
    size_t lb = pos;
    size_t rb = json.find(']', lb);
    if (rb == std::string::npos || rb > me) return false;

    out.scan.ranges.clear();
    const char* cur = json.c_str() + lb + 1;
    const char* lim = json.c_str() + rb;
    while (cur < lim && out.scan.ranges.size() < kMaxLaserBeams) {
      while (cur < lim && (isWs(*cur) || *cur == ',')) ++cur;
      if (cur >= lim) break;
      const char* tokEnd = cur;
      while (tokEnd < lim && !isWs(*tokEnd) && *tokEnd != ',') ++tokEnd;
      if (tokEnd == cur) break;
      char* next = nullptr;
      double val = std::strtod(cur, &next);
      float fval = 0.0f;
      if (next == tokEnd && safeToFloat(val, fval)) {
        out.scan.ranges.push_back(fval);
      } else {
        // null, NaN, Infinity, or out-of-float-range -> 0.0f invalid sentinel
        out.scan.ranges.push_back(0.0f);
      }
      cur = tokEnd;
    }
    return !out.scan.ranges.empty();
  }

  if (kind == ParsedTopicKind::CameraInfo) {
    double w = 0, h = 0;
    if (findJsonNumber(json, "width", ms, me, w) && !safeToUint32(w, out.cameraInfo.width)) return false;
    if (findJsonNumber(json, "height", ms, me, h) && !safeToUint32(h, out.cameraInfo.height)) return false;
    size_t kp = json.find("\"k\"", ms);
    if (kp == std::string::npos || kp >= me) kp = json.find("\"K\"", ms);
    if (kp == std::string::npos || kp >= me) return false;
    size_t lb = json.find('[', kp);
    size_t rb = (lb == std::string::npos) ? std::string::npos : json.find(']', lb);
    if (lb == std::string::npos || rb == std::string::npos || rb > me) return false;
    double kv[9] = {0};
    const char* cur = json.c_str() + lb + 1;
    const char* lim = json.c_str() + rb;
    for (int i = 0; i < 9 && cur < lim; ++i) {
      while (cur < lim && (isWs(*cur) || *cur == ',')) ++cur;
      if (cur >= lim) break;
      char* next = nullptr;
      kv[i] = std::strtod(cur, &next);
      if (next == cur || !std::isfinite(kv[i])) break;
      cur = next;
    }
    out.cameraInfo.fx = static_cast<float>(kv[0]);
    out.cameraInfo.cx = static_cast<float>(kv[2]);
    out.cameraInfo.fy = static_cast<float>(kv[4]);
    out.cameraInfo.cy = static_cast<float>(kv[5]);
    return std::isfinite(out.cameraInfo.fx) && std::isfinite(out.cameraInfo.fy) &&
           std::isfinite(out.cameraInfo.cx) && std::isfinite(out.cameraInfo.cy) &&
           out.cameraInfo.fx > 0.0f && out.cameraInfo.fy > 0.0f;
  }

  return false;
}

}  // namespace vslam
