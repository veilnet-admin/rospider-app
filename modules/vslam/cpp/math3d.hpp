#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <vector>

namespace vslam {

struct Vec3f {
  float x = 0.0f;
  float y = 0.0f;
  float z = 0.0f;

  Vec3f() = default;
  Vec3f(float x_, float y_, float z_) : x(x_), y(y_), z(z_) {}

  Vec3f operator+(const Vec3f& o) const { return {x + o.x, y + o.y, z + o.z}; }
  Vec3f operator-(const Vec3f& o) const { return {x - o.x, y - o.y, z - o.z}; }
  Vec3f operator*(float s) const { return {x * s, y * s, z * s}; }
  Vec3f operator/(float s) const { return {x / s, y / s, z / s}; }
  Vec3f& operator+=(const Vec3f& o) { x += o.x; y += o.y; z += o.z; return *this; }

  float dot(const Vec3f& o) const { return x * o.x + y * o.y + z * o.z; }
  Vec3f cross(const Vec3f& o) const {
    return {y * o.z - z * o.y, z * o.x - x * o.z, x * o.y - y * o.x};
  }
  float normSq() const { return x * x + y * y + z * z; }
  float norm() const { return std::sqrt(normSq()); }
  Vec3f normalized() const {
    float n = norm();
    return n > 1e-8f ? (*this) / n : Vec3f{0.0f, 0.0f, 0.0f};
  }
};

// Row-major 3x3 matrix
struct Mat3f {
  float m[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};

  static Mat3f identity() { return Mat3f{}; }

  float& operator()(int r, int c) { return m[r * 3 + c]; }
  float operator()(int r, int c) const { return m[r * 3 + c]; }

  Vec3f operator*(const Vec3f& v) const {
    return {
        m[0] * v.x + m[1] * v.y + m[2] * v.z,
        m[3] * v.x + m[4] * v.y + m[5] * v.z,
        m[6] * v.x + m[7] * v.y + m[8] * v.z,
    };
  }

  Mat3f operator*(const Mat3f& b) const {
    Mat3f out;
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 3; ++c) {
        out(r, c) = (*this)(r, 0) * b(0, c) + (*this)(r, 1) * b(1, c) + (*this)(r, 2) * b(2, c);
      }
    }
    return out;
  }

  Mat3f transpose() const {
    Mat3f out;
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 3; ++c) {
        out(r, c) = (*this)(c, r);
      }
    }
    return out;
  }

  float determinant() const {
    return m[0] * (m[4] * m[8] - m[5] * m[7]) -
           m[1] * (m[3] * m[8] - m[5] * m[6]) +
           m[2] * (m[3] * m[7] - m[4] * m[6]);
  }

  // Re-orthonormalize rotation matrix via Gram-Schmidt
  Mat3f orthonormalized() const {
    Vec3f c0{m[0], m[3], m[6]};
    Vec3f c1{m[1], m[4], m[7]};
    c0 = c0.normalized();
    c1 = (c1 - c0 * c0.dot(c1)).normalized();
    Vec3f c2 = c0.cross(c1);
    Mat3f out;
    out(0, 0) = c0.x; out(1, 0) = c0.y; out(2, 0) = c0.z;
    out(0, 1) = c1.x; out(1, 1) = c1.y; out(2, 1) = c1.z;
    out(0, 2) = c2.x; out(1, 2) = c2.y; out(2, 2) = c2.z;
    return out;
  }
};

struct Quatf {
  float x = 0.0f;
  float y = 0.0f;
  float z = 0.0f;
  float w = 1.0f;

  Quatf normalized() const {
    float n = std::sqrt(x * x + y * y + z * z + w * w);
    if (n < 1e-8f) return {0, 0, 0, 1};
    return {x / n, y / n, z / n, w / n};
  }

  Mat3f toMat3() const {
    Quatf q = normalized();
    float xx = q.x * q.x, yy = q.y * q.y, zz = q.z * q.z;
    float xy = q.x * q.y, xz = q.x * q.z, yz = q.y * q.z;
    float wx = q.w * q.x, wy = q.w * q.y, wz = q.w * q.z;
    Mat3f R;
    R(0, 0) = 1.0f - 2.0f * (yy + zz);
    R(0, 1) = 2.0f * (xy - wz);
    R(0, 2) = 2.0f * (xz + wy);
    R(1, 0) = 2.0f * (xy + wz);
    R(1, 1) = 1.0f - 2.0f * (xx + zz);
    R(1, 2) = 2.0f * (yz - wx);
    R(2, 0) = 2.0f * (xz - wy);
    R(2, 1) = 2.0f * (yz + wx);
    R(2, 2) = 1.0f - 2.0f * (xx + yy);
    return R;
  }

  static Quatf fromMat3(const Mat3f& R) {
    float tr = R(0, 0) + R(1, 1) + R(2, 2);
    Quatf q;
    if (tr > 0.0f) {
      float s = std::sqrt(tr + 1.0f) * 2.0f;
      q.w = 0.25f * s;
      q.x = (R(2, 1) - R(1, 2)) / s;
      q.y = (R(0, 2) - R(2, 0)) / s;
      q.z = (R(1, 0) - R(0, 1)) / s;
    } else if (R(0, 0) > R(1, 1) && R(0, 0) > R(2, 2)) {
      float s = std::sqrt(1.0f + R(0, 0) - R(1, 1) - R(2, 2)) * 2.0f;
      q.w = (R(2, 1) - R(1, 2)) / s;
      q.x = 0.25f * s;
      q.y = (R(0, 1) + R(1, 0)) / s;
      q.z = (R(0, 2) + R(2, 0)) / s;
    } else if (R(1, 1) > R(2, 2)) {
      float s = std::sqrt(1.0f + R(1, 1) - R(0, 0) - R(2, 2)) * 2.0f;
      q.w = (R(0, 2) - R(2, 0)) / s;
      q.x = (R(0, 1) + R(1, 0)) / s;
      q.y = 0.25f * s;
      q.z = (R(1, 2) + R(2, 1)) / s;
    } else {
      float s = std::sqrt(1.0f + R(2, 2) - R(0, 0) - R(1, 1)) * 2.0f;
      q.w = (R(1, 0) - R(0, 1)) / s;
      q.x = (R(0, 2) + R(2, 0)) / s;
      q.y = (R(1, 2) + R(2, 1)) / s;
      q.z = 0.25f * s;
    }
    return q.normalized();
  }
};

inline Mat3f expSO3(const Vec3f& w) {
  float theta = w.norm();
  Mat3f I = Mat3f::identity();
  if (theta < 1e-6f) {
    Mat3f out = I;
    out(0, 1) = -w.z; out(0, 2) =  w.y;
    out(1, 0) =  w.z; out(1, 2) = -w.x;
    out(2, 0) = -w.y; out(2, 1) =  w.x;
    return out.orthonormalized();
  }
  Vec3f a = w / theta;
  float s = std::sin(theta);
  float c = std::cos(theta);
  float omc = 1.0f - c;
  Mat3f R;
  R(0, 0) = c + a.x * a.x * omc;
  R(0, 1) = a.x * a.y * omc - a.z * s;
  R(0, 2) = a.x * a.z * omc + a.y * s;
  R(1, 0) = a.y * a.x * omc + a.z * s;
  R(1, 1) = c + a.y * a.y * omc;
  R(1, 2) = a.y * a.z * omc - a.x * s;
  R(2, 0) = a.z * a.x * omc - a.y * s;
  R(2, 1) = a.z * a.y * omc + a.x * s;
  R(2, 2) = c + a.z * a.z * omc;
  return R;
}

inline Vec3f logSO3(const Mat3f& R) {
  float tr = std::clamp((R(0, 0) + R(1, 1) + R(2, 2) - 1.0f) * 0.5f, -1.0f, 1.0f);
  float theta = std::acos(tr);
  if (theta < 1e-5f) {
    return {
        0.5f * (R(2, 1) - R(1, 2)),
        0.5f * (R(0, 2) - R(2, 0)),
        0.5f * (R(1, 0) - R(0, 1)),
    };
  }
  float denom = 2.0f * std::sin(theta);
  if (std::abs(denom) < 1e-6f) {
    // Near pi: extract axis from diagonal
    float ax = std::sqrt(std::max(0.0f, (R(0, 0) + 1.0f) * 0.5f));
    float ay = std::sqrt(std::max(0.0f, (R(1, 1) + 1.0f) * 0.5f));
    float az = std::sqrt(std::max(0.0f, (R(2, 2) + 1.0f) * 0.5f));
    if (R(2, 1) - R(1, 2) < 0) ax = -ax;
    if (R(0, 2) - R(2, 0) < 0) ay = -ay;
    if (R(1, 0) - R(0, 1) < 0) az = -az;
    return Vec3f{ax, ay, az}.normalized() * theta;
  }
  float k = theta / denom;
  return {k * (R(2, 1) - R(1, 2)), k * (R(0, 2) - R(2, 0)), k * (R(1, 0) - R(0, 1))};
}

inline Mat3f rotationFromRPY(float roll, float pitch, float yaw) {
  float cr = std::cos(roll), sr = std::sin(roll);
  float cp = std::cos(pitch), sp = std::sin(pitch);
  float cy = std::cos(yaw), sy = std::sin(yaw);
  Mat3f R;
  R(0, 0) = cy * cp;
  R(0, 1) = cy * sp * sr - sy * cr;
  R(0, 2) = cy * sp * cr + sy * sr;
  R(1, 0) = sy * cp;
  R(1, 1) = sy * sp * sr + cy * cr;
  R(1, 2) = sy * sp * cr - cy * sr;
  R(2, 0) = -sp;
  R(2, 1) = cp * sr;
  R(2, 2) = cp * cr;
  return R;
}

inline void rpyFromRotation(const Mat3f& R, float& roll, float& pitch, float& yaw) {
  roll = std::atan2(R(2, 1), R(2, 2));
  pitch = std::asin(std::clamp(-R(2, 0), -1.0f, 1.0f));
  yaw = std::atan2(R(1, 0), R(0, 0));
}

struct SE3 {
  Mat3f R = Mat3f::identity();
  Vec3f t{0, 0, 0};

  static SE3 identity() { return SE3{}; }

  Vec3f transform(const Vec3f& p) const { return R * p + t; }

  SE3 operator*(const SE3& o) const {
    return {R * o.R, R * o.t + t};
  }

  SE3 inverse() const {
    Mat3f Rt = R.transpose();
    return {Rt, (Rt * t) * -1.0f};
  }

  // Twist tangent vector [tx, ty, tz, rx, ry, rz]
  static SE3 exp(const std::array<float, 6>& xi) {
    Vec3f v{xi[0], xi[1], xi[2]};
    Vec3f w{xi[3], xi[4], xi[5]};
    return {expSO3(w), v};
  }

  std::array<float, 6> log() const {
    Vec3f w = logSO3(R);
    return {t.x, t.y, t.z, w.x, w.y, w.z};
  }

  // ROS optical frame (+Z forward, +X right, +Y down) to camera_link (+X forward, +Y left, +Z up)
  static SE3 opticalToBaseLink(float x, float y, float z, float roll, float pitch, float yaw) {
    Mat3f R_opt_to_link;
    // link.x =  opt.z
    // link.y = -opt.x
    // link.z = -opt.y
    R_opt_to_link(0, 0) =  0.0f; R_opt_to_link(0, 1) =  0.0f; R_opt_to_link(0, 2) = 1.0f;
    R_opt_to_link(1, 0) = -1.0f; R_opt_to_link(1, 1) =  0.0f; R_opt_to_link(1, 2) = 0.0f;
    R_opt_to_link(2, 0) =  0.0f; R_opt_to_link(2, 1) = -1.0f; R_opt_to_link(2, 2) = 0.0f;
    Mat3f R_mount = rotationFromRPY(roll, pitch, yaw);
    return {R_mount * R_opt_to_link, Vec3f{x, y, z}};
  }
};

// Solve symmetric positive-definite linear system A x = b via Cholesky (double precision).
inline bool solveSPD(std::vector<double>& A, const std::vector<double>& b, std::vector<double>& x, int n) {
  std::vector<double> L(static_cast<size_t>(n) * n, 0.0);
  for (int i = 0; i < n; ++i) {
    for (int j = 0; j <= i; ++j) {
      double sum = A[static_cast<size_t>(i) * n + j];
      for (int k = 0; k < j; ++k) {
        sum -= L[static_cast<size_t>(i) * n + k] * L[static_cast<size_t>(j) * n + k];
      }
      if (i == j) {
        if (sum <= 1e-12) return false;
        L[static_cast<size_t>(i) * n + j] = std::sqrt(sum);
      } else {
        L[static_cast<size_t>(i) * n + j] = sum / L[static_cast<size_t>(j) * n + j];
      }
    }
  }
  std::vector<double> y(n, 0.0);
  for (int i = 0; i < n; ++i) {
    double sum = b[i];
    for (int k = 0; k < i; ++k) sum -= L[static_cast<size_t>(i) * n + k] * y[k];
    y[i] = sum / L[static_cast<size_t>(i) * n + i];
  }
  x.assign(n, 0.0);
  for (int i = n - 1; i >= 0; --i) {
    double sum = y[i];
    for (int k = i + 1; k < n; ++k) sum -= L[static_cast<size_t>(k) * n + i] * x[k];
    x[i] = sum / L[static_cast<size_t>(i) * n + i];
  }
  return true;
}

// Compute best-fit rigid transform T_dst_src minimizing sum || R * src[i] + t - dst[i] ||^2 (Kabsch/Umeyama).
inline bool estimateRigid3D(const std::vector<Vec3f>& src, const std::vector<Vec3f>& dst, SE3& out) {
  const size_t n = src.size();
  if (n < 3 || dst.size() != n) return false;

  Vec3f meanS{0, 0, 0}, meanD{0, 0, 0};
  for (size_t i = 0; i < n; ++i) {
    meanS += src[i];
    meanD += dst[i];
  }
  meanS = meanS / static_cast<float>(n);
  meanD = meanD / static_cast<float>(n);

  // Covariance H = sum (s - meanS) * (d - meanD)^T (3x3)
  double H[3][3] = {{0}};
  for (size_t i = 0; i < n; ++i) {
    Vec3f ps = src[i] - meanS;
    Vec3f pd = dst[i] - meanD;
    H[0][0] += ps.x * pd.x; H[0][1] += ps.x * pd.y; H[0][2] += ps.x * pd.z;
    H[1][0] += ps.y * pd.x; H[1][1] += ps.y * pd.y; H[1][2] += ps.y * pd.z;
    H[2][0] += ps.z * pd.x; H[2][1] += ps.z * pd.y; H[2][2] += ps.z * pd.z;
  }

  // Horn's quaternion method: 4x4 symmetric matrix N, largest eigenvector is optimal unit quaternion
  double Sxx = H[0][0], Sxy = H[0][1], Sxz = H[0][2];
  double Syx = H[1][0], Syy = H[1][1], Syz = H[1][2];
  double Szx = H[2][0], Szy = H[2][1], Szz = H[2][2];

  double N[4][4] = {
      {Sxx + Syy + Szz, Syz - Szy,       Szx - Sxz,       Sxy - Syx},
      {Syz - Szy,       Sxx - Syy - Szz, Sxy + Syx,       Szx + Sxz},
      {Szx - Sxz,       Sxy + Syx,      -Sxx + Syy - Szz, Syz + Szy},
      {Sxy - Syx,       Szx + Sxz,       Syz + Szy,      -Sxx - Syy + Szz},
  };

  // Jacobi eigenvalue decomposition on 4x4 symmetric matrix N (exact, tiny, no external deps)
  double V[4][4] = {
      {1, 0, 0, 0},
      {0, 1, 0, 0},
      {0, 0, 1, 0},
      {0, 0, 0, 1},
  };
  for (int iter = 0; iter < 32; ++iter) {
    int p = 0, q = 1;
    double maxOff = 0.0;
    for (int i = 0; i < 4; ++i) {
      for (int j = i + 1; j < 4; ++j) {
        if (std::abs(N[i][j]) > maxOff) {
          maxOff = std::abs(N[i][j]);
          p = i;
          q = j;
        }
      }
    }
    if (maxOff < 1e-12) break;
    double theta = 0.5 * std::atan2(2.0 * N[p][q], N[q][q] - N[p][p]);
    double c = std::cos(theta);
    double s = std::sin(theta);
    for (int i = 0; i < 4; ++i) {
      double nip = N[i][p], niq = N[i][q];
      N[i][p] = c * nip - s * niq;
      N[i][q] = s * nip + c * niq;
    }
    for (int j = 0; j < 4; ++j) {
      double npj = N[p][j], nqj = N[q][j];
      N[p][j] = c * npj - s * nqj;
      N[q][j] = s * npj + c * nqj;
    }
    N[p][q] = N[q][p] = 0.0;
    for (int i = 0; i < 4; ++i) {
      double vip = V[i][p], viq = V[i][q];
      V[i][p] = c * vip - s * viq;
      V[i][q] = s * vip + c * viq;
    }
  }

  int best = 0;
  for (int i = 1; i < 4; ++i) {
    if (N[i][i] > N[best][best]) best = i;
  }
  Quatf quat{
      static_cast<float>(V[1][best]),
      static_cast<float>(V[2][best]),
      static_cast<float>(V[3][best]),
      static_cast<float>(V[0][best]),
  };
  out.R = quat.toMat3();
  out.t = meanD - out.R * meanS;
  return true;
}

}  // namespace vslam
