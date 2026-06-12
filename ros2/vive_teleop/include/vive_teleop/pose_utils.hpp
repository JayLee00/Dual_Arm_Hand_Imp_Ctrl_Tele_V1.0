#pragma once

#include <algorithm>
#include <array>
#include <cmath>

namespace vive_teleop {

// Column-major 4x4 homogeneous transform utilities (Franka O_T_EE convention).
inline std::array<double, 16> identityTransform() {
  return {1, 0, 0, 0,
          0, 1, 0, 0,
          0, 0, 1, 0,
          0, 0, 0, 1};
}

inline void multiplyTransform(const std::array<double, 16>& a,
                              const std::array<double, 16>& b,
                              std::array<double, 16>& out) {
  for (int col = 0; col < 4; ++col) {
    for (int row = 0; row < 4; ++row) {
      double sum = 0.0;
      for (int k = 0; k < 4; ++k) {
        sum += a[k * 4 + row] * b[col * 4 + k];
      }
      out[col * 4 + row] = sum;
    }
  }
}

inline std::array<double, 16> deltaToTransform(double dx, double dy, double dz,
                                               double drx, double dry, double drz) {
  const double angle = std::sqrt(drx * drx + dry * dry + drz * drz);
  std::array<double, 16> t = identityTransform();
  t[12] = dx;
  t[13] = dy;
  t[14] = dz;

  if (angle < 1e-12) {
    return t;
  }

  const double ax = drx / angle;
  const double ay = dry / angle;
  const double az = drz / angle;
  const double c = std::cos(angle);
  const double s = std::sin(angle);
  const double v = 1.0 - c;

  t[0] = ax * ax * v + c;
  t[1] = ax * ay * v + az * s;
  t[2] = ax * az * v - ay * s;
  t[4] = ay * ax * v - az * s;
  t[5] = ay * ay * v + c;
  t[6] = ay * az * v + ax * s;
  t[8] = az * ax * v + ay * s;
  t[9] = az * ay * v - ax * s;
  t[10] = az * az * v + c;
  return t;
}

// 6D pose error for bodyJacobian: translation and rotation in EE/body frame.
inline std::array<double, 6> poseErrorBody(const std::array<double, 16>& current,
                                           const std::array<double, 16>& desired) {
  std::array<double, 6> err{};
  const double dpx = desired[12] - current[12];
  const double dpy = desired[13] - current[13];
  const double dpz = desired[14] - current[14];

  const double r00 = current[0];
  const double r01 = current[4];
  const double r02 = current[8];
  const double r10 = current[1];
  const double r11 = current[5];
  const double r12 = current[9];
  const double r20 = current[2];
  const double r21 = current[6];
  const double r22 = current[10];

  // R_current^T * (p_desired - p_current)
  err[0] = r00 * dpx + r10 * dpy + r20 * dpz;
  err[1] = r01 * dpx + r11 * dpy + r21 * dpz;
  err[2] = r02 * dpx + r12 * dpy + r22 * dpz;

  const double rd00 = desired[0];
  const double rd01 = desired[4];
  const double rd02 = desired[8];
  const double rd10 = desired[1];
  const double rd11 = desired[5];
  const double rd12 = desired[9];
  const double rd20 = desired[2];
  const double rd21 = desired[6];
  const double rd22 = desired[10];

  const double re00 = r00 * rd00 + r10 * rd10 + r20 * rd20;
  const double re01 = r00 * rd01 + r10 * rd11 + r20 * rd21;
  const double re02 = r00 * rd02 + r10 * rd12 + r20 * rd22;
  const double re10 = r01 * rd00 + r11 * rd10 + r21 * rd20;
  const double re11 = r01 * rd01 + r11 * rd11 + r21 * rd21;
  const double re12 = r01 * rd02 + r11 * rd12 + r21 * rd22;
  const double re20 = r02 * rd00 + r12 * rd10 + r22 * rd20;
  const double re21 = r02 * rd01 + r12 * rd11 + r22 * rd21;
  const double re22 = r02 * rd02 + r12 * rd12 + r22 * rd22;

  const double trace = re00 + re11 + re22;
  const double cos_angle = std::clamp((trace - 1.0) * 0.5, -1.0, 1.0);
  const double angle = std::acos(cos_angle);

  if (angle < 1e-8) {
    err[3] = 0.0;
    err[4] = 0.0;
    err[5] = 0.0;
    return err;
  }

  const double rx = re21 - re12;
  const double ry = re02 - re20;
  const double rz = re10 - re01;
  const double denom = 2.0 * std::sin(angle);
  err[3] = (rx / denom) * angle;
  err[4] = (ry / denom) * angle;
  err[5] = (rz / denom) * angle;
  return err;
}

inline bool deltaNear(const double a[6], const double b[6], double eps) {
  for (int i = 0; i < 6; ++i) {
    if (std::fabs(a[i] - b[i]) > eps) {
      return false;
    }
  }
  return true;
}

}  // namespace vive_teleop
