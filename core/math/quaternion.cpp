#include "core/math/quaternion.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace apex::math {

namespace {
constexpr double kNormEps = 1e-12;
}  // namespace

Quaternion::Quaternion(double w, double x, double y, double z) noexcept {
  const double norm = std::sqrt(w * w + x * x + y * y + z * z);
  if (norm <= kNormEps) {
    w_ = 1.0;
    x_ = 0.0;
    y_ = 0.0;
    z_ = 0.0;
    return;
  }

  const double inv_norm = 1.0 / norm;
  w_ = w * inv_norm;
  x_ = x * inv_norm;
  y_ = y * inv_norm;
  z_ = z * inv_norm;
}

Quaternion Quaternion::from_axis_angle(const Vec3D& axis, double angle_rad) noexcept {
  if (axis.norm() <= kNormEps) {
    return Quaternion::identity();
  }

  const Vec3D u = axis.normalized(kNormEps);
  const double half = 0.5 * angle_rad;
  const double c = std::cos(half);
  const double s = std::sin(half);
  return Quaternion(c, u.x * s, u.y * s, u.z * s);
}

Quaternion Quaternion::from_rpy(double roll, double pitch, double yaw) noexcept {
  // ROS 2 extrinsic XYZ / intrinsic ZYX: q = q_z(yaw) * q_y(pitch) * q_x(roll).
  const double cr = std::cos(roll * 0.5);
  const double sr = std::sin(roll * 0.5);
  const double cp = std::cos(pitch * 0.5);
  const double sp = std::sin(pitch * 0.5);
  const double cy = std::cos(yaw * 0.5);
  const double sy = std::sin(yaw * 0.5);

  return Quaternion(cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
                    cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy);
}

EulerRpy Quaternion::to_rpy() const noexcept {
  // Inverse ZYX Euler extraction; handle gimbal-lock singularities at pitch = +/-90 deg
  // where atan2(0, 0) loses the coupled roll/yaw angle.
  const double sinp = 2.0 * (w_ * y_ - z_ * x_);
  constexpr double kGimbalLockThreshold = 1.0 - 1e-9;
  if (std::abs(sinp) >= kGimbalLockThreshold) {
    const double pitch = std::copysign(std::numbers::pi / 2.0, sinp);
    // At pitch = +pi/2, roll - yaw = 2*atan2(x, w); at pitch = -pi/2, roll + yaw = 2*atan2(x, w).
    // Fixing yaw = 0 resolves the coupled rotation cleanly into roll.
    const double roll = 2.0 * std::atan2(x_, w_);
    return EulerRpy{roll, pitch, 0.0};
  }

  const double roll = std::atan2(2.0 * (w_ * x_ + y_ * z_), 1.0 - 2.0 * (x_ * x_ + y_ * y_));
  const double pitch = std::asin(std::clamp(sinp, -1.0, 1.0));
  const double yaw = std::atan2(2.0 * (w_ * z_ + x_ * y_), 1.0 - 2.0 * (y_ * y_ + z_ * z_));
  return EulerRpy{roll, pitch, yaw};
}

Quaternion Quaternion::conjugate() const noexcept { return Quaternion(w_, -x_, -y_, -z_); }

Quaternion Quaternion::inverse() const noexcept { return conjugate(); }

Quaternion Quaternion::compose(const Quaternion& other) const noexcept {
  // Hamilton product: q1 * q2.
  const double w = w_ * other.w_ - x_ * other.x_ - y_ * other.y_ - z_ * other.z_;
  const double x = w_ * other.x_ + x_ * other.w_ + y_ * other.z_ - z_ * other.y_;
  const double y = w_ * other.y_ - x_ * other.z_ + y_ * other.w_ + z_ * other.x_;
  const double z = w_ * other.z_ + x_ * other.y_ - y_ * other.x_ + z_ * other.w_;
  return Quaternion(w, x, y, z);
}

Vec3D Quaternion::rotate(const Vec3D& v) const noexcept {
  // Fast Rodrigues cross-product form of q * (0, v) * q*.
  const Vec3D qv{x_, y_, z_};
  const Vec3D t = 2.0 * qv.cross(v);
  return v + (w_ * t) + qv.cross(t);
}

bool Quaternion::is_approx(const Quaternion& other, double eps) const noexcept {
  // Account for double cover: q and -q represent the exact same 3D orientation.
  const double dot = w_ * other.w_ + x_ * other.x_ + y_ * other.y_ + z_ * other.z_;
  const double sign = (dot < 0.0) ? -1.0 : 1.0;
  return std::abs(w_ - sign * other.w_) <= eps && std::abs(x_ - sign * other.x_) <= eps &&
         std::abs(y_ - sign * other.y_) <= eps && std::abs(z_ - sign * other.z_) <= eps;
}

}  // namespace apex::math
