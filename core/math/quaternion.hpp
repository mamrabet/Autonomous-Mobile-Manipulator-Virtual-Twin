/**
 * @file quaternion.hpp
 * @brief Unit quaternion representing a 3D rotation in SO(3).
 *
 * Uses Hamilton (w, x, y, z) ordering where w = cos(theta/2) is the scalar part
 * and (x, y, z) = u * sin(theta/2) encodes the unit rotation axis. Maintains a
 * unit-length invariant (w^2 + x^2 + y^2 + z^2 == 1) and handles double cover
 * (q and -q represent the same 3D orientation).
 */

#ifndef APEX_CORE_MATH_QUATERNION_HPP_
#define APEX_CORE_MATH_QUATERNION_HPP_

#include "core/math/vec3d.hpp"

namespace apex::math {

/**
 * @brief Gimbal-lock-free 3D orientation operator in SO(3).
 */
class Quaternion {
 public:
  /// @brief Constructs the identity rotation (1, 0, 0, 0).
  Quaternion() noexcept = default;

  /**
   * @brief Constructs a unit quaternion from (w, x, y, z), normalizing automatically.
   *
   * Falls back to identity (1, 0, 0, 0) if the input norm is near zero.
   */
  Quaternion(double w, double x, double y, double z) noexcept;

  /// @brief Returns the identity rotation (1, 0, 0, 0).
  [[nodiscard]] static Quaternion identity() noexcept { return Quaternion{}; }

  /**
   * @brief Constructs a rotation of `angle_rad` around `axis` (right-hand rule).
   *
   * Returns identity safely if `axis` has near-zero length.
   */
  [[nodiscard]] static Quaternion from_axis_angle(const Vec3D& axis, double angle_rad) noexcept;

  /**
   * @brief Constructs a unit quaternion from ROS 2 / URDF Roll-Pitch-Yaw angles [rad].
   *
   * Convention: extrinsic XYZ / intrinsic ZYX: q = q_z(yaw) * q_y(pitch) * q_x(roll).
   */
  [[nodiscard]] static Quaternion from_rpy(double roll, double pitch, double yaw) noexcept;

  /// @brief Convenience overload accepting an EulerRpy struct.
  [[nodiscard]] static Quaternion from_rpy(const EulerRpy& rpy) noexcept {
    return from_rpy(rpy.roll, rpy.pitch, rpy.yaw);
  }

  [[nodiscard]] double w() const noexcept { return w_; }
  [[nodiscard]] double x() const noexcept { return x_; }
  [[nodiscard]] double y() const noexcept { return y_; }
  [[nodiscard]] double z() const noexcept { return z_; }

  /// @brief Extracts human-readable Roll-Pitch-Yaw angles [rad] (clamped safely at gimbal lock).
  [[nodiscard]] EulerRpy to_rpy() const noexcept;

  /// @brief Returns the conjugate (w, -x, -y, -z).
  [[nodiscard]] Quaternion conjugate() const noexcept;

  /// @brief Returns the inverse rotation (equal to conjugate for unit quaternions).
  [[nodiscard]] Quaternion inverse() const noexcept;

  /// @brief Chains two 3D rotations via the Hamilton product: q_A_C = q_A_B * q_B_C.
  [[nodiscard]] Quaternion compose(const Quaternion& other) const noexcept;

  /// @brief Rotates a 3D vector from the child frame into the parent frame.
  [[nodiscard]] Vec3D rotate(const Vec3D& v) const noexcept;

  /// @brief Shorthand for compose(other).
  [[nodiscard]] Quaternion operator*(const Quaternion& other) const noexcept {
    return compose(other);
  }

  /// @brief Shorthand for rotate(v).
  [[nodiscard]] Vec3D operator*(const Vec3D& v) const noexcept { return rotate(v); }

  /**
   * @brief Checks whether two unit quaternions represent the same 3D orientation.
   *
   * Properly accounts for double cover (q and -q compare equal).
   */
  [[nodiscard]] bool is_approx(const Quaternion& other, double eps = 1e-9) const noexcept;

 private:
  double w_{1.0};
  double x_{0.0};
  double y_{0.0};
  double z_{0.0};
};

}  // namespace apex::math

#endif  // APEX_CORE_MATH_QUATERNION_HPP_
