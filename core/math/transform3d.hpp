/**
 * @file transform3d.hpp
 * @brief Rigid-body transformation in SE(3) (3D translation + unit quaternion rotation).
 *
 * Frame Convention (ROS 2 TF2 / Modern Robotics):
 *   A Transform3D T_A_B represents the pose of child frame B expressed in
 *   parent frame A, and maps coordinates from frame B into frame A:
 *     - Point transform: p_A = T_A_B * p_B = R(q_A_B) * p_B + t_A_B
 *     - Composition:     T_A_C = T_A_B * T_B_C
 *     - Inverse:         T_B_A = T_A_B.inverse()
 */

#ifndef APEX_CORE_MATH_TRANSFORM3D_HPP_
#define APEX_CORE_MATH_TRANSFORM3D_HPP_

#include "core/math/quaternion.hpp"
#include "core/math/transform2d.hpp"
#include "core/math/vec3d.hpp"

namespace apex::math {

/**
 * @brief Rigid-body transformation in SE(3).
 *
 * Mirrors ROS 2 `geometry_msgs/msg/Transform` by storing a 3D translation vector
 * and a unit quaternion orientation.
 */
class Transform3D {
 public:
  /// @brief Constructs the identity 3D transform (zero translation, identity rotation).
  Transform3D() noexcept = default;

  /// @brief Constructs an SE(3) transform from translation [m] and unit quaternion rotation.
  Transform3D(const Vec3D& translation, const Quaternion& rotation) noexcept;

  /// @brief Returns the identity 3D transform.
  [[nodiscard]] static Transform3D identity() noexcept { return Transform3D{}; }

  /// @brief Constructs an SE(3) transform matching URDF `<origin xyz="..." rpy="..."/>`.
  [[nodiscard]] static Transform3D from_translation_rpy(const Vec3D& translation,
                                                        const EulerRpy& rpy) noexcept;

  /**
   * @brief Lifts a planar SE(2) mobile-base transform into 3D space at height `z` [m].
   *
   * Sets roll = 0, pitch = 0, yaw = t2d.theta(). Bridges 2D navigation and 3D manipulation.
   */
  [[nodiscard]] static Transform3D from_transform2d(const Transform2D& t2d,
                                                    double z = 0.0) noexcept;

  /**
   * @brief Computes the relative transform T_from_to such that `from * T_from_to == to`.
   */
  [[nodiscard]] static Transform3D between(const Transform3D& from,
                                           const Transform3D& to) noexcept {
    return from.inverse() * to;
  }

  [[nodiscard]] const Vec3D& translation() const noexcept { return translation_; }
  [[nodiscard]] const Quaternion& rotation() const noexcept { return rotation_; }

  /// @brief Transforms a 3D point from the child frame into the parent frame.
  [[nodiscard]] Vec3D apply(const Vec3D& point) const noexcept;

  /// @brief Chains two 3D transforms: T_A_C = T_A_B.compose(T_B_C).
  [[nodiscard]] Transform3D compose(const Transform3D& other) const noexcept;

  /// @brief Returns the inverse transform T_B_A = (T_A_B)^(-1).
  [[nodiscard]] Transform3D inverse() const noexcept;

  /// @brief Shorthand for apply(point).
  [[nodiscard]] Vec3D operator*(const Vec3D& point) const noexcept { return apply(point); }

  /// @brief Shorthand for compose(other).
  [[nodiscard]] Transform3D operator*(const Transform3D& other) const noexcept {
    return compose(other);
  }

  /// @brief Checks approximate equality of translation and double-cover-aware rotation.
  [[nodiscard]] bool is_approx(const Transform3D& other, double eps = 1e-9) const noexcept;

 private:
  Vec3D translation_{};
  Quaternion rotation_{};
};

}  // namespace apex::math

#endif  // APEX_CORE_MATH_TRANSFORM3D_HPP_
