/**
 * @file transform2d.hpp
 * @brief Rigid-body transformation in SE(2) (2D rotation and translation).
 *
 * Frame Convention (ROS 2 TF2 / Modern Robotics):
 *   A Transform2D T_A_B represents the pose of child frame B expressed in
 *   parent frame A, and maps coordinates from frame B into frame A:
 *     - Point transform: p_A = T_A_B * p_B = R(theta) * p_B + t
 *     - Composition:     T_A_C = T_A_B * T_B_C
 *     - Inverse:         T_B_A = T_A_B.inverse()
 */

#ifndef APEX_CORE_MATH_TRANSFORM2D_HPP_
#define APEX_CORE_MATH_TRANSFORM2D_HPP_

#include "core/math/pose2d.hpp"

namespace apex::math {

/**
 * @brief Rigid-body transformation in SE(2) with cached trigonometric terms.
 *
 * Maintains the class invariant that `theta_` is always normalized to (-pi, +pi]
 * and `cos_theta_` / `sin_theta_` match `theta_`, making repeated point
 * transforms (such as 2D LiDAR scans) completely trig-free.
 */
class Transform2D {
 public:
  /// @brief Constructs the identity transform (zero translation, zero rotation).
  Transform2D() noexcept = default;

  /**
   * @brief Constructs a rigid transform from translation (x, y) [m] and yaw theta [rad].
   *
   * Normalizes `theta` into (-pi, +pi] and caches cos(theta) and sin(theta).
   */
  Transform2D(double x, double y, double theta) noexcept;

  /// @brief Returns the identity transform.
  [[nodiscard]] static Transform2D identity() noexcept { return Transform2D{}; }

  /// @brief Converts a passive Pose2D into an active Transform2D operator.
  [[nodiscard]] static Transform2D from_pose(const Pose2D& pose) noexcept {
    return Transform2D(pose.x, pose.y, pose.theta);
  }

  /**
   * @brief Computes the relative transform T_from_to such that `from * T_from_to == to`.
   *
   * Useful for odometry deltas and expressing a goal pose in the robot's local frame.
   */
  [[nodiscard]] static Transform2D between(const Transform2D& from,
                                           const Transform2D& to) noexcept {
    return from.inverse() * to;
  }

  [[nodiscard]] double x() const noexcept { return x_; }
  [[nodiscard]] double y() const noexcept { return y_; }
  [[nodiscard]] double theta() const noexcept { return theta_; }
  [[nodiscard]] double cos_theta() const noexcept { return cos_theta_; }
  [[nodiscard]] double sin_theta() const noexcept { return sin_theta_; }
  [[nodiscard]] Point2D translation() const noexcept { return Point2D{x_, y_}; }

  /// @brief Converts this transform back to a Pose2D with normalized heading.
  [[nodiscard]] Pose2D to_pose() const noexcept { return Pose2D{x_, y_, theta_}; }

  /// @brief Transforms a 2D point from the child frame into the parent frame.
  [[nodiscard]] Point2D apply(const Point2D& point) const noexcept;

  /// @brief Chains two transforms: T_A_C = T_A_B.compose(T_B_C).
  [[nodiscard]] Transform2D compose(const Transform2D& other) const noexcept;

  /// @brief Returns the inverse transform T_B_A = (T_A_B)^(-1).
  [[nodiscard]] Transform2D inverse() const noexcept;

  /// @brief Shorthand for apply(point).
  [[nodiscard]] Point2D operator*(const Point2D& point) const noexcept { return apply(point); }

  /// @brief Shorthand for compose(other).
  [[nodiscard]] Transform2D operator*(const Transform2D& other) const noexcept {
    return compose(other);
  }

  /// @brief Checks approximate equality of translation and wrapped heading.
  [[nodiscard]] bool is_approx(const Transform2D& other, double eps = 1e-9) const noexcept;

 private:
  double x_{0.0};
  double y_{0.0};
  double theta_{0.0};
  double cos_theta_{1.0};
  double sin_theta_{0.0};
};

}  // namespace apex::math

#endif  // APEX_CORE_MATH_TRANSFORM2D_HPP_
