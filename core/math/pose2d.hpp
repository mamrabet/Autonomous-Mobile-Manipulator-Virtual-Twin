/**
 * @file pose2d.hpp
 * @brief Lightweight 2D geometric value types (Point2D and planar SE(2) Pose2D).
 *
 * Separates orientation-free 2D points/vectors (e.g., LiDAR hits, waypoints)
 * from full planar robot poses (x, y, theta) in meters and radians.
 */

#ifndef APEX_CORE_MATH_POSE2D_HPP_
#define APEX_CORE_MATH_POSE2D_HPP_

#include <cmath>

#include "core/math/angles.hpp"

namespace apex::math {

/**
 * @brief A 2D Cartesian point or displacement vector in meters.
 */
struct Point2D {
  double x{0.0};  ///< Meters along +X (forward in robot frame).
  double y{0.0};  ///< Meters along +Y (left in robot frame).

  /// @brief Vector addition.
  [[nodiscard]] constexpr Point2D operator+(const Point2D& other) const noexcept {
    return Point2D{x + other.x, y + other.y};
  }

  /// @brief Vector subtraction.
  [[nodiscard]] constexpr Point2D operator-(const Point2D& other) const noexcept {
    return Point2D{x - other.x, y - other.y};
  }

  /// @brief Scalar multiplication (point * scalar).
  [[nodiscard]] constexpr Point2D operator*(double scalar) const noexcept {
    return Point2D{x * scalar, y * scalar};
  }

  /// @brief Euclidean vector length sqrt(x^2 + y^2) computed via std::hypot.
  [[nodiscard]] double norm() const noexcept { return std::hypot(x, y); }

  /// @brief Straight-line Euclidean distance to another 2D point.
  [[nodiscard]] double distance_to(const Point2D& other) const noexcept {
    return std::hypot(other.x - x, other.y - y);
  }

  /// @brief Checks component-wise approximate equality within tolerance `eps`.
  [[nodiscard]] bool is_approx(const Point2D& other, double eps = 1e-9) const noexcept {
    return std::abs(x - other.x) <= eps && std::abs(y - other.y) <= eps;
  }
};

/// @brief Commutative scalar multiplication (scalar * point).
[[nodiscard]] constexpr Point2D operator*(double scalar, const Point2D& point) noexcept {
  return point * scalar;
}

/**
 * @brief A planar robot pose in SE(2): position (x, y) in meters and yaw theta in radians.
 */
struct Pose2D {
  double x{0.0};      ///< Meters along +X.
  double y{0.0};      ///< Meters along +Y.
  double theta{0.0};  ///< Heading (yaw) in radians, counter-clockwise from +X.

  /// @brief Extracts the (x, y) translation as a Point2D.
  [[nodiscard]] constexpr Point2D position() const noexcept { return Point2D{x, y}; }

  /// @brief Returns a copy of this pose with `theta` wrapped into (-pi, +pi].
  [[nodiscard]] Pose2D normalized() const noexcept { return Pose2D{x, y, normalize_angle(theta)}; }

  /**
   * @brief Checks whether two poses represent the same physical state within `eps`.
   *
   * Compares heading via shortest_angular_distance so wrapped equivalents such
   * as +pi and -pi match cleanly.
   */
  [[nodiscard]] bool is_approx(const Pose2D& other, double eps = 1e-9) const noexcept {
    return std::abs(x - other.x) <= eps && std::abs(y - other.y) <= eps &&
           std::abs(shortest_angular_distance(theta, other.theta)) <= eps;
  }
};

}  // namespace apex::math

#endif  // APEX_CORE_MATH_POSE2D_HPP_
