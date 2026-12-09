/**
 * @file vec3d.hpp
 * @brief Lightweight 3D geometric value types: Vec3D and ROS 2 EulerRpy.
 *
 * Follows ROS 2 / REP-103 right-handed coordinate conventions:
 *   +X = Forward, +Y = Left, +Z = Up.
 */

#ifndef APEX_CORE_MATH_VEC3D_HPP_
#define APEX_CORE_MATH_VEC3D_HPP_

#include <cmath>

namespace apex::math {

/**
 * @brief A 3D Cartesian point, translation, or direction vector in meters (or unitless axis).
 */
struct Vec3D {
  double x{0.0};  ///< Component along +X (forward in robot frame).
  double y{0.0};  ///< Component along +Y (left in robot frame).
  double z{0.0};  ///< Component along +Z (up in robot frame).

  /// @brief Vector addition.
  [[nodiscard]] constexpr Vec3D operator+(const Vec3D& other) const noexcept {
    return Vec3D{x + other.x, y + other.y, z + other.z};
  }

  /// @brief Vector subtraction.
  [[nodiscard]] constexpr Vec3D operator-(const Vec3D& other) const noexcept {
    return Vec3D{x - other.x, y - other.y, z - other.z};
  }

  /// @brief Unary negation (-v).
  [[nodiscard]] constexpr Vec3D operator-() const noexcept { return Vec3D{-x, -y, -z}; }

  /// @brief Scalar multiplication (vector * scalar).
  [[nodiscard]] constexpr Vec3D operator*(double scalar) const noexcept {
    return Vec3D{x * scalar, y * scalar, z * scalar};
  }

  /// @brief Scalar dot product (a . b).
  [[nodiscard]] constexpr double dot(const Vec3D& other) const noexcept {
    return x * other.x + y * other.y + z * other.z;
  }

  /// @brief Right-handed 3D cross product (a x b).
  [[nodiscard]] constexpr Vec3D cross(const Vec3D& other) const noexcept {
    return Vec3D{
        y * other.z - z * other.y,
        z * other.x - x * other.z,
        x * other.y - y * other.x,
    };
  }

  /// @brief Euclidean length sqrt(x^2 + y^2 + z^2) computed via std::hypot.
  [[nodiscard]] double norm() const noexcept { return std::hypot(x, y, z); }

  /**
   * @brief Returns a unit-length copy of this vector.
   *
   * Safely returns the zero vector {0, 0, 0} if norm() <= eps to avoid
   * division by zero or NaN propagation.
   */
  [[nodiscard]] Vec3D normalized(double eps = 1e-12) const noexcept {
    const double len = norm();
    if (len <= eps) {
      return Vec3D{0.0, 0.0, 0.0};
    }
    return (*this) * (1.0 / len);
  }

  /// @brief Straight-line 3D Euclidean distance to another point.
  [[nodiscard]] double distance_to(const Vec3D& other) const noexcept {
    return (other - *this).norm();
  }

  /// @brief Checks component-wise approximate equality within tolerance `eps`.
  [[nodiscard]] bool is_approx(const Vec3D& other, double eps = 1e-9) const noexcept {
    return std::abs(x - other.x) <= eps && std::abs(y - other.y) <= eps &&
           std::abs(z - other.z) <= eps;
  }
};

/// @brief Commutative scalar multiplication (scalar * vector).
[[nodiscard]] constexpr Vec3D operator*(double scalar, const Vec3D& v) noexcept {
  return v * scalar;
}

/**
 * @brief Human-readable 3D Euler angles (Roll, Pitch, Yaw) in radians.
 *
 * Follows ROS 2 / URDF extrinsic XYZ (intrinsic ZYX) convention:
 *   R = R_z(yaw) * R_y(pitch) * R_x(roll).
 * Intended for configuration and human-readable I/O; use Quaternion internally
 * to avoid gimbal lock.
 */
struct EulerRpy {
  double roll{0.0};   ///< Rotation around +X [rad] (tilting left/right).
  double pitch{0.0};  ///< Rotation around +Y [rad] (tilting nose down/up).
  double yaw{0.0};    ///< Rotation around +Z [rad] (turning left/right).
};

}  // namespace apex::math

#endif  // APEX_CORE_MATH_VEC3D_HPP_
