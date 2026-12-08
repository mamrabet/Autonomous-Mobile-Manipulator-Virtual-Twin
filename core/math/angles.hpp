/**
 * @file angles.hpp
 * @brief Angle conversion, wrapping, and shortest-angular-distance utilities.
 *
 * Follows the ROS 2 / REP-103 convention: all internal angles are in radians,
 * positive yaw is counter-clockwise (turning left when viewed from above), and
 * wrapped angles live in the canonical half-open interval (-pi, +pi].
 */

#ifndef APEX_CORE_MATH_ANGLES_HPP_
#define APEX_CORE_MATH_ANGLES_HPP_

#include <numbers>

namespace apex::math {

/**
 * @brief Converts an angle from degrees to internal SI radians.
 *
 * @param degrees Angle in degrees.
 * @return Equivalent angle in radians.
 */
[[nodiscard]] constexpr double deg_to_rad(double degrees) noexcept {
  return degrees * (std::numbers::pi / 180.0);
}

/**
 * @brief Converts an angle from internal SI radians to degrees.
 *
 * @param radians Angle in radians.
 * @return Equivalent angle in degrees.
 */
[[nodiscard]] constexpr double rad_to_deg(double radians) noexcept {
  return radians * (180.0 / std::numbers::pi);
}

/**
 * @brief Wraps any real-valued angle in radians into the half-open interval (-pi, +pi].
 *
 * Uses O(1) modular reduction so arbitrarily large multi-turn encoder angles
 * wrap safely. Exact -pi maps to +pi, and -0.0 is canonicalized to +0.0.
 *
 * @param radians Unbounded angle in radians.
 * @return Canonical wrapped angle in (-pi, +pi].
 */
[[nodiscard]] double normalize_angle(double radians) noexcept;

/**
 * @brief Computes the signed shortest angular displacement from `from_rad` to `to_rad`.
 *
 * Prevents branch-cut wraparound bugs at +/-pi (e.g., turning from +170 deg to
 * -170 deg yields +20 deg counter-clockwise rather than -340 deg clockwise).
 * Inputs do not need to be pre-normalized.
 *
 * @param from_rad Starting heading in radians.
 * @param to_rad Target heading in radians.
 * @return Signed minimal delta in (-pi, +pi] satisfying
 *         normalize_angle(from_rad + delta) == normalize_angle(to_rad).
 */
[[nodiscard]] double shortest_angular_distance(double from_rad, double to_rad) noexcept;

}  // namespace apex::math

#endif  // APEX_CORE_MATH_ANGLES_HPP_
