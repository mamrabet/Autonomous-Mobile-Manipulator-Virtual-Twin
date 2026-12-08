#include "core/math/angles.hpp"

#include <cmath>
#include <numbers>

namespace apex::math {

double normalize_angle(double radians) noexcept {
  constexpr double kTwoPi = 2.0 * std::numbers::pi;
  // std::remainder rounds radians / (2*pi) to the nearest integer (ties to even),
  // yielding an O(1) result in [-pi, +pi].
  double wrapped = std::remainder(radians, kTwoPi);
  // Enforce the half-open interval (-pi, +pi] by mapping -pi to +pi.
  if (wrapped <= -std::numbers::pi) {
    wrapped += kTwoPi;
  }
  // Canonicalize IEEE-754 -0.0 to +0.0.
  return (wrapped == 0.0) ? 0.0 : wrapped;
}

double shortest_angular_distance(double from_rad, double to_rad) noexcept {
  return normalize_angle(to_rad - from_rad);
}

}  // namespace apex::math
