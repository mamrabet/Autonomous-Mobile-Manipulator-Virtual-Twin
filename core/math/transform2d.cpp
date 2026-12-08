#include "core/math/transform2d.hpp"

#include <cmath>

#include "core/math/angles.hpp"

namespace apex::math {

Transform2D::Transform2D(double x, double y, double theta) noexcept
    : x_(x),
      y_(y),
      theta_(normalize_angle(theta)),
      cos_theta_(std::cos(theta_)),
      sin_theta_(std::sin(theta_)) {}

Point2D Transform2D::apply(const Point2D& point) const noexcept {
  // p_A = R(theta) * p_B + t
  return Point2D{
      cos_theta_ * point.x - sin_theta_ * point.y + x_,
      sin_theta_ * point.x + cos_theta_ * point.y + y_,
  };
}

Transform2D Transform2D::compose(const Transform2D& other) const noexcept {
  // (R1, t1) * (R2, t2) = (R1 * R2, R1 * t2 + t1).
  const Point2D combined_translation = apply(other.translation());
  return Transform2D(combined_translation.x, combined_translation.y, theta_ + other.theta_);
}

Transform2D Transform2D::inverse() const noexcept {
  // Since R is orthogonal, R^(-1) = R^T, so T^(-1) = (R^T, -R^T * t).
  const double inv_x = -(cos_theta_ * x_ + sin_theta_ * y_);
  const double inv_y = sin_theta_ * x_ - cos_theta_ * y_;
  return Transform2D(inv_x, inv_y, -theta_);
}

bool Transform2D::is_approx(const Transform2D& other, double eps) const noexcept {
  return to_pose().is_approx(other.to_pose(), eps);
}

}  // namespace apex::math
