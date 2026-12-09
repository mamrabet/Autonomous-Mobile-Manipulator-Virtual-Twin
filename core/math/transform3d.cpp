#include "core/math/transform3d.hpp"

namespace apex::math {

Transform3D::Transform3D(const Vec3D& translation, const Quaternion& rotation) noexcept
    : translation_(translation), rotation_(rotation) {}

Transform3D Transform3D::from_translation_rpy(const Vec3D& translation,
                                              const EulerRpy& rpy) noexcept {
  return Transform3D(translation, Quaternion::from_rpy(rpy));
}

Transform3D Transform3D::from_transform2d(const Transform2D& t2d, double z) noexcept {
  return Transform3D(Vec3D{t2d.x(), t2d.y(), z}, Quaternion::from_rpy(0.0, 0.0, t2d.theta()));
}

Vec3D Transform3D::apply(const Vec3D& point) const noexcept {
  // p_A = R(q) * p_B + t
  return rotation_.rotate(point) + translation_;
}

Transform3D Transform3D::compose(const Transform3D& other) const noexcept {
  // (q1, t1) * (q2, t2) = (q1 * q2, R(q1) * t2 + t1).
  return Transform3D(apply(other.translation_), rotation_ * other.rotation_);
}

Transform3D Transform3D::inverse() const noexcept {
  // (q, t)^(-1) = (q^(-1), -R(q^(-1)) * t).
  const Quaternion inv_rot = rotation_.inverse();
  const Vec3D inv_trans = -(inv_rot.rotate(translation_));
  return Transform3D(inv_trans, inv_rot);
}

bool Transform3D::is_approx(const Transform3D& other, double eps) const noexcept {
  return translation_.is_approx(other.translation_, eps) &&
         rotation_.is_approx(other.rotation_, eps);
}

}  // namespace apex::math
