#include "core/math/transform3d.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <numbers>

#include "core/math/angles.hpp"

namespace apex::math {
namespace {

constexpr double kPi = std::numbers::pi;
constexpr double kEps = 1e-9;

TEST(Vec3DTest, BasicArithmeticDotCrossAndNormalize) {
  const Vec3D a{1.0, 2.0, 3.0};
  const Vec3D b{4.0, -5.0, 6.0};

  EXPECT_TRUE((a + b).is_approx(Vec3D{5.0, -3.0, 9.0}, kEps));
  EXPECT_TRUE((a - b).is_approx(Vec3D{-3.0, 7.0, -3.0}, kEps));
  EXPECT_TRUE((-a).is_approx(Vec3D{-1.0, -2.0, -3.0}, kEps));
  EXPECT_TRUE((a * 2.0).is_approx(Vec3D{2.0, 4.0, 6.0}, kEps));
  EXPECT_TRUE((2.0 * a).is_approx(Vec3D{2.0, 4.0, 6.0}, kEps));
  EXPECT_NEAR(a.dot(b), 12.0, kEps);

  // Right-handed basis cross products: X x Y = Z, Y x Z = X, Z x X = Y.
  const Vec3D x{1.0, 0.0, 0.0};
  const Vec3D y{0.0, 1.0, 0.0};
  const Vec3D z{0.0, 0.0, 1.0};
  EXPECT_TRUE(x.cross(y).is_approx(z, kEps));
  EXPECT_TRUE(y.cross(z).is_approx(x, kEps));
  EXPECT_TRUE(z.cross(x).is_approx(y, kEps));
  EXPECT_TRUE(y.cross(x).is_approx(-z, kEps));

  // Norm, distance, and safe normalization (including zero vector).
  const Vec3D zero{0.0, 0.0, 0.0};
  const Vec3D v{3.0, 4.0, 12.0};
  EXPECT_NEAR(v.norm(), 13.0, kEps);
  EXPECT_NEAR(v.distance_to(zero), 13.0, kEps);
  EXPECT_NEAR(v.normalized().norm(), 1.0, kEps);
  EXPECT_TRUE(zero.normalized().is_approx(zero, kEps));
}

TEST(QuaternionTest, AxisAngleAndBasicRotations) {
  // +90 deg around +Z rotates (1, 0, 0) -> (0, 1, 0).
  const Quaternion qz = Quaternion::from_axis_angle(Vec3D{0.0, 0.0, 1.0}, kPi / 2.0);
  EXPECT_TRUE((qz * Vec3D{1.0, 0.0, 0.0}).is_approx(Vec3D{0.0, 1.0, 0.0}, kEps));

  // +90 deg around +Y rotates (0, 0, 1) -> (1, 0, 0) and (1, 0, 0) -> (0, 0, -1).
  const Quaternion qy = Quaternion::from_axis_angle(Vec3D{0.0, 1.0, 0.0}, kPi / 2.0);
  EXPECT_TRUE((qy * Vec3D{0.0, 0.0, 1.0}).is_approx(Vec3D{1.0, 0.0, 0.0}, kEps));
  EXPECT_TRUE((qy * Vec3D{1.0, 0.0, 0.0}).is_approx(Vec3D{0.0, 0.0, -1.0}, kEps));

  // +90 deg around +X rotates (0, 1, 0) -> (0, 0, 1).
  const Quaternion qx = Quaternion::from_axis_angle(Vec3D{1.0, 0.0, 0.0}, kPi / 2.0);
  EXPECT_TRUE((qx * Vec3D{0.0, 1.0, 0.0}).is_approx(Vec3D{0.0, 0.0, 1.0}, kEps));

  // Non-unit axis input is normalized automatically; zero axis falls back to identity.
  const Quaternion qz_scaled = Quaternion::from_axis_angle(Vec3D{0.0, 0.0, 5.0}, kPi / 2.0);
  EXPECT_TRUE(qz.is_approx(qz_scaled, kEps));
  EXPECT_TRUE(Quaternion::from_axis_angle(Vec3D{0.0, 0.0, 0.0}, 1.23)
                  .is_approx(Quaternion::identity(), kEps));

  // Degenerate zero quaternion constructor falls back to identity.
  EXPECT_TRUE(Quaternion(0.0, 0.0, 0.0, 0.0).is_approx(Quaternion::identity(), kEps));
}

TEST(QuaternionTest, DoubleCoverInverseAndNonCommutativity) {
  const Quaternion q = Quaternion::from_rpy(deg_to_rad(25.0), deg_to_rad(-15.0), deg_to_rad(110.0));
  const Quaternion neg_q(-q.w(), -q.x(), -q.y(), -q.z());

  // q and -q represent the exact same 3D orientation.
  EXPECT_TRUE(q.is_approx(neg_q, kEps));
  const Vec3D v{1.2, -0.7, 2.5};
  EXPECT_TRUE((q * v).is_approx(neg_q * v, kEps));

  // q * q^(-1) == identity and q^(-1) * (q * v) == v.
  EXPECT_TRUE((q * q.inverse()).is_approx(Quaternion::identity(), kEps));
  EXPECT_TRUE((q.inverse() * q).is_approx(Quaternion::identity(), kEps));
  EXPECT_TRUE((q.inverse() * (q * v)).is_approx(v, kEps));

  // 3D rotations are non-commutative: Pitch(90) * Yaw(90) != Yaw(90) * Pitch(90).
  const Quaternion q_pitch = Quaternion::from_axis_angle(Vec3D{0.0, 1.0, 0.0}, kPi / 2.0);
  const Quaternion q_yaw = Quaternion::from_axis_angle(Vec3D{0.0, 0.0, 1.0}, kPi / 2.0);
  EXPECT_FALSE((q_pitch * q_yaw).is_approx(q_yaw * q_pitch, kEps));
}

TEST(QuaternionTest, RpyRoundTripAndGimbalLockSafety) {
  const EulerRpy expected{deg_to_rad(25.0), deg_to_rad(-15.0), deg_to_rad(110.0)};
  const Quaternion q = Quaternion::from_rpy(expected);
  const EulerRpy recovered = q.to_rpy();

  EXPECT_NEAR(recovered.roll, expected.roll, kEps);
  EXPECT_NEAR(recovered.pitch, expected.pitch, kEps);
  EXPECT_NEAR(recovered.yaw, expected.yaw, kEps);

  // Gimbal-lock singularities (pitch = +90 deg and -90 deg) must produce finite angles
  // and reconstruct the exact same 3D orientation.
  for (const double pitch_deg : {90.0, -90.0}) {
    const Quaternion q_gimbal =
        Quaternion::from_rpy(deg_to_rad(30.0), deg_to_rad(pitch_deg), deg_to_rad(-40.0));
    const EulerRpy rpy = q_gimbal.to_rpy();
    EXPECT_TRUE(std::isfinite(rpy.roll));
    EXPECT_TRUE(std::isfinite(rpy.pitch));
    EXPECT_TRUE(std::isfinite(rpy.yaw));
    EXPECT_TRUE(Quaternion::from_rpy(rpy).is_approx(q_gimbal, 1e-6));
  }
}

TEST(Transform3DTest, AlgebraicPropertiesAndLiftFrom2D) {
  const Transform3D id = Transform3D::identity();
  const Vec3D p{1.5, -2.0, 0.75};
  EXPECT_TRUE((id * p).is_approx(p, kEps));
  EXPECT_TRUE(id.inverse().is_approx(id, kEps));

  const Transform3D t1 = Transform3D::from_translation_rpy(
      Vec3D{1.0, -2.0, 0.5}, EulerRpy{deg_to_rad(20.0), deg_to_rad(-35.0), deg_to_rad(60.0)});
  const Transform3D t2 = Transform3D::from_translation_rpy(
      Vec3D{-0.4, 1.2, 0.8}, EulerRpy{deg_to_rad(-10.0), deg_to_rad(45.0), deg_to_rad(-120.0)});
  const Transform3D t3 = Transform3D::from_translation_rpy(
      Vec3D{0.3, 0.7, -0.2}, EulerRpy{deg_to_rad(75.0), deg_to_rad(15.0), deg_to_rad(30.0)});

  // Inverse round-trips.
  EXPECT_TRUE((t1 * t1.inverse()).is_approx(id, kEps));
  EXPECT_TRUE((t1.inverse() * t1).is_approx(id, kEps));
  EXPECT_TRUE((t1.inverse() * (t1 * p)).is_approx(p, kEps));

  // Associativity and non-commutativity.
  EXPECT_TRUE(((t1 * t2) * t3).is_approx(t1 * (t2 * t3), kEps));
  EXPECT_FALSE((t1 * t2).is_approx(t2 * t1, kEps));

  // Relative transform between two poses.
  const Transform3D delta = Transform3D::between(t1, t2);
  EXPECT_TRUE((t1 * delta).is_approx(t2, kEps));

  // Lifting SE(2) mobile-base pose into SE(3).
  const Transform2D base_2d(3.0, -1.5, deg_to_rad(90.0));
  const Transform3D base_3d = Transform3D::from_transform2d(base_2d, 0.25);
  const Vec3D lifted_pt = base_3d * Vec3D{1.0, 0.0, 0.5};
  EXPECT_TRUE(lifted_pt.is_approx(Vec3D{3.0, -0.5, 0.75}, kEps));
}

TEST(Transform3DTest, MobileManipulatorCameraToMapChain) {
  // Mobile base at (2.0, 1.0, 0.0) in map, facing +Y (+90 deg yaw).
  const Transform3D t_map_base =
      Transform3D::from_transform2d(Transform2D(2.0, 1.0, kPi / 2.0), 0.0);

  // Camera mounted 0.3 m forward and 0.8 m up on mast, pitched +30 deg downward around +Y.
  const Transform3D t_base_cam =
      Transform3D::from_translation_rpy(Vec3D{0.3, 0.0, 0.8}, EulerRpy{0.0, deg_to_rad(30.0), 0.0});

  // Part detected 1.0 m directly ahead along camera +X.
  const Vec3D part_in_cam{1.0, 0.0, 0.0};
  const Transform3D t_map_cam = t_map_base * t_base_cam;
  const Vec3D part_in_map = t_map_cam * part_in_cam;

  // Expected:
  //   In base_link: (0.3 + cos(30 deg), 0.0, 0.8 - sin(30 deg)) = (1.1660254..., 0.0, 0.3)
  //   In map (+90 deg yaw from (2, 1, 0)): (2.0, 1.0 + 1.1660254..., 0.3)
  const double expected_y = 1.0 + 0.3 + std::cos(deg_to_rad(30.0));
  const double expected_z = 0.8 - std::sin(deg_to_rad(30.0));
  EXPECT_TRUE(part_in_map.is_approx(Vec3D{2.0, expected_y, expected_z}, kEps));

  // Inverse round-trip brings the map point straight back to the camera frame.
  EXPECT_TRUE((t_map_cam.inverse() * part_in_map).is_approx(part_in_cam, kEps));
}

}  // namespace
}  // namespace apex::math
