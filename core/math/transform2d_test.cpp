#include "core/math/transform2d.hpp"

#include <gtest/gtest.h>

#include <numbers>

#include "core/math/angles.hpp"

namespace apex::math {
namespace {

constexpr double kPi = std::numbers::pi;
constexpr double kEps = 1e-9;

TEST(Transform2DTest, PointAndPoseHelpers) {
  const Point2D a{3.0, 4.0};
  const Point2D b{6.0, 8.0};

  EXPECT_NEAR(a.norm(), 5.0, kEps);
  EXPECT_NEAR(a.distance_to(b), 5.0, kEps);
  EXPECT_TRUE((a + b).is_approx(Point2D{9.0, 12.0}, kEps));
  EXPECT_TRUE((b - a).is_approx(Point2D{3.0, 4.0}, kEps));
  EXPECT_TRUE((a * 2.0).is_approx(Point2D{6.0, 8.0}, kEps));
  EXPECT_TRUE((2.0 * a).is_approx(Point2D{6.0, 8.0}, kEps));

  const Pose2D p1{1.0, 2.0, kPi};
  const Pose2D p2{1.0, 2.0, -kPi};
  const Pose2D p3{9.0, 2.0, kPi};
  EXPECT_TRUE(p1.is_approx(p2, kEps));
  EXPECT_FALSE(p1.is_approx(p3, kEps));
  EXPECT_TRUE(p2.normalized().is_approx(p1, kEps));
}

TEST(Transform2DTest, IdentityLeavesPointsUnchanged) {
  const Transform2D id = Transform2D::identity();
  const Point2D pt{3.5, -2.25};

  EXPECT_TRUE((id * pt).is_approx(pt, kEps));
  EXPECT_TRUE(id.inverse().is_approx(id, kEps));
  EXPECT_TRUE(id.to_pose().is_approx(Pose2D{0.0, 0.0, 0.0}, kEps));
}

TEST(Transform2DTest, PureRotationAndTranslation) {
  // Rotate 90 degrees CCW (+pi/2): (1, 0) -> (0, 1), (0, 1) -> (-1, 0).
  const Transform2D rot90(0.0, 0.0, kPi / 2.0);
  EXPECT_TRUE((rot90 * Point2D{1.0, 0.0}).is_approx(Point2D{0.0, 1.0}, kEps));
  EXPECT_TRUE((rot90 * Point2D{0.0, 1.0}).is_approx(Point2D{-1.0, 0.0}, kEps));

  // Pure translation by (2, -3).
  const Transform2D translate(2.0, -3.0, 0.0);
  EXPECT_TRUE((translate * Point2D{1.0, 4.0}).is_approx(Point2D{3.0, 1.0}, kEps));
}

TEST(Transform2DTest, InverseRoundTrip) {
  const Transform2D t(4.2, -1.7, deg_to_rad(135.0));
  const Transform2D t_inv = t.inverse();

  EXPECT_TRUE((t * t_inv).is_approx(Transform2D::identity(), kEps));
  EXPECT_TRUE((t_inv * t).is_approx(Transform2D::identity(), kEps));

  const Point2D p_child{1.25, -0.8};
  const Point2D p_parent = t * p_child;
  EXPECT_TRUE((t_inv * p_parent).is_approx(p_child, kEps));
}

TEST(Transform2DTest, CompositionIsAssociativeAndNonCommutative) {
  const Transform2D t1(1.5, 2.0, deg_to_rad(30.0));
  const Transform2D t2(-0.5, 1.2, deg_to_rad(110.0));
  const Transform2D t3(0.8, -0.4, deg_to_rad(-160.0));

  EXPECT_TRUE(((t1 * t2) * t3).is_approx(t1 * (t2 * t3), kEps));
  EXPECT_FALSE((t1 * t2).is_approx(t2 * t1, kEps));
}

TEST(Transform2DTest, RelativeTransformBetweenTwoPoses) {
  const Transform2D start(2.0, 3.0, deg_to_rad(45.0));
  const Transform2D goal(5.0, -1.0, deg_to_rad(-120.0));

  const Transform2D delta = Transform2D::between(start, goal);
  EXPECT_TRUE((start * delta).is_approx(goal, kEps));
}

TEST(Transform2DTest, WarehouseLidarToMapChain) {
  // Robot is at (5, 2) in the map frame, facing +Y (+90 deg CCW from +X).
  const Transform2D t_map_base = Transform2D::from_pose(Pose2D{5.0, 2.0, kPi / 2.0});

  // Front LiDAR is mounted 0.2 m ahead of base_link along robot +X.
  const Transform2D t_base_lidar(0.2, 0.0, 0.0);

  // Chained transform from lidar frame into map frame.
  const Transform2D t_map_lidar = t_map_base * t_base_lidar;

  // Obstacle detected 1.5 m directly ahead of the LiDAR.
  const Point2D obstacle_in_lidar{1.5, 0.0};
  const Point2D obstacle_in_map = t_map_lidar * obstacle_in_lidar;

  // Facing +Y from (5, 2): 0.2 m mount + 1.5 m scan = +1.7 m along map +Y -> (5.0, 3.7).
  EXPECT_TRUE(obstacle_in_map.is_approx(Point2D{5.0, 3.7}, kEps));

  // Verify transforming the map point back into the LiDAR frame recovers the scan point.
  const Point2D round_trip = t_map_lidar.inverse() * obstacle_in_map;
  EXPECT_TRUE(round_trip.is_approx(obstacle_in_lidar, kEps));
}

}  // namespace
}  // namespace apex::math
