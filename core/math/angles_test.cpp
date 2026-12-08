#include "core/math/angles.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <numbers>

namespace apex::math {
namespace {

constexpr double kPi = std::numbers::pi;
constexpr double kEps = 1e-12;

TEST(AnglesTest, DegreeRadianConversions) {
  EXPECT_NEAR(deg_to_rad(0.0), 0.0, kEps);
  EXPECT_NEAR(deg_to_rad(90.0), kPi / 2.0, kEps);
  EXPECT_NEAR(deg_to_rad(180.0), kPi, kEps);
  EXPECT_NEAR(deg_to_rad(-45.0), -kPi / 4.0, kEps);

  EXPECT_NEAR(rad_to_deg(kPi), 180.0, kEps);
  EXPECT_NEAR(rad_to_deg(-kPi / 2.0), -90.0, kEps);
  EXPECT_NEAR(rad_to_deg(deg_to_rad(123.456)), 123.456, kEps);
}

TEST(AnglesTest, NormalizeAngleWithinCanonicalRange) {
  EXPECT_DOUBLE_EQ(normalize_angle(0.0), 0.0);
  EXPECT_FALSE(std::signbit(normalize_angle(-0.0)));
  EXPECT_NEAR(normalize_angle(0.5), 0.5, kEps);
  EXPECT_NEAR(normalize_angle(-0.5), -0.5, kEps);
  EXPECT_NEAR(normalize_angle(kPi), kPi, kEps);
  // Exact -pi must wrap into the half-open interval (-pi, +pi] as +pi.
  EXPECT_NEAR(normalize_angle(-kPi), kPi, kEps);
}

TEST(AnglesTest, NormalizeAngleMultiTurnAndLargeValues) {
  EXPECT_NEAR(normalize_angle(2.0 * kPi), 0.0, kEps);
  EXPECT_NEAR(normalize_angle(-2.0 * kPi), 0.0, kEps);
  EXPECT_NEAR(normalize_angle(3.0 * kPi), kPi, kEps);
  EXPECT_NEAR(normalize_angle(-3.0 * kPi), kPi, kEps);
  EXPECT_NEAR(normalize_angle(deg_to_rad(190.0)), deg_to_rad(-170.0), kEps);
  EXPECT_NEAR(normalize_angle(deg_to_rad(-190.0)), deg_to_rad(170.0), kEps);
  EXPECT_NEAR(normalize_angle(1000.0 * kPi + 0.25), 0.25, 1e-9);
}

TEST(AnglesTest, ShortestAngularDistanceHandlesBranchCut) {
  // Crossing +180/-180 boundary counter-clockwise (+20 deg, not -340 deg).
  EXPECT_NEAR(shortest_angular_distance(deg_to_rad(170.0), deg_to_rad(-170.0)), deg_to_rad(20.0),
              kEps);

  // Crossing +180/-180 boundary clockwise (-20 deg, not +340 deg).
  EXPECT_NEAR(shortest_angular_distance(deg_to_rad(-170.0), deg_to_rad(170.0)), deg_to_rad(-20.0),
              kEps);

  // Opposite directions map to +pi.
  EXPECT_NEAR(shortest_angular_distance(0.0, kPi), kPi, kEps);
  EXPECT_NEAR(shortest_angular_distance(0.0, -kPi), kPi, kEps);

  // Multi-turn equivalent angles have zero shortest distance.
  EXPECT_NEAR(shortest_angular_distance(0.3, 0.3 + 4.0 * kPi), 0.0, kEps);
}

}  // namespace
}  // namespace apex::math
