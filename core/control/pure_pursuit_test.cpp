#include "core/control/pure_pursuit.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <numbers>
#include <vector>

#include "core/math/angles.hpp"

namespace apex::control {
namespace {

constexpr double kPi = std::numbers::pi;
constexpr double kEps = 1e-6;

TEST(PurePursuitTest, EmptyPathAndGoalReachedStopCleanly) {
  PurePursuitConfig cfg;
  cfg.goal_tolerance = 0.15;
  const PurePursuitController controller(cfg);

  const VelocityCommand empty_cmd = controller.compute(math::Pose2D{0.0, 0.0, 0.0}, {});
  EXPECT_TRUE(empty_cmd.goal_reached);
  EXPECT_DOUBLE_EQ(empty_cmd.linear_x, 0.0);
  EXPECT_DOUBLE_EQ(empty_cmd.angular_z, 0.0);

  const std::vector<math::Point2D> short_path{{0.0, 0.0}, {1.0, 0.0}};
  const VelocityCommand at_goal = controller.compute(math::Pose2D{0.92, 0.04, 0.0}, short_path);
  EXPECT_TRUE(at_goal.goal_reached);
  EXPECT_DOUBLE_EQ(at_goal.linear_x, 0.0);
  EXPECT_DOUBLE_EQ(at_goal.angular_z, 0.0);
}

TEST(PurePursuitTest, StraightAheadPathCommandsZeroAngularVelocity) {
  PurePursuitConfig cfg;
  cfg.lookahead_distance = 0.6;
  cfg.linear_velocity = 0.5;
  const PurePursuitController controller(cfg);

  const std::vector<math::Point2D> line{{0.0, 0.0}, {0.5, 0.0}, {1.0, 0.0}, {2.0, 0.0}};
  const VelocityCommand cmd = controller.compute(math::Pose2D{0.0, 0.0, 0.0}, line);

  EXPECT_FALSE(cmd.goal_reached);
  EXPECT_NEAR(cmd.linear_x, 0.5, kEps);
  EXPECT_NEAR(cmd.angular_z, 0.0, kEps);
}

TEST(PurePursuitTest, TargetToLeftSteersPositiveAndRightSteersNegative) {
  PurePursuitConfig cfg;
  cfg.lookahead_distance = 0.5;
  cfg.linear_velocity = 0.5;
  const PurePursuitController controller(cfg);

  // Target in front-left (+X, +Y) -> positive angular_z (CCW / turn left).
  const VelocityCommand left_cmd =
      controller.compute(math::Pose2D{0.0, 0.0, 0.0}, {{0.0, 0.0}, {1.0, 0.5}});
  EXPECT_GT(left_cmd.linear_x, 0.0);
  EXPECT_GT(left_cmd.angular_z, 0.0);

  // Target in front-right (+X, -Y) -> negative angular_z (CW / turn right).
  const VelocityCommand right_cmd =
      controller.compute(math::Pose2D{0.0, 0.0, 0.0}, {{0.0, 0.0}, {1.0, -0.5}});
  EXPECT_GT(right_cmd.linear_x, 0.0);
  EXPECT_LT(right_cmd.angular_z, 0.0);
}

TEST(PurePursuitTest, TargetBehindRobotRotatesInPlace) {
  PurePursuitConfig cfg;
  cfg.max_angular_velocity = 1.2;
  const PurePursuitController controller(cfg);

  // Robot at origin facing +X, goal is behind at (-2.0, 0.3).
  const VelocityCommand cmd =
      controller.compute(math::Pose2D{0.0, 0.0, 0.0}, {{0.0, 0.0}, {-2.0, 0.3}});
  EXPECT_FALSE(cmd.goal_reached);
  EXPECT_DOUBLE_EQ(cmd.linear_x, 0.0);
  EXPECT_NEAR(cmd.angular_z, 1.2, kEps);
}

TEST(PurePursuitTest, ClosedLoopTracksCurvedFactoryPath) {
  PurePursuitConfig cfg;
  cfg.lookahead_distance = 0.6;
  cfg.linear_velocity = 0.5;
  cfg.min_linear_velocity = 0.15;
  cfg.max_angular_velocity = 1.2;
  cfg.goal_tolerance = 0.10;
  const PurePursuitController controller(cfg);

  // Smooth S-curve from (0, 0) to (5, 2) sampled every 0.1 m along X.
  std::vector<math::Point2D> path;
  for (int i = 0; i <= 50; ++i) {
    const double x = 0.1 * static_cast<double>(i);
    const double y = 1.0 - std::cos(kPi * x / 5.0);
    path.push_back(math::Point2D{x, y});
  }

  math::Pose2D pose{0.0, 0.0, 0.0};
  constexpr double kDt = 0.02;
  bool reached = false;
  double max_cross_track_error = 0.0;

  for (int step = 0; step < 1200; ++step) {
    const VelocityCommand cmd = controller.compute(pose, path);
    if (cmd.goal_reached) {
      reached = true;
      break;
    }

    pose.x += cmd.linear_x * std::cos(pose.theta) * kDt;
    pose.y += cmd.linear_x * std::sin(pose.theta) * kDt;
    pose.theta = math::normalize_angle(pose.theta + cmd.angular_z * kDt);

    double min_dist = pose.position().distance_to(path[0]);
    for (const math::Point2D& wp : path) {
      min_dist = std::min(min_dist, pose.position().distance_to(wp));
    }
    max_cross_track_error = std::max(max_cross_track_error, min_dist);
  }

  EXPECT_TRUE(reached);
  EXPECT_LE(pose.position().distance_to(path.back()), cfg.goal_tolerance);
  EXPECT_LT(max_cross_track_error, 0.25);
}

}  // namespace
}  // namespace apex::control
