#include "core/planning/dwa.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <numbers>
#include <vector>

#include "core/math/angles.hpp"

namespace apex::planning {
namespace {

constexpr double kEps = 1e-6;

TEST(DwaTest, StopsCleanlyWhenWithinGoalTolerance) {
  DwaConfig cfg;
  cfg.goal_tolerance = 0.15;
  const DwaPlanner planner(cfg);

  const math::Pose2D pose{1.0, 2.0, 0.0};
  const math::Point2D goal{1.08, 2.05};
  const DwaResult res = planner.compute(pose, DwaVelocity{0.4, 0.1}, goal, {});

  EXPECT_TRUE(res.goal_reached);
  EXPECT_TRUE(res.feasible);
  EXPECT_DOUBLE_EQ(res.command.linear_x, 0.0);
  EXPECT_DOUBLE_EQ(res.command.angular_z, 0.0);
}

TEST(DwaTest, RespectsDynamicWindowAccelerationLimits) {
  DwaConfig cfg;
  cfg.max_linear_vel = 0.8;
  cfg.max_angular_vel = 1.5;
  cfg.max_linear_accel = 1.0;
  cfg.max_angular_accel = 2.0;
  cfg.control_dt = 0.05;
  const DwaPlanner planner(cfg);

  const math::Pose2D pose{0.0, 0.0, 0.0};
  const DwaVelocity zero_vel{0.0, 0.0};
  const math::Point2D goal{3.0, 2.0};
  const DwaResult res = planner.compute(pose, zero_vel, goal, {});

  EXPECT_TRUE(res.feasible);
  EXPECT_FALSE(res.goal_reached);
  EXPECT_LE(res.command.linear_x, cfg.max_linear_accel * cfg.control_dt + kEps);
  EXPECT_LE(std::abs(res.command.angular_z), cfg.max_angular_accel * cfg.control_dt + kEps);
  EXPECT_GT(res.command.linear_x, 0.0);
  EXPECT_GT(res.command.angular_z, 0.0);
}

TEST(DwaTest, SteersAroundDirectObstacleWithoutCollision) {
  DwaConfig cfg;
  cfg.control_dt = 0.20;
  cfg.predict_time = 1.5;
  cfg.robot_radius = 0.35;
  const DwaPlanner planner(cfg);

  // Robot moving forward toward (3, 0); obstacle sits slightly left at (1.1, +0.12).
  // DWA must steer right (negative omega) onto the clearer side!
  const math::Pose2D pose{0.0, 0.0, 0.0};
  const DwaVelocity vel{0.4, 0.0};
  const math::Point2D goal{3.0, 0.0};
  const std::vector<math::Point2D> obstacles{{1.1, 0.12}, {1.1, 0.25}};

  const DwaResult res = planner.compute(pose, vel, goal, obstacles);
  EXPECT_TRUE(res.feasible);
  EXPECT_LT(res.command.angular_z, 0.0);
  EXPECT_FALSE(res.best_trajectory.empty());

  // Every point along the chosen trajectory must respect robot_radius clearance.
  for (const math::Point2D& pt : res.best_trajectory) {
    for (const math::Point2D& obs : obstacles) {
      EXPECT_GT(pt.distance_to(obs), cfg.robot_radius);
    }
  }
}

TEST(DwaTest, EmergencyStopsWhenCompletelyBoxedIn) {
  DwaConfig cfg;
  cfg.robot_radius = 0.35;
  const DwaPlanner planner(cfg);

  // Tight ring of obstacles right against the robot's collision disk.
  std::vector<math::Point2D> obstacles;
  for (int i = 0; i < 16; ++i) {
    const double angle = (2.0 * std::numbers::pi * static_cast<double>(i)) / 16.0;
    obstacles.push_back(math::Point2D{0.34 * std::cos(angle), 0.34 * std::sin(angle)});
  }

  const DwaResult res =
      planner.compute(math::Pose2D{0.0, 0.0, 0.0}, DwaVelocity{0.0, 0.0}, {3.0, 0.0}, obstacles);
  EXPECT_FALSE(res.feasible);
  EXPECT_FALSE(res.goal_reached);
  EXPECT_DOUBLE_EQ(res.command.linear_x, 0.0);
  EXPECT_DOUBLE_EQ(res.command.angular_z, 0.0);
}

TEST(DwaTest, ClosedLoopNavigatesAroundDynamicObstacleToGoal) {
  DwaConfig cfg;
  cfg.control_dt = 0.05;
  cfg.sim_dt = 0.10;
  cfg.predict_time = 1.5;
  cfg.robot_radius = 0.35;
  cfg.goal_tolerance = 0.20;
  const DwaPlanner planner(cfg);

  math::Pose2D pose{0.0, 0.0, 0.0};
  DwaVelocity vel{0.0, 0.0};
  const math::Point2D goal{4.0, 0.0};
  const std::vector<math::Point2D> obstacles{{2.0, 0.0}, {2.0, 0.15}, {2.0, 0.30}};

  bool reached = false;
  double min_clearance_seen = 1e9;

  for (int step = 0; step < 400; ++step) {
    const DwaResult res = planner.compute(pose, vel, goal, obstacles);
    ASSERT_TRUE(res.feasible);
    if (res.goal_reached) {
      reached = true;
      break;
    }

    vel = res.command;
    const double mid = pose.theta + 0.5 * vel.angular_z * cfg.control_dt;
    pose.x += vel.linear_x * std::cos(mid) * cfg.control_dt;
    pose.y += vel.linear_x * std::sin(mid) * cfg.control_dt;
    pose.theta = math::normalize_angle(pose.theta + vel.angular_z * cfg.control_dt);

    for (const math::Point2D& obs : obstacles) {
      min_clearance_seen = std::min(min_clearance_seen, pose.position().distance_to(obs));
    }
  }

  EXPECT_TRUE(reached);
  EXPECT_LE(pose.position().distance_to(goal), cfg.goal_tolerance);
  EXPECT_GT(min_clearance_seen, cfg.robot_radius);
}

}  // namespace
}  // namespace apex::planning
