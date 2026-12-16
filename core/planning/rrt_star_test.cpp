#include "core/planning/rrt_star.hpp"

#include <gtest/gtest.h>

#include <Eigen/Core>
#include <cmath>
#include <vector>

#include "core/kinematics/kinematic_chain.hpp"
#include "core/math/vec3d.hpp"

namespace apex::planning {
namespace {

double compute_path_length(const std::vector<Eigen::VectorXd>& path) {
  double total = 0.0;
  for (std::size_t i = 1; i < path.size(); ++i) {
    total += (path[i] - path[i - 1]).norm();
  }
  return total;
}

TEST(RrtStarTest, PlansDirectPathInFreeSpace) {
  const RrtStarPlanner planner;
  const Eigen::VectorXd start = (Eigen::VectorXd(2) << 0.0, 0.0).finished();
  const Eigen::VectorXd goal = (Eigen::VectorXd(2) << 2.0, 3.0).finished();
  const Eigen::VectorXd lo = (Eigen::VectorXd(2) << -5.0, -5.0).finished();
  const Eigen::VectorXd hi = (Eigen::VectorXd(2) << 5.0, 5.0).finished();

  const auto path = planner.plan(start, goal, lo, hi, [](const Eigen::VectorXd&) { return true; });
  ASSERT_TRUE(path.has_value());
  ASSERT_EQ(path->size(), 2U);
  EXPECT_TRUE(path->front().isApprox(start));
  EXPECT_TRUE(path->back().isApprox(goal));
}

TEST(RrtStarTest, NavigatesAround2DObstacleWall) {
  RrtStarConfig cfg;
  cfg.max_iterations = 1500;
  cfg.step_size = 0.4;
  cfg.rewire_radius = 0.9;
  cfg.goal_tolerance = 0.4;
  cfg.collision_check_step = 0.05;
  cfg.seed = 123;
  const RrtStarPlanner planner(cfg);

  // Vertical barrier at x in [1.8, 2.2] blocking y in [-2.0, 2.0]; open above y > 2.0.
  auto is_valid = [](const Eigen::VectorXd& q) {
    return !(q(0) >= 1.8 && q(0) <= 2.2 && q(1) >= -2.0 && q(1) <= 2.0);
  };

  const Eigen::VectorXd start = (Eigen::VectorXd(2) << 0.0, 0.0).finished();
  const Eigen::VectorXd goal = (Eigen::VectorXd(2) << 4.0, 0.0).finished();
  const Eigen::VectorXd lo = (Eigen::VectorXd(2) << -1.0, -3.5).finished();
  const Eigen::VectorXd hi = (Eigen::VectorXd(2) << 5.0, 3.5).finished();

  const auto path = planner.plan(start, goal, lo, hi, is_valid);
  ASSERT_TRUE(path.has_value());
  ASSERT_GE(path->size(), 3U);
  EXPECT_TRUE(path->front().isApprox(start));
  EXPECT_TRUE(path->back().isApprox(goal));

  for (std::size_t i = 1; i < path->size(); ++i) {
    EXPECT_TRUE(planner.is_segment_valid((*path)[i - 1], (*path)[i], is_valid));
  }

  // Shortcutting keeps path valid and never increases path length.
  const auto shortcut = planner.shortcut_path(*path, is_valid);
  EXPECT_LE(compute_path_length(shortcut), compute_path_length(*path) + 1e-9);
  for (std::size_t i = 1; i < shortcut.size(); ++i) {
    EXPECT_TRUE(planner.is_segment_valid(shortcut[i - 1], shortcut[i], is_valid));
  }
}

TEST(RrtStarTest, RewiringProducesShorterPathThanPlainRrt) {
  auto is_valid = [](const Eigen::VectorXd& q) {
    // Circular obstacle at (2.0, 0.0) of radius 1.1 m.
    return std::hypot(q(0) - 2.0, q(1) - 0.0) > 1.1;
  };

  const Eigen::VectorXd start = (Eigen::VectorXd(2) << 0.0, 0.0).finished();
  const Eigen::VectorXd goal = (Eigen::VectorXd(2) << 4.0, 0.0).finished();
  const Eigen::VectorXd lo = (Eigen::VectorXd(2) << -0.5, -3.0).finished();
  const Eigen::VectorXd hi = (Eigen::VectorXd(2) << 4.5, 3.0).finished();

  RrtStarConfig plain_cfg;
  plain_cfg.max_iterations = 800;
  plain_cfg.step_size = 0.35;
  plain_cfg.rewire_radius = 0.0;  // Disables best-parent & rewiring -> plain RRT.
  plain_cfg.goal_tolerance = 0.35;
  plain_cfg.seed = 77;

  RrtStarConfig star_cfg = plain_cfg;
  star_cfg.rewire_radius = 1.0;  // Enables full RRT* rewiring.

  const auto plain_path = RrtStarPlanner(plain_cfg).plan(start, goal, lo, hi, is_valid);
  const auto star_path = RrtStarPlanner(star_cfg).plan(start, goal, lo, hi, is_valid);

  ASSERT_TRUE(plain_path.has_value());
  ASSERT_TRUE(star_path.has_value());
  EXPECT_LT(compute_path_length(*star_path), compute_path_length(*plain_path));
}

TEST(RrtStarTest, PlansCollisionFree6DofArmJointPath) {
  // End-to-end integration of //core/kinematics (UR5e FK) + //core/planning (6-DOF RRT*).
  const kinematics::KinematicChain arm = kinematics::make_ur5e_chain();
  Eigen::VectorXd lo(6);
  Eigen::VectorXd hi(6);
  for (std::size_t i = 0; i < arm.dof(); ++i) {
    lo(static_cast<Eigen::Index>(i)) = arm.joints()[i].lower_limit;
    hi(static_cast<Eigen::Index>(i)) = arm.joints()[i].upper_limit;
  }

  // Place a 3D spherical obstacle directly in front of the arm between start and goal poses.
  const math::Vec3D obs_center{0.55, 0.0, 0.55};
  constexpr double obs_radius = 0.22;

  auto is_arm_valid = [&](const Eigen::VectorXd& q) {
    const auto frames = arm.link_transforms(q);
    for (const math::Transform3D& tf : frames) {
      if (tf.translation().distance_to(obs_center) < obs_radius) {
        return false;
      }
      // Keep elbow, wrist, and TCP above the robot base deck (z >= 0.05 m).
      if (tf.translation().z < 0.05) {
        return false;
      }
    }
    return true;
  };

  const Eigen::VectorXd q_start = (Eigen::VectorXd(6) << -0.6, 0.7, 0.6, -0.4, 0.2, 0.0).finished();
  const Eigen::VectorXd q_goal = (Eigen::VectorXd(6) << 0.6, 0.7, 0.6, -0.4, -0.2, 0.0).finished();
  ASSERT_TRUE(is_arm_valid(q_start));
  ASSERT_TRUE(is_arm_valid(q_goal));

  // Scale step/rewire/goal radii for 6D Euclidean norm (sqrt(6) ~= 2.45x larger than 1D).
  RrtStarConfig cfg;
  cfg.max_iterations = 800;
  cfg.step_size = 0.70;
  cfg.rewire_radius = 1.40;
  cfg.goal_tolerance = 1.20;
  cfg.goal_bias = 0.15;
  cfg.collision_check_step = 0.08;
  cfg.seed = 42;
  const RrtStarPlanner planner(cfg);

  // Confirm straight-line joint motion collides with the 3D sphere so RRT* must detour.
  ASSERT_FALSE(planner.is_segment_valid(q_start, q_goal, is_arm_valid));

  const auto path = planner.plan(q_start, q_goal, lo, hi, is_arm_valid);
  ASSERT_TRUE(path.has_value());
  EXPECT_TRUE(path->front().isApprox(q_start));
  EXPECT_TRUE(path->back().isApprox(q_goal));
  for (std::size_t i = 1; i < path->size(); ++i) {
    EXPECT_TRUE(planner.is_segment_valid((*path)[i - 1], (*path)[i], is_arm_valid));
  }
}

TEST(RrtStarTest, ReturnsNulloptWhenStartOrGoalInvalid) {
  const RrtStarPlanner planner;
  const Eigen::VectorXd start = (Eigen::VectorXd(2) << 0.0, 0.0).finished();
  const Eigen::VectorXd goal = (Eigen::VectorXd(2) << 2.0, 0.0).finished();
  const Eigen::VectorXd lo = (Eigen::VectorXd(2) << -1.0, -1.0).finished();
  const Eigen::VectorXd hi = (Eigen::VectorXd(2) << 3.0, 1.0).finished();

  const auto res = planner.plan(start, goal, lo, hi, [](const Eigen::VectorXd&) { return false; });
  EXPECT_FALSE(res.has_value());
}

}  // namespace
}  // namespace apex::planning
