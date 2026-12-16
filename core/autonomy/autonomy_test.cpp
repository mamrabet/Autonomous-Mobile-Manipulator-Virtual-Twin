#include <gtest/gtest.h>

#include <cmath>
#include <numbers>

#include "core/autonomy/docking_planner.hpp"
#include "core/math/transform2d.hpp"

namespace apex::autonomy {
namespace {

constexpr double kEps = 1e-6;

TEST(DockingPlannerTest, PlacesTargetInArmSweetSpotAtZeroYaw) {
  const DockingConfig cfg;
  const math::Point2D workpiece{5.30, 0.10};
  const math::Pose2D dock = compute_dock_pose(workpiece, 0.0, cfg);

  // Base should dock at x = 5.30 - (0.10 + 0.58) = 4.62 m, y = 0.10 - 0.10 = 0.00 m!
  EXPECT_NEAR(dock.x, 4.62, kEps);
  EXPECT_NEAR(dock.y, 0.00, kEps);
  EXPECT_NEAR(dock.theta, 0.0, kEps);
}

TEST(DockingPlannerTest, PlacesTargetInArmSweetSpotAtRotatedWorkstation) {
  const DockingConfig cfg;
  const math::Point2D workpiece{-4.0, 2.2};
  const double approach_yaw = std::numbers::pi;  // Facing -X toward workstation_west.
  const math::Pose2D dock = compute_dock_pose(workpiece, approach_yaw, cfg);

  // Transform workpiece into docked base_footprint frame and verify exact arm reach!
  const math::Transform2D t_map_base = math::Transform2D::from_pose(dock);
  const math::Point2D local = t_map_base.inverse().apply(workpiece);
  EXPECT_NEAR(local.x, cfg.arm_mount_x + cfg.preferred_reach_x, kEps);
  EXPECT_NEAR(local.y, cfg.preferred_offset_y, kEps);
}

TEST(GraspVerificationTest, DistinguishesHeldPartFromEmptyOrOpenJaws) {
  // 5.5 cm block holds fingers around 0.0195 m each -> HELD!
  EXPECT_TRUE(is_grasp_held(0.019, 0.020));
  // Fingers closed past 0.012 m -> dropped/missed part!
  EXPECT_FALSE(is_grasp_held(0.006, 0.006));
  // Fingers still wide open -> gripper failed to close!
  EXPECT_FALSE(is_grasp_held(0.038, 0.038));
}

TEST(BatteryMonitorTest, HysteresisPreventsOscillationAroundLowThreshold) {
  BatteryMonitor monitor(20.0, 95.0);
  EXPECT_FALSE(monitor.update(50.0));
  EXPECT_FALSE(monitor.update(21.0));
  EXPECT_TRUE(monitor.update(19.5));   // Drops below 20% -> enter charging mode.
  EXPECT_TRUE(monitor.update(60.0));   // Stay in charging mode until >= 95%.
  EXPECT_FALSE(monitor.update(95.0));  // Fully recharged -> resume nominal mission!
}

}  // namespace
}  // namespace apex::autonomy
