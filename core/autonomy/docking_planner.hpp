/**
 * @file docking_planner.hpp
 * @brief Coordinated mobile-base docking geometry and mission health / fault checks.
 *
 * Computes the optimal SE(2) base pose so a 3D target workpiece lands inside the 6-DOF arm's
 * high-manipulability sweet spot while maintaining collision standoff from the workstation table.
 */

#ifndef APEX_CORE_AUTONOMY_DOCKING_PLANNER_HPP_
#define APEX_CORE_AUTONOMY_DOCKING_PLANNER_HPP_

#include "core/math/pose2d.hpp"
#include "core/math/vec3d.hpp"

namespace apex::autonomy {

/**
 * @brief Geometric parameters coupling the mobile base chassis and 6-DOF arm reach.
 */
struct DockingConfig {
  double arm_mount_x{0.10};         ///< X offset of arm_base_link from base_footprint [m].
  double preferred_reach_x{0.58};   ///< Target distance from arm_base_link along base +X [m].
  double preferred_offset_y{0.10};  ///< Lateral sweet-spot offset in arm_base_link (+Y left) [m].
  double min_standoff_x{0.55};      ///< Minimum safe distance from base center to target [m].
  double max_standoff_x{0.95};      ///< Maximum reachable distance from base center to target [m].
};

/**
 * @brief Computes the coordinated SE(2) docking pose (x, y, theta) in map frame.
 *
 * Given a target workpiece position (target_x, target_y) and desired base facing angle
 * `approach_yaw` [rad] (direction the robot's +X nose should point while docked), places the
 * mobile base so the target sits at `(preferred_reach_x, preferred_offset_y)` in `arm_base_link`.
 */
[[nodiscard]] math::Pose2D compute_dock_pose(const math::Point2D& target_xy, double approach_yaw,
                                             const DockingConfig& config = {}) noexcept;

/**
 * @brief Verifies whether a grasped workpiece is still physically held between parallel jaws.
 *
 * If both fingers close past `min_held_opening_m` (empty jaws) or fail to close below
 * `max_held_opening_m` (stalled open), returns false to trigger a dropped-part recovery.
 */
[[nodiscard]] bool is_grasp_held(double left_finger_pos, double right_finger_pos,
                                 double min_held_opening_m = 0.012,
                                 double max_held_opening_m = 0.032) noexcept;

/**
 * @brief Battery state-of-charge (SOC) health checker with hysteresis for auto-charging.
 */
class BatteryMonitor {
 public:
  explicit BatteryMonitor(double low_threshold_pct = 20.0,
                          double charged_threshold_pct = 95.0) noexcept;

  /// @brief Updates state with latest battery SOC [0..100%] and returns true if recharge is needed.
  [[nodiscard]] bool update(double soc_pct) noexcept;

  /// @brief Returns true while robot is in low-battery / charging recovery mode.
  [[nodiscard]] bool needs_recharge() const noexcept { return charging_mode_; }

 private:
  double low_threshold_{20.0};
  double charged_threshold_{95.0};
  bool charging_mode_{false};
};

}  // namespace apex::autonomy

#endif  // APEX_CORE_AUTONOMY_DOCKING_PLANNER_HPP_
