#include "core/autonomy/docking_planner.hpp"

#include <algorithm>
#include <cmath>

#include "core/math/angles.hpp"

namespace apex::autonomy {

math::Pose2D compute_dock_pose(const math::Point2D& target_xy, double approach_yaw,
                               const DockingConfig& config) noexcept {
  const double yaw = math::normalize_angle(approach_yaw);
  const double total_x = std::clamp(config.arm_mount_x + config.preferred_reach_x,
                                    config.min_standoff_x, config.max_standoff_x);
  const double local_y = config.preferred_offset_y;

  // Target in base frame is (total_x, local_y), so base origin in map frame is:
  //   p_base = p_target - R(yaw) * [total_x, local_y]^T
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  const double base_x = target_xy.x - (c * total_x - s * local_y);
  const double base_y = target_xy.y - (s * total_x + c * local_y);

  return math::Pose2D{base_x, base_y, yaw};
}

bool is_grasp_held(double left_finger_pos, double right_finger_pos, double min_held_opening_m,
                   double max_held_opening_m) noexcept {
  // Held object stops both jaws between empty-closed (min) and failed-to-close (max) bounds.
  const double avg_finger = 0.5 * (left_finger_pos + right_finger_pos);
  return avg_finger >= min_held_opening_m && avg_finger <= max_held_opening_m;
}

BatteryMonitor::BatteryMonitor(double low_threshold_pct, double charged_threshold_pct) noexcept
    : low_threshold_(std::clamp(low_threshold_pct, 1.0, 99.0)),
      charged_threshold_(std::clamp(charged_threshold_pct, low_threshold_, 100.0)) {}

bool BatteryMonitor::update(double soc_pct) noexcept {
  // Schmitt-trigger hysteresis prevents rapid charge/mission thrashing near low_threshold_.
  if (!charging_mode_ && soc_pct <= low_threshold_) {
    charging_mode_ = true;
  } else if (charging_mode_ && soc_pct >= charged_threshold_) {
    charging_mode_ = false;
  }
  return charging_mode_;
}

}  // namespace apex::autonomy
