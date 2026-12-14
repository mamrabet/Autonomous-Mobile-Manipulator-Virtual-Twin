/**
 * @file pure_pursuit.hpp
 * @brief Geometric Pure Pursuit path-following controller in SE(2).
 *
 * Steers a differential-drive robot along a sequence of 2D waypoints by chasing
 * a lookahead point ("carrot") along a smooth circular arc computed in the
 * robot's local coordinate frame.
 */

#ifndef APEX_CORE_CONTROL_PURE_PURSUIT_HPP_
#define APEX_CORE_CONTROL_PURE_PURSUIT_HPP_

#include <vector>

#include "core/math/pose2d.hpp"

namespace apex::control {

/**
 * @brief Tuning and safety parameters for PurePursuitController.
 */
struct PurePursuitConfig {
  double lookahead_distance{0.6};    ///< Lookahead radius L_d [m] along the path.
  double linear_velocity{0.5};       ///< Nominal cruising speed [m/s].
  double min_linear_velocity{0.10};  ///< Minimum speed [m/s] when slowing on tight turns.
  double max_angular_velocity{1.2};  ///< Upper bound on |omega| [rad/s].
  double goal_tolerance{0.10};       ///< Stop when within this distance [m] of final waypoint.
};

/**
 * @brief Planar body-frame velocity command produced by a path follower.
 */
struct VelocityCommand {
  double linear_x{0.0};      ///< Forward velocity v [m/s].
  double angular_z{0.0};     ///< Yaw turn rate omega [rad/s] (+CCW / left).
  bool goal_reached{false};  ///< True once within goal_tolerance of the final waypoint.
};

/**
 * @brief Curvature-regulated Pure Pursuit path tracker for differential-drive robots.
 */
class PurePursuitController {
 public:
  /// @brief Constructs the controller and sanitizes configuration bounds.
  explicit PurePursuitController(const PurePursuitConfig& config) noexcept;

  /**
   * @brief Computes the next (linear_x, angular_z) command to track `path` from `robot_pose`.
   *
   * @param robot_pose Current planar robot pose (x, y, theta) in the path's frame.
   * @param path Ordered list of 2D waypoints from start to goal.
   * @return Regulated velocity command and goal-reached flag.
   */
  [[nodiscard]] VelocityCommand compute(const math::Pose2D& robot_pose,
                                        const std::vector<math::Point2D>& path) const noexcept;

  /// @brief Returns the sanitized Pure Pursuit configuration.
  [[nodiscard]] const PurePursuitConfig& config() const noexcept { return config_; }

 private:
  /// @brief Selects the first forward waypoint at least `lookahead_distance` from `robot_pos`.
  [[nodiscard]] math::Point2D find_lookahead_point(
      const math::Point2D& robot_pos, const std::vector<math::Point2D>& path) const noexcept;

  PurePursuitConfig config_{};
};

}  // namespace apex::control

#endif  // APEX_CORE_CONTROL_PURE_PURSUIT_HPP_
