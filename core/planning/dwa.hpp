/**
 * @file dwa.hpp
 * @brief Dynamic Window Approach (DWA) local obstacle-avoidance planner in velocity space.
 *
 * Implements Fox, Burgard & Thrun (1997): restricts differential-drive (v, omega)
 * candidates to the intersection of actuator limits V_s, acceleration-bounded
 * dynamic window V_d, and braking-safe admissible trajectories V_a, then selects
 * the rollout maximizing a normalized multi-objective score J(v, omega).
 */

#ifndef APEX_CORE_PLANNING_DWA_HPP_
#define APEX_CORE_PLANNING_DWA_HPP_

#include <vector>

#include "core/math/pose2d.hpp"

namespace apex::planning {

/**
 * @brief Kinematic, dynamic, sampling, safety, and objective-weight parameters for DwaPlanner.
 */
struct DwaConfig {
  // Actuator kinematic limits (V_s).
  double min_linear_vel{0.0};   ///< Minimum forward velocity v_min [m/s].
  double max_linear_vel{0.6};   ///< Maximum forward velocity v_max [m/s].
  double max_angular_vel{1.2};  ///< Maximum |omega| [rad/s].

  // Dynamic acceleration / braking bounds (V_d and V_a).
  double max_linear_accel{1.0};   ///< Max linear acceleration & braking a_v [m/s^2].
  double max_angular_accel{2.0};  ///< Max angular acceleration a_w [rad/s^2].

  // Sampling & forward rollout parameters.
  double control_dt{0.05};   ///< Control cycle period Delta_t_ctrl [s] (20 Hz).
  double sim_dt{0.10};       ///< Rollout integration step delta_t [s].
  double predict_time{1.5};  ///< Rollout horizon T [s].
  int linear_samples{7};     ///< Number of linear velocity samples N_v across V_r.
  int angular_samples{15};   ///< Number of angular velocity samples N_w across V_r.

  // Safety & goal termination parameters.
  double robot_radius{0.35};       ///< Conservative collision disk radius r_robot [m].
  double max_clearance_dist{1.5};  ///< Saturation cap d_cap [m] for clearance score.
  double goal_tolerance{0.15};     ///< Stop cleanly within this radius [m] of goal.

  // Dimensionless multi-objective weights for J(v, omega).
  // Note: keep heading_weight moderate relative to velocity/goal progress so the robot
  // prefers deflecting around a head-on obstacle rather than braking to a local-minimum stop.
  double heading_weight{0.3};    ///< Weight w_h on endpoint heading alignment.
  double goal_dist_weight{1.5};  ///< Weight w_g on Euclidean goal progress.
  double clearance_weight{1.2};  ///< Weight w_c on saturated obstacle clearance.
  double velocity_weight{0.8};   ///< Weight w_v on forward velocity progress.
};

/**
 * @brief Differential-drive body velocity pair (v, omega).
 */
struct DwaVelocity {
  double linear_x{0.0};   ///< Forward linear velocity v [m/s].
  double angular_z{0.0};  ///< Yaw angular velocity omega [rad/s] (+CCW / left).
};

/**
 * @brief Output of one DWA planning cycle.
 */
struct DwaResult {
  DwaVelocity command{};                         ///< Optimal admissible velocity command.
  std::vector<math::Point2D> best_trajectory{};  ///< Predicted 2D rollout points for visualization.
  bool goal_reached{false};                      ///< True if within goal_tolerance of goal.
  bool feasible{false};  ///< False if every rollout collided (emergency stop).
};

/**
 * @brief Kinodynamic Dynamic Window Approach local obstacle-avoidance planner.
 */
class DwaPlanner {
 public:
  /// @brief Constructs a DWA planner and sanitizes all numeric configuration bounds.
  explicit DwaPlanner(const DwaConfig& config = DwaConfig{}) noexcept;

  /**
   * @brief Computes the highest-scoring admissible velocity command (v*, omega*).
   *
   * @param current_pose Current planar robot pose (x, y, theta) in the obstacle/goal frame.
   * @param current_vel Current measured body velocity (v_0, omega_0) for dynamic window V_d.
   * @param goal Target local 2D goal position g = (g_x, g_y) [m].
   * @param obstacles Live 2D obstacle points O (e.g., LiDAR scan hits) in the same frame.
   * @return Optimal velocity command, winning rollout trajectory, and feasibility/goal flags.
   */
  [[nodiscard]] DwaResult compute(const math::Pose2D& current_pose, const DwaVelocity& current_vel,
                                  const math::Point2D& goal,
                                  const std::vector<math::Point2D>& obstacles) const;

  /// @brief Returns the sanitized planner configuration.
  [[nodiscard]] const DwaConfig& config() const noexcept;

 private:
  DwaConfig config_{};
};

}  // namespace apex::planning

#endif  // APEX_CORE_PLANNING_DWA_HPP_
