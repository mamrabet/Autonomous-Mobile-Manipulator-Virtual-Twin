#include "core/planning/dwa.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <numbers>
#include <utility>

#include "core/math/angles.hpp"

namespace apex::planning {

DwaPlanner::DwaPlanner(const DwaConfig& config) noexcept : config_(config) {
  if (config_.max_linear_vel < config_.min_linear_vel) {
    std::swap(config_.min_linear_vel, config_.max_linear_vel);
  }
  config_.max_angular_vel = std::max(0.0, config_.max_angular_vel);
  config_.max_linear_accel = std::max(1e-3, config_.max_linear_accel);
  config_.max_angular_accel = std::max(1e-3, config_.max_angular_accel);

  config_.control_dt = std::max(1e-3, config_.control_dt);
  config_.sim_dt = std::max(1e-3, config_.sim_dt);
  config_.predict_time = std::max(config_.sim_dt, config_.predict_time);

  config_.linear_samples = std::max(1, config_.linear_samples);
  config_.angular_samples = std::max(1, config_.angular_samples);

  config_.robot_radius = std::max(0.0, config_.robot_radius);
  config_.max_clearance_dist = std::max(1e-3, config_.max_clearance_dist);
  config_.goal_tolerance = std::max(0.0, config_.goal_tolerance);
}

DwaResult DwaPlanner::compute(const math::Pose2D& current_pose, const DwaVelocity& current_vel,
                              const math::Point2D& goal,
                              const std::vector<math::Point2D>& obstacles) const {
  // 1. Goal-reached check: stop cleanly if already within goal_tolerance.
  const double d_start = current_pose.position().distance_to(goal);
  if (d_start <= config_.goal_tolerance) {
    return DwaResult{DwaVelocity{0.0, 0.0}, {current_pose.position()}, true, true};
  }

  // 2. Dynamic window intersection V_r = V_s intersect V_d:
  //    Restrict candidate (v, omega) to actuator limits AND what is reachable in one control_dt.
  double v_min = std::max(config_.min_linear_vel,
                          current_vel.linear_x - config_.max_linear_accel * config_.control_dt);
  double v_max = std::min(config_.max_linear_vel,
                          current_vel.linear_x + config_.max_linear_accel * config_.control_dt);
  double w_min = std::max(-config_.max_angular_vel,
                          current_vel.angular_z - config_.max_angular_accel * config_.control_dt);
  double w_max = std::min(config_.max_angular_vel,
                          current_vel.angular_z + config_.max_angular_accel * config_.control_dt);

  // Guard against degenerate intervals if current_vel somehow exceeded V_s.
  if (v_min > v_max) {
    v_min = std::clamp(v_max, config_.min_linear_vel, config_.max_linear_vel);
    v_max = v_min;
  }
  if (w_min > w_max) {
    w_min = std::clamp(w_max, -config_.max_angular_vel, config_.max_angular_vel);
    w_max = w_min;
  }

  // Precompute rollout step count and goal-progress normalization scale.
  const int num_steps =
      std::max(1, static_cast<int>(std::ceil(config_.predict_time / config_.sim_dt - 1e-9)));
  const double progress_scale = std::max(config_.max_linear_vel * config_.predict_time, 1e-6);

  double best_score = -std::numeric_limits<double>::infinity();
  DwaVelocity best_cmd{};
  std::vector<math::Point2D> best_traj;
  bool found_feasible = false;

  std::vector<math::Point2D> traj;
  traj.reserve(static_cast<std::size_t>(num_steps));

  // 3. Discretize V_r into a linear_samples x angular_samples grid.
  for (int iv = 0; iv < config_.linear_samples; ++iv) {
    const double v =
        (config_.linear_samples == 1)
            ? 0.5 * (v_min + v_max)
            : v_min + (v_max - v_min) * (static_cast<double>(iv) /
                                         static_cast<double>(config_.linear_samples - 1));

    for (int iw = 0; iw < config_.angular_samples; ++iw) {
      const double omega =
          (config_.angular_samples == 1)
              ? 0.5 * (w_min + w_max)
              : w_min + (w_max - w_min) * (static_cast<double>(iw) /
                                           static_cast<double>(config_.angular_samples - 1));

      // 4a. Forward-simulate unicycle kinematics over horizon T using midpoint heading integration.
      traj.clear();
      math::Pose2D sim_pose = current_pose;
      double min_obs_dist =
          obstacles.empty() ? config_.max_clearance_dist : std::numeric_limits<double>::infinity();

      for (int step = 0; step < num_steps; ++step) {
        const double theta_mid = sim_pose.theta + 0.5 * omega * config_.sim_dt;
        sim_pose.x += v * std::cos(theta_mid) * config_.sim_dt;
        sim_pose.y += v * std::sin(theta_mid) * config_.sim_dt;
        sim_pose.theta = math::normalize_angle(sim_pose.theta + omega * config_.sim_dt);

        const math::Point2D pt = sim_pose.position();
        traj.push_back(pt);

        for (const math::Point2D& obs : obstacles) {
          min_obs_dist = std::min(min_obs_dist, pt.distance_to(obs));
        }
      }

      // 4b. Braking-safe admissibility filter (V_a):
      //     Ensure trajectory never intersects robot_radius AND leaves enough room to brake to 0.
      const double stop_dist = (v * v) / (2.0 * config_.max_linear_accel);
      if (min_obs_dist <= config_.robot_radius ||
          (v > 0.0 && min_obs_dist < config_.robot_radius + stop_dist)) {
        continue;
      }

      // 4c. Normalized multi-objective scoring J(v, omega):
      const double d_end = sim_pose.position().distance_to(goal);
      double heading_score = 1.0;
      if (d_end > 1e-9) {
        const double goal_bearing = std::atan2(goal.y - sim_pose.y, goal.x - sim_pose.x);
        const double heading_error =
            std::abs(math::shortest_angular_distance(sim_pose.theta, goal_bearing));
        heading_score = 1.0 - (heading_error / std::numbers::pi);
      }

      const double goal_progress = (d_start - d_end) / progress_scale;
      const double clearance_score =
          std::min(min_obs_dist, config_.max_clearance_dist) / config_.max_clearance_dist;
      const double velocity_score =
          (config_.max_linear_vel > 0.0) ? (v / config_.max_linear_vel) : 0.0;

      const double score =
          config_.heading_weight * heading_score + config_.goal_dist_weight * goal_progress +
          config_.clearance_weight * clearance_score + config_.velocity_weight * velocity_score;

      // 4d. Keep the highest-scoring admissible velocity command and rollout.
      if (!found_feasible || score > best_score) {
        best_score = score;
        best_cmd = DwaVelocity{v, omega};
        best_traj = traj;
        found_feasible = true;
      }
    }
  }

  // 5. Return optimal admissible command, or emergency stop if all candidates collided.
  if (found_feasible) {
    return DwaResult{best_cmd, std::move(best_traj), false, true};
  }
  return DwaResult{DwaVelocity{0.0, 0.0}, {}, false, false};
}

const DwaConfig& DwaPlanner::config() const noexcept { return config_; }

}  // namespace apex::planning
