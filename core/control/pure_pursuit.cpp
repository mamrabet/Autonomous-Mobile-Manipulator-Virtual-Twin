#include "core/control/pure_pursuit.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>

#include "core/math/transform2d.hpp"

namespace apex::control {

namespace {
constexpr double kMinLookahead = 0.05;
constexpr double kDistSqEps = 1e-12;
}  // namespace

PurePursuitController::PurePursuitController(const PurePursuitConfig& config) noexcept
    : config_(config) {
  config_.lookahead_distance = std::max(config_.lookahead_distance, kMinLookahead);
  config_.linear_velocity = std::max(config_.linear_velocity, 0.0);
  config_.min_linear_velocity =
      std::clamp(config_.min_linear_velocity, 0.0, config_.linear_velocity);
  config_.max_angular_velocity = std::max(config_.max_angular_velocity, 0.0);
  config_.goal_tolerance = std::max(config_.goal_tolerance, 0.0);
}

math::Point2D PurePursuitController::find_lookahead_point(
    const math::Point2D& robot_pos, const std::vector<math::Point2D>& path) const noexcept {
  // 1. Find the closest waypoint so we always search forward along the path.
  std::size_t closest_idx = 0;
  double closest_dist = robot_pos.distance_to(path[0]);
  for (std::size_t i = 1; i < path.size(); ++i) {
    const double d = robot_pos.distance_to(path[i]);
    if (d < closest_dist) {
      closest_dist = d;
      closest_idx = i;
    }
  }

  // 2. Pick the first waypoint at or beyond the lookahead circle.
  for (std::size_t i = closest_idx; i < path.size(); ++i) {
    if (robot_pos.distance_to(path[i]) >= config_.lookahead_distance) {
      return path[i];
    }
  }

  // 3. Near the end of the path: aim directly at the final goal waypoint.
  return path.back();
}

VelocityCommand PurePursuitController::compute(
    const math::Pose2D& robot_pose, const std::vector<math::Point2D>& path) const noexcept {
  if (path.empty()) {
    return VelocityCommand{0.0, 0.0, true};
  }

  const math::Point2D robot_pos = robot_pose.position();
  if (robot_pos.distance_to(path.back()) <= config_.goal_tolerance) {
    return VelocityCommand{0.0, 0.0, true};
  }

  // Express the lookahead carrot in the robot's local frame (+X forward, +Y left).
  const math::Point2D target_world = find_lookahead_point(robot_pos, path);
  const math::Point2D local_target =
      math::Transform2D::from_pose(robot_pose).inverse() * target_world;

  const double dist_sq = local_target.x * local_target.x + local_target.y * local_target.y;
  if (dist_sq <= kDistSqEps) {
    return VelocityCommand{0.0, 0.0, false};
  }

  // If the lookahead point is behind the robot, rotate in place toward it first.
  if (local_target.x <= 0.0) {
    const double turn_dir = (local_target.y >= 0.0) ? 1.0 : -1.0;
    return VelocityCommand{0.0, turn_dir * config_.max_angular_velocity, false};
  }

  // Pure Pursuit turning-circle curvature: kappa = 1 / R = 2 * y_L / L^2.
  const double curvature = (2.0 * local_target.y) / dist_sq;

  // Curvature-regulated linear speed: slow down smoothly on sharp turns.
  const double linear_v = std::clamp(config_.linear_velocity / (1.0 + std::abs(curvature)),
                                     config_.min_linear_velocity, config_.linear_velocity);
  const double angular_w = std::clamp(linear_v * curvature, -config_.max_angular_velocity,
                                      config_.max_angular_velocity);

  return VelocityCommand{linear_v, angular_w, false};
}

}  // namespace apex::control
