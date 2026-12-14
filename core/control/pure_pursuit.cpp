// =============================================================================
// File: core/control/pure_pursuit.cpp
// =============================================================================
//
// PURPOSE:
//   Implement `apex::control::PurePursuitController` declared in
//   "core/control/pure_pursuit.hpp".
//
// INCLUDES HINT:
//   1. "core/control/pure_pursuit.hpp"
//   2. <algorithm>
//   3. <cmath>
//   4. <cstddef>
//   5. "core/math/transform2d.hpp"
//
// =============================================================================
// STEP-BY-STEP IMPLEMENTATION HINTS
// =============================================================================
//
// 1. Constructor PurePursuitController(const PurePursuitConfig& config) noexcept:
//    - Store config_, clamping lookahead_distance >= 0.05, max_angular_velocity >= 0.0,
//      goal_tolerance >= 0.0 so bad configs can never cause division by zero.
//
// 2. find_lookahead_point(robot_pos, path):
//    - Step A: Find index `closest_idx` of the waypoint in `path` closest to `robot_pos`
//      (using `robot_pos.distance_to(path[i])`).
//    - Step B: Starting from `i = closest_idx` forward to `path.size() - 1`,
//      return the FIRST waypoint where `robot_pos.distance_to(path[i]) >= config_.lookahead_distance`.
//    - Step C: If no waypoint is that far away (we are near the end of the path!),
//      return `path.back()` (the final goal!).
//
// 3. compute(robot_pose, path):
//    - Guard 1: If `path.empty()`, return `VelocityCommand{0.0, 0.0, true}`.
//    - Guard 2: Check goal reached! If `robot_pose.position().distance_to(path.back()) <= config_.goal_tolerance`,
//      return `VelocityCommand{0.0, 0.0, true}`.
//    - Find carrot in world frame:
//        const math::Point2D target_world = find_lookahead_point(robot_pose.position(), path);
//    - Transform carrot into robot's local frame (YOUR Phase 1 SE(2) math in action!):
//        const math::Point2D local_target =
//            math::Transform2D::from_pose(robot_pose).inverse() * target_world;
//    - Compute squared distance `dist_sq = local_target.x * local_target.x + local_target.y * local_target.y`.
//      If `dist_sq <= 1e-12`, return `VelocityCommand{0.0, 0.0, false}`.
//    - Edge case — Carrot is BEHIND the robot (`local_target.x <= 0.0`):
//      Turn in place toward the carrot:
//        double turn_dir = (local_target.y >= 0.0) ? 1.0 : -1.0;
//        return VelocityCommand{0.0, turn_dir * config_.max_angular_velocity, false};
//    - Pure Pursuit curvature formula (Pythagorean theorem!):
//        const double curvature = (2.0 * local_target.y) / dist_sq;
//    - Regulated forward speed (slow down gently on tight turns so robot stays smooth):
//        double linear_v = config_.linear_velocity / (1.0 + std::abs(curvature));
//        linear_v = std::clamp(linear_v, config_.min_linear_velocity, config_.linear_velocity);
//    - Angular velocity clamped safely to [-max_angular_velocity, +max_angular_velocity]:
//        const double angular_w = std::clamp(
//            linear_v * curvature, -config_.max_angular_velocity, config_.max_angular_velocity);
//    - Return `VelocityCommand{linear_v, angular_w, false}`.
// =============================================================================
