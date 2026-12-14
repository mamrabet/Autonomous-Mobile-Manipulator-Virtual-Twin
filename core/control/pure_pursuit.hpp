// =============================================================================
// File: core/control/pure_pursuit.hpp
// =============================================================================
//
// ROBOTICS CONTEXT — PURE PURSUIT PATH FOLLOWER:
//   Pure Pursuit steers a differential-drive robot along a sequence of 2D
//   waypoints by chasing a "lookahead point" (a carrot on a stick) located
//   `lookahead_distance` meters ahead along the path.
//
//   High-school geometry derivation (Pythagorean theorem on a turning circle):
//     1. Transform the lookahead point into the robot's local frame (using //core/math!):
//          local_target = Transform2D::from_pose(robot_pose).inverse() * carrot_world
//     2. A circle tangent to the robot's +X nose passing through (x_L, y_L) has:
//          curvature kappa = 1 / R = (2 * y_L) / (x_L^2 + y_L^2)
//     3. Turning rate to trace that circle at linear speed v:
//          omega = v * kappa
//
// C++20 & INDUSTRIAL STYLE REQUIREMENTS:
//   - Include guard: APEX_CORE_CONTROL_PURE_PURSUIT_HPP_
//   - Namespace: apex::control
//   - Includes: <vector>, "core/math/pose2d.hpp"
//   - Mark pure methods [[nodiscard]] and const noexcept.
//
// =============================================================================
// TYPES & CLASS DESIGN TO DEFINE
// =============================================================================
//
// 1. struct PurePursuitConfig
//    Fields (sensible defaults tuned for apex_moma's 0.70 m x 0.50 m base):
//      - double lookahead_distance{0.6};   // [m] how far ahead to place the "carrot"
//      - double linear_velocity{0.5};      // [m/s] nominal cruising speed
//      - double max_angular_velocity{1.2}; // [rad/s] safety clamp on |omega|
//      - double goal_tolerance{0.10};      // [m] stop when within this radius of final waypoint
//      - double min_linear_velocity{0.10}; // [m/s] floor speed when slowing down on tight curves
//
// 2. struct VelocityCommand
//    Fields:
//      - double linear_x{0.0};    // [m/s] forward velocity command (v)
//      - double angular_z{0.0};   // [rad/s] yaw rate command (omega)
//      - bool goal_reached{false};
//
// 3. class PurePursuitController
//    Public interface:
//      - explicit PurePursuitController(const PurePursuitConfig& config) noexcept;
//      - [[nodiscard]] VelocityCommand compute(
//            const math::Pose2D& robot_pose,
//            const std::vector<math::Point2D>& path) const noexcept;
//        Fulfills: Given the robot's current pose and a waypoint list, computes
//        (linear_x, angular_z, goal_reached).
//      - [[nodiscard]] const PurePursuitConfig& config() const noexcept;
//
//    Private helper (optional, makes code super readable & clean!):
//      - [[nodiscard]] math::Point2D find_lookahead_point(
//            const math::Point2D& robot_pos,
//            const std::vector<math::Point2D>& path) const noexcept;
//
//    Private members:
//      - PurePursuitConfig config_{};
// =============================================================================
