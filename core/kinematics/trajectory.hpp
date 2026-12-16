/**
 * @file trajectory.hpp
 * @brief C^2-continuous multi-DOF quintic polynomial joint-space trajectory generator.
 *
 * Generates smooth minimum-jerk-style joint trajectories q(t), v(t), a(t) satisfying
 * exact position, velocity, and acceleration boundary conditions at t = 0 and t = T.
 */

#ifndef APEX_CORE_KINEMATICS_TRAJECTORY_HPP_
#define APEX_CORE_KINEMATICS_TRAJECTORY_HPP_

#include <Eigen/Core>
#include <array>
#include <cstddef>
#include <vector>

namespace apex::kinematics {

/**
 * @brief Joint-space kinematic state sampled at timestamp `time` [s].
 */
struct TrajectoryPoint {
  double time{0.0};                ///< Sample timestamp t in [0, duration] [s].
  Eigen::VectorXd position{};      ///< Joint positions q(t) [rad or m].
  Eigen::VectorXd velocity{};      ///< Joint velocities q_dot(t) [rad/s or m/s].
  Eigen::VectorXd acceleration{};  ///< Joint accelerations q_ddot(t) [rad/s^2 or m/s^2].
};

/**
 * @brief Multi-DOF 5th-order (quintic) polynomial trajectory segment over [0, T].
 */
class QuinticTrajectory {
 public:
  /**
   * @brief Constructs a general quintic segment from (q0, v0, a0) to (qf, vf, af) over `duration`.
   *
   * Throws std::invalid_argument if `duration <= 0.0`, `q0.size() == 0`, or vector sizes mismatch.
   */
  QuinticTrajectory(const Eigen::VectorXd& q0, const Eigen::VectorXd& v0, const Eigen::VectorXd& a0,
                    const Eigen::VectorXd& qf, const Eigen::VectorXd& vf, const Eigen::VectorXd& af,
                    double duration);

  /**
   * @brief Convenience constructor for a rest-to-rest (minimum-jerk) motion (v0=a0=vf=af=0).
   */
  QuinticTrajectory(const Eigen::VectorXd& q0, const Eigen::VectorXd& qf, double duration);

  /// @brief Returns total trajectory duration T [s].
  [[nodiscard]] double duration() const noexcept { return duration_; }

  /// @brief Returns number of actuated joints (DOF).
  [[nodiscard]] std::size_t dof() const noexcept { return coeffs_.size(); }

  /**
   * @brief Evaluates position, velocity, and acceleration at time `t` (clamped to [0, duration]).
   */
  [[nodiscard]] TrajectoryPoint sample(double t) const;

  /**
   * @brief Samples the entire trajectory uniformly at time step `dt` [s], always ending at T.
   *
   * Throws std::invalid_argument if `dt <= 0.0`.
   */
  [[nodiscard]] std::vector<TrajectoryPoint> sample_uniform(double dt) const;

 private:
  // Polynomial coefficients [c0, c1, c2, c3, c4, c5] per joint:
  //   q(t) = c0 + c1*t + c2*t^2 + c3*t^3 + c4*t^4 + c5*t^5
  std::vector<std::array<double, 6>> coeffs_;
  double duration_{1.0};
};

}  // namespace apex::kinematics

#endif  // APEX_CORE_KINEMATICS_TRAJECTORY_HPP_
