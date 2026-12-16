/**
 * @file ik_solver.hpp
 * @brief Damped Least Squares (Levenberg-Marquardt) numerical Inverse Kinematics solver.
 *
 * Solves T_0^{tcp}(q) = T_target iteratively via:
 *   dq = J^T * (J * J^T + lambda^2 * I_6)^(-1) * e
 * using Cholesky (LDLT) factorization so singularities never divide by zero.
 */

#ifndef APEX_CORE_KINEMATICS_IK_SOLVER_HPP_
#define APEX_CORE_KINEMATICS_IK_SOLVER_HPP_

#include <Eigen/Core>

#include "core/kinematics/kinematic_chain.hpp"
#include "core/math/transform3d.hpp"

namespace apex::kinematics {

/**
 * @brief Numerical tuning parameters for DlsIkSolver.
 */
struct IkConfig {
  int max_iterations{150};     ///< Maximum DLS Newton iterations before giving up.
  double pos_tolerance{1e-4};  ///< Position convergence threshold ||e_p|| [m] (0.1 mm).
  double rot_tolerance{1e-3};  ///< Orientation convergence threshold ||e_o|| [rad] (~0.06 deg).
  double damping{0.05};        ///< Levenberg-Marquardt damping factor lambda > 0.
  double max_step_norm{0.5};  ///< Maximum L2 joint update ||dq|| per iteration [rad] for stability.
};

/**
 * @brief Output of one Inverse Kinematics solve attempt.
 */
struct IkResult {
  Eigen::VectorXd joint_angles{};  ///< Final joint vector q [rad / m], clamped to joint limits.
  bool converged{false};           ///< True if both pos_error <= pos_tol and rot_error <= rot_tol.
  int iterations{0};               ///< Number of iterations executed.
  double position_error{0.0};      ///< Final ||e_p|| [m].
  double orientation_error{0.0};   ///< Final ||e_o|| [rad].
};

/**
 * @brief Computes the 6D task-space pose error e = [e_p; e_o] from `current` to `target` in {0}.
 *
 * - e_p = p_target - p_current [m]
 * - e_o = theta * u_hat [rad] extracted from shortest-arc delta_q = q_target * q_current^(-1).
 */
[[nodiscard]] Eigen::Matrix<double, 6, 1> compute_pose_error(
    const math::Transform3D& current, const math::Transform3D& target) noexcept;

/**
 * @brief Singularity-robust Damped Least Squares (DLS) Inverse Kinematics solver.
 */
class DlsIkSolver {
 public:
  /// @brief Constructs a DLS IK solver and sanitizes configuration bounds.
  explicit DlsIkSolver(const IkConfig& config = IkConfig{}) noexcept;

  /**
   * @brief Iteratively solves for joint angles q achieving `target_pose` starting from `initial_q`.
   *
   * Throws std::invalid_argument if `initial_q.size() != chain.dof()`.
   */
  [[nodiscard]] IkResult solve(const KinematicChain& chain, const math::Transform3D& target_pose,
                               const Eigen::VectorXd& initial_q) const;

  /// @brief Returns the sanitized solver configuration.
  [[nodiscard]] const IkConfig& config() const noexcept { return config_; }

 private:
  IkConfig config_{};
};

}  // namespace apex::kinematics

#endif  // APEX_CORE_KINEMATICS_IK_SOLVER_HPP_
