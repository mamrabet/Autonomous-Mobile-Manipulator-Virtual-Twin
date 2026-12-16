#include "core/kinematics/ik_solver.hpp"

#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>

namespace apex::kinematics {

Eigen::Matrix<double, 6, 1> compute_pose_error(const math::Transform3D& current,
                                               const math::Transform3D& target) noexcept {
  // 1. 3D Cartesian position error in base frame {0}.
  const math::Vec3D ep = target.translation() - current.translation();

  // 2. 3D shortest-arc axis-angle orientation error in base frame {0}:
  //    delta_q = q_target * q_current^(-1) maps current orientation to target orientation.
  const math::Quaternion dq = target.rotation() * current.rotation().inverse();
  double w = dq.w();
  double x = dq.x();
  double y = dq.y();
  double z = dq.z();

  // Quaternion double-cover guard: flip to positive scalar hemisphere so theta in [0, pi].
  if (w < 0.0) {
    w = -w;
    x = -x;
    y = -y;
    z = -z;
  }

  const double v_norm = std::hypot(x, y, z);
  math::Vec3D eo{0.0, 0.0, 0.0};
  if (v_norm > 1e-12) {
    const double theta = 2.0 * std::atan2(v_norm, w);
    const double scale = theta / v_norm;
    eo = math::Vec3D{x * scale, y * scale, z * scale};
  }

  Eigen::Matrix<double, 6, 1> error;
  error << ep.x, ep.y, ep.z, eo.x, eo.y, eo.z;
  return error;
}

DlsIkSolver::DlsIkSolver(const IkConfig& config) noexcept : config_(config) {
  config_.max_iterations = std::max(1, config_.max_iterations);
  config_.pos_tolerance = std::max(1e-9, config_.pos_tolerance);
  config_.rot_tolerance = std::max(1e-9, config_.rot_tolerance);
  config_.damping = std::max(1e-6, config_.damping);
  config_.max_step_norm = std::max(1e-4, config_.max_step_norm);
}

IkResult DlsIkSolver::solve(const KinematicChain& chain, const math::Transform3D& target_pose,
                            const Eigen::VectorXd& initial_q) const {
  if (static_cast<std::size_t>(initial_q.size()) != chain.dof()) {
    throw std::invalid_argument("DlsIkSolver::solve: initial_q size does not match chain DOF.");
  }

  Eigen::VectorXd q = chain.clamp_to_limits(initial_q);
  const Eigen::Matrix<double, 6, 6> damping_mat =
      (config_.damping * config_.damping) * Eigen::Matrix<double, 6, 6>::Identity();

  for (int iter = 0; iter < config_.max_iterations; ++iter) {
    const math::Transform3D current_pose = chain.forward_kinematics(q);
    const Eigen::Matrix<double, 6, 1> error = compute_pose_error(current_pose, target_pose);
    const double pos_err = error.head<3>().norm();
    const double rot_err = error.tail<3>().norm();

    if (pos_err <= config_.pos_tolerance && rot_err <= config_.rot_tolerance) {
      return IkResult{q, true, iter, pos_err, rot_err};
    }

    // Damped Least Squares (Levenberg-Marquardt) step:
    //   (J * J^T + lambda^2 * I_6) * y = e,   dq = J^T * y.
    const Eigen::Matrix<double, 6, Eigen::Dynamic> J = chain.compute_jacobian(q);
    const Eigen::Matrix<double, 6, 6> normal_mat = J * J.transpose() + damping_mat;
    const Eigen::Matrix<double, 6, 1> y = normal_mat.ldlt().solve(error);
    Eigen::VectorXd dq = J.transpose() * y;

    // Cap step norm for smooth convergence far from the target.
    const double step_norm = dq.norm();
    if (step_norm > config_.max_step_norm) {
      dq *= (config_.max_step_norm / step_norm);
    }

    q = chain.clamp_to_limits(q + dq);
  }

  // Evaluate final residual error after max_iterations.
  const math::Transform3D final_pose = chain.forward_kinematics(q);
  const Eigen::Matrix<double, 6, 1> final_error = compute_pose_error(final_pose, target_pose);
  const double pos_err = final_error.head<3>().norm();
  const double rot_err = final_error.tail<3>().norm();
  const bool converged = (pos_err <= config_.pos_tolerance && rot_err <= config_.rot_tolerance);

  return IkResult{q, converged, config_.max_iterations, pos_err, rot_err};
}

}  // namespace apex::kinematics
