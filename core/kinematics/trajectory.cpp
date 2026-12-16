#include "core/kinematics/trajectory.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace apex::kinematics {

QuinticTrajectory::QuinticTrajectory(const Eigen::VectorXd& q0, const Eigen::VectorXd& v0,
                                     const Eigen::VectorXd& a0, const Eigen::VectorXd& qf,
                                     const Eigen::VectorXd& vf, const Eigen::VectorXd& af,
                                     double duration)
    : duration_(duration) {
  if (duration <= 0.0 || !std::isfinite(duration)) {
    throw std::invalid_argument(
        "QuinticTrajectory: duration must be strictly positive and finite.");
  }
  const Eigen::Index n = q0.size();
  if (n == 0) {
    throw std::invalid_argument("QuinticTrajectory: joint vector must be non-empty.");
  }
  if (v0.size() != n || a0.size() != n || qf.size() != n || vf.size() != n || af.size() != n) {
    throw std::invalid_argument(
        "QuinticTrajectory: all boundary vectors must have identical size.");
  }

  // Precompute powers of T for the O(1) closed-form quintic boundary solver.
  const double T = duration;
  const double T2 = T * T;
  const double T3 = T2 * T;
  const double T4 = T3 * T;
  const double T5 = T4 * T;

  coeffs_.resize(static_cast<std::size_t>(n));
  // Solve independent 5th-order polynomial coefficients [c0..c5] for each joint.
  for (Eigen::Index i = 0; i < n; ++i) {
    const double c0 = q0(i);
    const double c1 = v0(i);
    const double c2 = 0.5 * a0(i);

    // Residual boundary errors at t = T relative to the quadratic baseline c0 + c1*t + c2*t^2.
    const double dq = qf(i) - (c0 + c1 * T + c2 * T2);
    const double dv = vf(i) - (c1 + 2.0 * c2 * T);
    const double da = af(i) - 2.0 * c2;

    // Closed-form exact solution of the 3x3 boundary-value linear system.
    const double c3 = (20.0 * dq - 8.0 * T * dv + T2 * da) / (2.0 * T3);
    const double c4 = (-30.0 * dq + 14.0 * T * dv - 2.0 * T2 * da) / (2.0 * T4);
    const double c5 = (12.0 * dq - 6.0 * T * dv + T2 * da) / (2.0 * T5);

    coeffs_[static_cast<std::size_t>(i)] = {c0, c1, c2, c3, c4, c5};
  }
}

QuinticTrajectory::QuinticTrajectory(const Eigen::VectorXd& q0, const Eigen::VectorXd& qf,
                                     double duration)
    : QuinticTrajectory(q0, Eigen::VectorXd::Zero(q0.size()), Eigen::VectorXd::Zero(q0.size()), qf,
                        Eigen::VectorXd::Zero(qf.size()), Eigen::VectorXd::Zero(qf.size()),
                        duration) {}

TrajectoryPoint QuinticTrajectory::sample(double t) const {
  // Clamp query time cleanly into [0, T] so boundary queries never extrapolate wildly.
  const double tc = std::clamp(t, 0.0, duration_);
  const double t2 = tc * tc;
  const double t3 = t2 * tc;
  const double t4 = t3 * tc;
  const double t5 = t4 * tc;

  const auto n = static_cast<Eigen::Index>(coeffs_.size());
  TrajectoryPoint pt;
  pt.time = tc;
  pt.position = Eigen::VectorXd(n);
  pt.velocity = Eigen::VectorXd(n);
  pt.acceleration = Eigen::VectorXd(n);

  // Evaluate q(t), dq/dt, and d^2q/dt^2 analytically per joint.
  for (Eigen::Index i = 0; i < n; ++i) {
    const auto& c = coeffs_[static_cast<std::size_t>(i)];
    pt.position(i) = c[0] + c[1] * tc + c[2] * t2 + c[3] * t3 + c[4] * t4 + c[5] * t5;
    pt.velocity(i) = c[1] + 2.0 * c[2] * tc + 3.0 * c[3] * t2 + 4.0 * c[4] * t3 + 5.0 * c[5] * t4;
    pt.acceleration(i) = 2.0 * c[2] + 6.0 * c[3] * tc + 12.0 * c[4] * t2 + 20.0 * c[5] * t3;
  }
  return pt;
}

std::vector<TrajectoryPoint> QuinticTrajectory::sample_uniform(double dt) const {
  if (dt <= 0.0 || !std::isfinite(dt)) {
    throw std::invalid_argument("QuinticTrajectory::sample_uniform: dt must be strictly positive.");
  }

  const int steps = std::max(1, static_cast<int>(std::ceil(duration_ / dt - 1e-9)));
  std::vector<TrajectoryPoint> points;
  points.reserve(static_cast<std::size_t>(steps) + 1);

  // Always append the exact terminal sample at t = duration_ regardless of dt divisibility.
  for (int k = 0; k < steps; ++k) {
    points.push_back(sample(static_cast<double>(k) * dt));
  }
  points.push_back(sample(duration_));
  return points;
}

}  // namespace apex::kinematics
