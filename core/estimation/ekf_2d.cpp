#include "core/estimation/ekf_2d.hpp"

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>

#include "core/math/angles.hpp"

namespace apex::estimation {

Ekf2D::Ekf2D(const Ekf2DConfig& config) noexcept : config_(config) {
  // Guard against negative variances before initializing P0.
  config_.process_noise_x = std::max(config_.process_noise_x, 0.0);
  config_.process_noise_y = std::max(config_.process_noise_y, 0.0);
  config_.process_noise_theta = std::max(config_.process_noise_theta, 0.0);
  config_.initial_var_x = std::max(config_.initial_var_x, 0.0);
  config_.initial_var_y = std::max(config_.initial_var_y, 0.0);
  config_.initial_var_theta = std::max(config_.initial_var_theta, 0.0);
  reset();
}

void Ekf2D::reset(const math::Pose2D& initial_pose) noexcept {
  state_ =
      Eigen::Vector3d(initial_pose.x, initial_pose.y, math::normalize_angle(initial_pose.theta));
  cov_ = Eigen::Vector3d(config_.initial_var_x, config_.initial_var_y, config_.initial_var_theta)
             .asDiagonal();
}

void Ekf2D::predict(double linear_vel, double angular_vel, double dt) noexcept {
  if (dt <= 0.0 || !std::isfinite(dt) || !std::isfinite(linear_vel) ||
      !std::isfinite(angular_vel)) {
    return;
  }

  // Midpoint (Runge-Kutta 2) unicycle integration reduces discretization bias on arcs.
  const double theta_mid = state_(2) + 0.5 * angular_vel * dt;
  const double cos_mid = std::cos(theta_mid);
  const double sin_mid = std::sin(theta_mid);

  state_(0) += linear_vel * cos_mid * dt;
  state_(1) += linear_vel * sin_mid * dt;
  state_(2) = math::normalize_angle(state_(2) + angular_vel * dt);

  // Linearized motion Jacobian F = df/dx evaluated at midpoint heading, and discrete process Q.
  Eigen::Matrix3d F = Eigen::Matrix3d::Identity();
  F(0, 2) = -linear_vel * sin_mid * dt;
  F(1, 2) = linear_vel * cos_mid * dt;
  Eigen::Matrix3d Q = Eigen::Vector3d(config_.process_noise_x * dt, config_.process_noise_y * dt,
                                      config_.process_noise_theta * dt)
                          .asDiagonal();
  // Propagate state uncertainty: P_k|k-1 = F * P * F^T + Q.
  cov_ = F * cov_ * F.transpose() + Q;
}

void Ekf2D::update_yaw(double measured_yaw, double yaw_variance) noexcept {
  if (yaw_variance <= 0.0 || !std::isfinite(yaw_variance) || !std::isfinite(measured_yaw)) {
    return;
  }

  // Scalar yaw observation model H = [0, 0, 1] with branch-cut-safe innovation wrapping.
  const Eigen::RowVector3d H(0.0, 0.0, 1.0);
  const double innovation = math::shortest_angular_distance(state_(2), measured_yaw);
  const double S = (H * cov_ * H.transpose())(0, 0) + yaw_variance;
  Eigen::Matrix<double, 3, 1> K = (cov_ * H.transpose()) / S;

  state_ += K * innovation;
  state_(2) = math::normalize_angle(state_(2));

  // Joseph-form covariance update preserves symmetry and positive semi-definiteness numerically.
  const Eigen::Matrix3d i_kh = Eigen::Matrix3d::Identity() - K * H;
  cov_ = i_kh * cov_ * i_kh.transpose() + K * yaw_variance * K.transpose();
}

void Ekf2D::update_position(double measured_x, double measured_y,
                            double position_variance) noexcept {
  if (position_variance <= 0.0 || !std::isfinite(position_variance) || !std::isfinite(measured_x) ||
      !std::isfinite(measured_y)) {
    return;
  }
  // 2D Cartesian position observation model H = [I_2 | 0] for landmark / AMCL updates.
  Eigen::Matrix<double, 2, 3> H = Eigen::Matrix<double, 2, 3>::Zero();
  H(0, 0) = 1.0;
  H(1, 1) = 1.0;
  Eigen::Vector2d y = Eigen::Vector2d(measured_x - state_(0), measured_y - state_(1));
  Eigen::Matrix2d R = position_variance * Eigen::Matrix2d::Identity();
  Eigen::Matrix2d S = H * cov_ * H.transpose() + R;
  Eigen::Matrix<double, 3, 2> K = cov_ * H.transpose() * S.inverse();
  state_ += K * y;
  state_(2) = math::normalize_angle(state_(2));

  // Joseph-form update: P = (I - KH) P (I - KH)^T + K R K^T.
  const Eigen::Matrix3d i_kh = Eigen::Matrix3d::Identity() - K * H;
  cov_ = i_kh * cov_ * i_kh.transpose() + K * R * K.transpose();
}

math::Pose2D Ekf2D::pose() const noexcept { return math::Pose2D{state_(0), state_(1), state_(2)}; }

const Eigen::Matrix3d& Ekf2D::covariance() const noexcept { return cov_; }

const Ekf2DConfig& Ekf2D::config() const noexcept { return config_; }

}  // namespace apex::estimation
