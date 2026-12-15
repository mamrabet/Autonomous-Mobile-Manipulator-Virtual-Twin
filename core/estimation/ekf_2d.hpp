/**
 * @file ekf_2d.hpp
 * @brief 3-state planar Extended Kalman Filter (EKF) fusing wheel odometry and IMU/position
 * updates.
 *
 * Tracks the robot state vector x = [px, py, theta]^T in SE(2) alongside its
 * 3x3 covariance matrix P, using angle-wrapped innovations and Joseph-form
 * covariance updates for numerical stability.
 */

#ifndef APEX_CORE_ESTIMATION_EKF_2D_HPP_
#define APEX_CORE_ESTIMATION_EKF_2D_HPP_

#include <Eigen/Core>

#include "core/math/pose2d.hpp"

namespace apex::estimation {

/**
 * @brief Process noise densities and initial state variances for Ekf2D.
 */
struct Ekf2DConfig {
  double process_noise_x{1e-3};      ///< X-position process noise density [m^2/s].
  double process_noise_y{1e-3};      ///< Y-position process noise density [m^2/s].
  double process_noise_theta{1e-2};  ///< Heading process noise density [rad^2/s].
  double initial_var_x{1e-2};        ///< Initial X variance [m^2].
  double initial_var_y{1e-2};        ///< Initial Y variance [m^2].
  double initial_var_theta{1e-2};    ///< Initial yaw variance [rad^2].
};

/**
 * @brief Planar 2D Extended Kalman Filter for differential-drive mobile robots.
 */
class Ekf2D {
 public:
  /// @brief Constructs the filter with sanitized noise parameters and zero initial pose.
  explicit Ekf2D(const Ekf2DConfig& config = Ekf2DConfig{}) noexcept;

  /// @brief Resets the estimated pose to `initial_pose` and restores initial covariance P0.
  void reset(const math::Pose2D& initial_pose = math::Pose2D{}) noexcept;

  /**
   * @brief Prediction step: propagates state and covariance using wheel odometry (v, omega).
   *
   * Ignores calls with non-positive or non-finite `dt` or non-finite velocities.
   *
   * @param linear_vel Forward body velocity v [m/s].
   * @param angular_vel Yaw angular velocity omega [rad/s].
   * @param dt Elapsed time step [s].
   */
  void predict(double linear_vel, double angular_vel, double dt) noexcept;

  /**
   * @brief Measurement update: fuses an absolute heading measurement (e.g., IMU yaw).
   *
   * Computes an angle-wrapped innovation via shortest_angular_distance so +/-pi
   * branch cuts never corrupt the estimate. Ignores non-positive or non-finite variance.
   *
   * @param measured_yaw Measured heading [rad].
   * @param yaw_variance Measurement noise variance sigma_yaw^2 [rad^2] (must be > 0).
   */
  void update_yaw(double measured_yaw, double yaw_variance) noexcept;

  /**
   * @brief Measurement update: fuses a 2D position fix (e.g., landmark / AprilTag / AMCL).
   *
   * Ignores calls with non-positive or non-finite variance or non-finite coordinates.
   *
   * @param measured_x Measured X position [m].
   * @param measured_y Measured Y position [m].
   * @param position_variance Isotropic position variance sigma_p^2 [m^2] (must be > 0).
   */
  void update_position(double measured_x, double measured_y, double position_variance) noexcept;

  /// @brief Returns the current estimated planar pose (x, y, theta) with normalized heading.
  [[nodiscard]] math::Pose2D pose() const noexcept;

  /// @brief Returns the current 3x3 state covariance matrix P.
  [[nodiscard]] const Eigen::Matrix3d& covariance() const noexcept;

  /// @brief Returns the filter configuration.
  [[nodiscard]] const Ekf2DConfig& config() const noexcept;

 private:
  Ekf2DConfig config_{};
  Eigen::Vector3d state_{Eigen::Vector3d::Zero()};
  Eigen::Matrix3d cov_{Eigen::Matrix3d::Identity()};
};

}  // namespace apex::estimation

#endif  // APEX_CORE_ESTIMATION_EKF_2D_HPP_
