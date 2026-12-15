#include "core/estimation/ekf_2d.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <numbers>

#include "core/math/angles.hpp"

namespace apex::estimation {
namespace {

constexpr double kPi = std::numbers::pi;
constexpr double kEps = 1e-6;

TEST(Ekf2DTest, PredictPropagatesPoseAndGrowsUncertainty) {
  Ekf2DConfig cfg;
  cfg.initial_var_x = 0.01;
  cfg.initial_var_y = 0.01;
  cfg.initial_var_theta = 0.01;
  cfg.process_noise_x = 0.02;
  cfg.process_noise_y = 0.02;
  cfg.process_noise_theta = 0.05;

  Ekf2D ekf(cfg);
  const double var_x_before = ekf.covariance()(0, 0);
  const double var_theta_before = ekf.covariance()(2, 2);

  // Drive straight along +X at 1.0 m/s for 2.0 s in 0.1 s steps.
  for (int i = 0; i < 20; ++i) {
    ekf.predict(1.0, 0.0, 0.1);
  }

  const math::Pose2D p = ekf.pose();
  EXPECT_NEAR(p.x, 2.0, kEps);
  EXPECT_NEAR(p.y, 0.0, kEps);
  EXPECT_NEAR(p.theta, 0.0, kEps);

  // Dead-reckoning without sensor updates must increase uncertainty.
  EXPECT_GT(ekf.covariance()(0, 0), var_x_before);
  EXPECT_GT(ekf.covariance()(2, 2), var_theta_before);
}

TEST(Ekf2DTest, YawUpdateTrustsSharperSensorAndShrinksCovariance) {
  Ekf2DConfig cfg;
  cfg.initial_var_theta = 0.25;  // Blurry prior: sigma = 0.5 rad.
  Ekf2D ekf(cfg);
  ekf.reset(math::Pose2D{0.0, 0.0, 0.0});

  // Sharp IMU measurement at +0.4 rad with sigma = 0.05 rad (var = 0.0025).
  // Expected Kalman gain K = 0.25 / (0.25 + 0.0025) = 0.9901 -> pulls estimate close to 0.4!
  const double var_before = ekf.covariance()(2, 2);
  ekf.update_yaw(0.4, 0.0025);

  const double expected_k = 0.25 / (0.25 + 0.0025);
  EXPECT_NEAR(ekf.pose().theta, expected_k * 0.4, kEps);
  EXPECT_LT(ekf.covariance()(2, 2), 0.0025);  // Fused variance is sharper than EITHER sensor!
  EXPECT_LT(ekf.covariance()(2, 2), var_before);
  // Covariance must remain symmetric.
  EXPECT_TRUE(ekf.covariance().isApprox(ekf.covariance().transpose(), 1e-12));
}

TEST(Ekf2DTest, YawUpdateHandlesPiMinusPiBranchCutCleanly) {
  Ekf2DConfig cfg;
  cfg.initial_var_theta = 0.1;
  Ekf2D ekf(cfg);
  ekf.reset(math::Pose2D{0.0, 0.0, math::deg_to_rad(175.0)});

  // Equal-variance IMU reads -175 deg -> midpoint across the branch cut MUST be +/-180 deg, NOT 0!
  ekf.update_yaw(math::deg_to_rad(-175.0), 0.1);
  EXPECT_NEAR(std::abs(math::shortest_angular_distance(ekf.pose().theta, kPi)), 0.0, kEps);
}

TEST(Ekf2DTest, PositionUpdateCorrectsDriftedPoseAndGuardsInvalidInputs) {
  Ekf2D ekf;
  ekf.reset(math::Pose2D{1.0, 2.0, 0.0});
  const double var_x_before = ekf.covariance()(0, 0);

  // Invalid inputs must be ignored safely without NaN corruption.
  ekf.predict(1.0, 0.0, 0.0);
  ekf.predict(1.0, 0.0, -0.1);
  ekf.update_yaw(std::numeric_limits<double>::quiet_NaN(), 0.01);
  ekf.update_yaw(0.5, -0.01);
  ekf.update_position(5.0, 5.0, 0.0);
  EXPECT_NEAR(ekf.pose().x, 1.0, kEps);
  EXPECT_NEAR(ekf.pose().y, 2.0, kEps);

  // Valid sharp position fix at (1.5, 2.5) pulls estimate strongly toward fix & shrinks variance.
  ekf.update_position(1.5, 2.5, 1e-4);
  EXPECT_NEAR(ekf.pose().x, 1.5, 0.02);
  EXPECT_NEAR(ekf.pose().y, 2.5, 0.02);
  EXPECT_LT(ekf.covariance()(0, 0), var_x_before);
}

TEST(Ekf2DTest, FusedEkfOutperformsSlippingWheelOdometry) {
  Ekf2DConfig cfg;
  cfg.process_noise_x = 1e-3;
  cfg.process_noise_y = 1e-3;
  cfg.process_noise_theta = 5e-2;  // High wheel-turn slip uncertainty -> trust IMU yaw!
  cfg.initial_var_x = 1e-4;
  cfg.initial_var_y = 1e-4;
  cfg.initial_var_theta = 1e-4;

  Ekf2D ekf(cfg);
  math::Pose2D truth{0.0, 0.0, 0.0};
  math::Pose2D raw_odom{0.0, 0.0, 0.0};

  constexpr double kDt = 0.05;
  constexpr double kLinearV = 0.5;
  constexpr double kTrueOmega = 0.25;
  constexpr double kSlipOmega = 0.31;  // Wheel slip introduces +24% angular bias!

  for (int step = 0; step < 200; ++step) {
    // Ground truth advances with true omega.
    const double truth_mid = truth.theta + 0.5 * kTrueOmega * kDt;
    truth.x += kLinearV * std::cos(truth_mid) * kDt;
    truth.y += kLinearV * std::sin(truth_mid) * kDt;
    truth.theta = math::normalize_angle(truth.theta + kTrueOmega * kDt);

    // Raw wheel odometry drifts due to wheel slip.
    const double odom_mid = raw_odom.theta + 0.5 * kSlipOmega * kDt;
    raw_odom.x += kLinearV * std::cos(odom_mid) * kDt;
    raw_odom.y += kLinearV * std::sin(odom_mid) * kDt;
    raw_odom.theta = math::normalize_angle(raw_odom.theta + kSlipOmega * kDt);

    // EKF predicts with slipping wheels, then corrects using unbiased noisy IMU yaw.
    ekf.predict(kLinearV, kSlipOmega, kDt);
    const double imu_noise = (step % 2 == 0) ? 0.008 : -0.008;
    const double imu_yaw = math::normalize_angle(truth.theta + imu_noise);
    ekf.update_yaw(imu_yaw, 0.01 * 0.01);
  }

  const double odom_pos_err = raw_odom.position().distance_to(truth.position());
  const double ekf_pos_err = ekf.pose().position().distance_to(truth.position());
  const double ekf_yaw_err =
      std::abs(math::shortest_angular_distance(ekf.pose().theta, truth.theta));

  EXPECT_GT(odom_pos_err, 0.5);
  EXPECT_LT(ekf_pos_err, 0.10);
  EXPECT_LT(ekf_yaw_err, 0.03);
}

}  // namespace
}  // namespace apex::estimation
