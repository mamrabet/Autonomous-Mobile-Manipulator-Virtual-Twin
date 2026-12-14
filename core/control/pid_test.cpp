#include "core/control/pid.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

namespace apex::control {
namespace {

constexpr double kEps = 1e-9;

TEST(PidControllerTest, ProportionalOnlyAndOutputClamping) {
  PidConfig cfg;
  cfg.kp = 2.5;
  cfg.output_min = -4.0;
  cfg.output_max = 4.0;
  PidController pid(cfg);

  EXPECT_NEAR(pid.compute(1.0, 0.1), 2.5, kEps);
  EXPECT_NEAR(pid.compute(-1.0, 0.1), -2.5, kEps);
  EXPECT_NEAR(pid.compute(10.0, 0.1), 4.0, kEps);
  EXPECT_NEAR(pid.compute(-10.0, 0.1), -4.0, kEps);
}

TEST(PidControllerTest, FirstTickHasNoDerivativeKickAndSecondTickDamps) {
  PidConfig cfg;
  cfg.kp = 2.0;
  cfg.kd = 0.5;
  PidController pid(cfg);

  // First tick: error = 10.0 -> no derivative spike, only P = 2.0 * 10.0 = 20.0.
  EXPECT_NEAR(pid.compute(10.0, 0.1), 20.0, kEps);

  // Second tick: error drops from 10.0 to 8.0 over 0.1 s -> d_err/dt = -20.0.
  // Expected: P (2.0 * 8.0 = 16.0) + D (0.5 * -20.0 = -10.0) = 6.0.
  EXPECT_NEAR(pid.compute(8.0, 0.1), 6.0, kEps);
}

TEST(PidControllerTest, DerivativeLowPassFilterSmoothsSpike) {
  PidConfig cfg;
  cfg.kd = 1.0;
  cfg.derivative_alpha = 0.5;
  PidController pid(cfg);

  // Tick 1: initializes prev_error_ = 0.0, filtered_derivative_ = 0.0.
  EXPECT_NEAR(pid.compute(0.0, 0.1), 0.0, kEps);
  // Tick 2: raw_deriv = (1.0 - 0.0) / 0.1 = 10.0 -> filtered = 0.5 * 10.0 + 0.5 * 0.0 = 5.0.
  EXPECT_NEAR(pid.compute(1.0, 0.1), 5.0, kEps);
  // Tick 3: error holds steady (raw_deriv = 0.0) -> filtered decays to 0.5 * 0 + 0.5 * 5.0 = 2.5.
  EXPECT_NEAR(pid.compute(1.0, 0.1), 2.5, kEps);
}

TEST(PidControllerTest, AntiWindupClampsIntegralAndResetClearsState) {
  PidConfig cfg;
  cfg.kp = 0.0;
  cfg.ki = 2.0;
  cfg.kd = 1.0;
  cfg.integral_limit = 3.0;
  PidController pid(cfg);

  for (int i = 0; i < 100; ++i) {
    (void)pid.compute(10.0, 0.1);
  }
  EXPECT_NEAR(pid.integral(), 3.0, kEps);
  EXPECT_NEAR(pid.compute(10.0, 0.1), 6.0, kEps);  // ki * clamped_integral = 2.0 * 3.0.

  // Reset must clear integral and re-arm the first-tick derivative guard.
  pid.reset();
  EXPECT_NEAR(pid.integral(), 0.0, kEps);
  // First tick after reset with error = 5.0, dt = 0.1 -> only I (2.0 * 0.5 = 1.0), no D kick.
  EXPECT_NEAR(pid.compute(5.0, 0.1), 1.0, kEps);
}

TEST(PidControllerTest, InvalidInputsAndSanitizedConfigAreSafe) {
  PidConfig cfg;
  cfg.kp = 1.0;
  cfg.ki = 1.0;
  cfg.output_min = 5.0;  // Intentionally inverted; constructor must swap.
  cfg.output_max = -5.0;
  cfg.integral_limit = -2.0;
  cfg.derivative_alpha = 2.5;
  PidController pid(cfg);

  EXPECT_DOUBLE_EQ(pid.config().output_min, -5.0);
  EXPECT_DOUBLE_EQ(pid.config().output_max, 5.0);
  EXPECT_DOUBLE_EQ(pid.config().integral_limit, 2.0);
  EXPECT_DOUBLE_EQ(pid.config().derivative_alpha, 1.0);

  // Bad dt or non-finite inputs must return 0.0 without altering internal state.
  EXPECT_DOUBLE_EQ(pid.compute(1.0, 0.0), 0.0);
  EXPECT_DOUBLE_EQ(pid.compute(1.0, -0.05), 0.0);
  EXPECT_DOUBLE_EQ(pid.compute(std::numeric_limits<double>::quiet_NaN(), 0.1), 0.0);
  EXPECT_DOUBLE_EQ(pid.compute(1.0, std::numeric_limits<double>::infinity()), 0.0);
  EXPECT_DOUBLE_EQ(pid.integral(), 0.0);
}

TEST(PidControllerTest, ClosedLoopConvergesUnderConstantSlopeDisturbance) {
  PidConfig cfg;
  cfg.kp = 5.0;
  cfg.ki = 1.2;
  cfg.kd = 3.2;
  cfg.output_min = -12.0;
  cfg.output_max = 12.0;
  cfg.integral_limit = 5.0;
  PidController pid(cfg);

  constexpr double kTarget = 1.0;
  constexpr double kDt = 0.02;
  constexpr double kSlopeDisturbance = 0.7;
  constexpr double kDamping = 0.6;

  double pos = 0.0;
  double vel = 0.0;
  double max_pos = 0.0;

  for (int step = 0; step < 500; ++step) {
    const double u = pid.compute(kTarget - pos, kDt);
    const double acc = u - kDamping * vel - kSlopeDisturbance;
    vel += acc * kDt;
    pos += vel * kDt;
    if (pos > max_pos) {
      max_pos = pos;
    }
  }

  // Must converge accurately to 1.0 m despite constant disturbance, with minimal overshoot.
  EXPECT_NEAR(pos, kTarget, 0.01);
  EXPECT_LT(max_pos, 1.08);
}

}  // namespace
}  // namespace apex::control
