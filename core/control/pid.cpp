#include "core/control/pid.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace apex::control {

PidController::PidController(const PidConfig& config) noexcept : config_(config) {
  // Sanitize limits and smoothing factor alpha in [0, 1] so runtime compute() never throws.
  config_.integral_limit = std::abs(config_.integral_limit);
  config_.derivative_alpha = std::clamp(config_.derivative_alpha, 0.0, 1.0);
  if (config_.output_min > config_.output_max) {
    std::swap(config_.output_min, config_.output_max);
  }
}

double PidController::compute(double error, double dt) noexcept {
  // Reject non-positive time steps or NaN/Inf inputs safely without corrupting integrator state.
  if (dt <= 0.0 || !std::isfinite(dt) || !std::isfinite(error)) {
    return 0.0;
  }

  // Proportional response: immediate restoring effort proportional to current error.
  const double p_term = config_.kp * error;

  // Accumulate integral with symmetric anti-windup clamping.
  integral_ = std::clamp(integral_ + error * dt, -config_.integral_limit, config_.integral_limit);
  const double i_term = config_.ki * integral_;

  // Guard first tick against derivative kick and apply optional low-pass smoothing.
  double d_term = 0.0;
  if (has_prev_error_) {
    const double raw_deriv = (error - prev_error_) / dt;
    filtered_derivative_ = config_.derivative_alpha * raw_deriv +
                           (1.0 - config_.derivative_alpha) * filtered_derivative_;
    d_term = config_.kd * filtered_derivative_;
  }
  prev_error_ = error;
  has_prev_error_ = true;

  // Saturate total control output to actuator physical bounds [output_min, output_max].
  return std::clamp(p_term + i_term + d_term, config_.output_min, config_.output_max);
}

void PidController::reset() noexcept {
  integral_ = 0.0;
  prev_error_ = 0.0;
  filtered_derivative_ = 0.0;
  has_prev_error_ = false;
}

const PidConfig& PidController::config() const noexcept { return config_; }

double PidController::integral() const noexcept { return integral_; }

}  // namespace apex::control
