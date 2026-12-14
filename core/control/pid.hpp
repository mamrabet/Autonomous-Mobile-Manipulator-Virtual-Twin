/**
 * @file pid.hpp
 * @brief Discrete-time PID controller with anti-windup clamping and derivative filtering.
 *
 * Reusable across heading alignment, velocity tracking, and fine docking control.
 */

#ifndef APEX_CORE_CONTROL_PID_HPP_
#define APEX_CORE_CONTROL_PID_HPP_

#include <limits>

namespace apex::control {

/**
 * @brief Gains, output bounds, anti-windup limit, and derivative filter settings for PidController.
 */
struct PidConfig {
  double kp{0.0};                                                  ///< Proportional gain.
  double ki{0.0};                                                  ///< Integral gain.
  double kd{0.0};                                                  ///< Derivative gain.
  double output_min{-std::numeric_limits<double>::infinity()};     ///< Lower command clamp.
  double output_max{std::numeric_limits<double>::infinity()};      ///< Upper command clamp.
  double integral_limit{std::numeric_limits<double>::infinity()};  ///< Symmetric anti-windup clamp.
  double derivative_alpha{1.0};  ///< Exponential smoothing factor in [0, 1] (1.0 = raw derivative).
};

/**
 * @brief Discrete-time PID controller with startup derivative guard and anti-windup clamping.
 */
class PidController {
 public:
  /**
   * @brief Constructs a PID controller and sanitizes configuration bounds.
   *
   * Ensures `integral_limit >= 0`, `derivative_alpha` is in [0, 1], and `output_min <= output_max`.
   */
  explicit PidController(const PidConfig& config) noexcept;

  /**
   * @brief Computes the clamped control command for a given tracking `error` and step `dt` [s].
   *
   * Safely returns 0.0 without modifying internal state if `dt <= 0` or inputs are non-finite.
   * Skips the derivative term on the first valid tick after construction or `reset()` to prevent
   * startup derivative kick.
   *
   * @param error Tracking error (`setpoint - measurement`).
   * @param dt Elapsed time step in seconds (must be strictly positive and finite).
   * @return Clamped control output in [output_min, output_max].
   */
  [[nodiscard]] double compute(double error, double dt) noexcept;

  /// @brief Clears accumulated integral and derivative state (call when switching goals).
  void reset() noexcept;

  /// @brief Returns the sanitized controller configuration.
  [[nodiscard]] const PidConfig& config() const noexcept;

  /// @brief Returns the current accumulated (and anti-windup-clamped) integral term.
  [[nodiscard]] double integral() const noexcept;

 private:
  PidConfig config_{};
  double integral_{0.0};
  double prev_error_{0.0};
  double filtered_derivative_{0.0};
  bool has_prev_error_{false};
};

}  // namespace apex::control

#endif  // APEX_CORE_CONTROL_PID_HPP_
