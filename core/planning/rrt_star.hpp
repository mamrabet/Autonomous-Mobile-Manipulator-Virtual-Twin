/**
 * @file rrt_star.hpp
 * @brief N-dimensional asymptotically optimal RRT* sampling-based motion planner.
 *
 * Designed for high-DOF joint-space arm planning (e.g., 6-DOF UR5e C-space) where
 * grid-based A* suffers from the Curse of Dimensionality. Supports goal biasing,
 * best-parent selection, subtree rewiring, and deterministic seeded RNG.
 */

#ifndef APEX_CORE_PLANNING_RRT_STAR_HPP_
#define APEX_CORE_PLANNING_RRT_STAR_HPP_

#include <Eigen/Core>
#include <cstdint>
#include <functional>
#include <optional>
#include <vector>

namespace apex::planning {

/// @brief Collision-checking predicate returning true if configuration `q` is collision-free.
using StateValidityFn = std::function<bool(const Eigen::VectorXd&)>;

/**
 * @brief Configuration parameters for RrtStarPlanner.
 */
struct RrtStarConfig {
  int max_iterations{1500};           ///< Number of random tree expansion iterations.
  double step_size{0.35};             ///< Maximum extension step eta per iteration [rad or m].
  double rewire_radius{0.75};         ///< Neighborhood ball radius r for best-parent & rewiring.
  double goal_tolerance{0.25};        ///< Distance threshold within which a node connects to goal.
  double goal_bias{0.10};             ///< Probability p_goal in [0, 1] of sampling goal directly.
  double collision_check_step{0.05};  ///< Interpolation step along edges for collision checking.
  std::uint64_t seed{42};             ///< Deterministic PRNG seed for reproducible planning.
};

/**
 * @brief Asymptotically optimal RRT* motion planner in continuous N-dimensional C-space.
 */
class RrtStarPlanner {
 public:
  /// @brief Constructs an RRT* planner with sanitized configuration bounds.
  explicit RrtStarPlanner(const RrtStarConfig& config = RrtStarConfig{}) noexcept;

  /**
   * @brief Plans a collision-free path in [lower_bounds, upper_bounds] from `start` to `goal`.
   *
   * @param start Initial configuration q_start in R^n.
   * @param goal Target configuration q_goal in R^n.
   * @param lower_bounds Element-wise lower sampling bounds q_min.
   * @param upper_bounds Element-wise upper sampling bounds q_max.
   * @param is_valid Collision-checking predicate returning true for valid configurations.
   * @return Ordered list of collision-free waypoints from start to goal, or std::nullopt.
   */
  [[nodiscard]] std::optional<std::vector<Eigen::VectorXd>> plan(
      const Eigen::VectorXd& start, const Eigen::VectorXd& goal,
      const Eigen::VectorXd& lower_bounds, const Eigen::VectorXd& upper_bounds,
      const StateValidityFn& is_valid) const;

  /**
   * @brief Checks whether every interpolated point along segment [a, b] satisfies `is_valid`.
   */
  [[nodiscard]] bool is_segment_valid(const Eigen::VectorXd& a, const Eigen::VectorXd& b,
                                      const StateValidityFn& is_valid) const;

  /**
   * @brief Greedily removes redundant intermediate waypoints while keeping every edge
   * collision-free.
   */
  [[nodiscard]] std::vector<Eigen::VectorXd> shortcut_path(const std::vector<Eigen::VectorXd>& path,
                                                           const StateValidityFn& is_valid) const;

  /// @brief Returns the sanitized planner configuration.
  [[nodiscard]] const RrtStarConfig& config() const noexcept { return config_; }

 private:
  RrtStarConfig config_{};
};

}  // namespace apex::planning

#endif  // APEX_CORE_PLANNING_RRT_STAR_HPP_
