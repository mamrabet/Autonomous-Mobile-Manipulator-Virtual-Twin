/**
 * @file a_star.hpp
 * @brief Optimal 2D grid-based A* global path planner on an OccupancyGrid2D costmap.
 *
 * Supports 4- or 8-connected neighborhoods (Manhattan / Octile heuristics),
 * diagonal corner-cutting prevention, and soft obstacle-proximity traversal costs
 * so planned paths naturally stay centered in factory aisles.
 */

#ifndef APEX_CORE_PLANNING_A_STAR_HPP_
#define APEX_CORE_PLANNING_A_STAR_HPP_

#include <cstdint>
#include <optional>
#include <vector>

#include "core/math/pose2d.hpp"
#include "core/planning/occupancy_grid.hpp"

namespace apex::planning {

/**
 * @brief Configuration parameters for AStarPlanner.
 */
struct AStarConfig {
  bool allow_diagonal{true};                        ///< Use 8-connected grid (false = 4-connected).
  bool prevent_corner_cutting{true};                ///< Reject diagonal steps past corner walls.
  std::uint8_t obstacle_threshold{kInscribedCost};  ///< Cells with cost >= threshold are blocked.
  double traversal_cost_weight{0.05};               ///< Weight scaling soft cell costs into g(n).
};

/**
 * @brief Complete, optimal A* global path planner over 2D occupancy grids.
 */
class AStarPlanner {
 public:
  /// @brief Constructs an A* planner with sanitized configuration.
  explicit AStarPlanner(const AStarConfig& config = AStarConfig{}) noexcept;

  /**
   * @brief Plans a collision-free world-frame path from `start` to `goal` [m].
   *
   * @param grid Inflated 2D occupancy grid / costmap.
   * @param start Starting world position (x, y) [m].
   * @param goal Target world position (x, y) [m].
   * @return Ordered world-frame waypoints (cell centers), or std::nullopt if unreachable/invalid.
   */
  [[nodiscard]] std::optional<std::vector<math::Point2D>> plan(const OccupancyGrid2D& grid,
                                                               const math::Point2D& start,
                                                               const math::Point2D& goal) const;

  /**
   * @brief Core discrete grid-space A* search between integer grid cells.
   *
   * @param grid Inflated 2D occupancy grid / costmap.
   * @param start Starting grid cell (gx, gy).
   * @param goal Target grid cell (gx, gy).
   * @return Ordered cells from start to goal, or std::nullopt if out-of-bounds/blocked/unreachable.
   */
  [[nodiscard]] std::optional<std::vector<GridCell>> plan_cells(const OccupancyGrid2D& grid,
                                                                const GridCell& start,
                                                                const GridCell& goal) const;

  /// @brief Returns the planner configuration.
  [[nodiscard]] const AStarConfig& config() const noexcept;

 private:
  AStarConfig config_{};
};

}  // namespace apex::planning

#endif  // APEX_CORE_PLANNING_A_STAR_HPP_
