/**
 * @file occupancy_grid.hpp
 * @brief 2D uniform-resolution occupancy grid / costmap with C-space obstacle inflation.
 *
 * Follows ROS 2 nav2_costmap_2d conventions: row-major uint8_t cells where 0 is
 * free, 1..252 represent decaying proximity costs, 253 is inscribed obstacle,
 * 254 is lethal obstacle, and 255 is unknown space.
 */

#ifndef APEX_CORE_PLANNING_OCCUPANCY_GRID_HPP_
#define APEX_CORE_PLANNING_OCCUPANCY_GRID_HPP_

#include <cstdint>
#include <optional>
#include <vector>

#include "core/math/pose2d.hpp"

namespace apex::planning {

inline constexpr std::uint8_t kFreeCost = 0;
inline constexpr std::uint8_t kInscribedCost = 253;
inline constexpr std::uint8_t kLethalCost = 254;
inline constexpr std::uint8_t kUnknownCost = 255;

/**
 * @brief Discrete integer cell coordinates (gx, gy) on a 2D occupancy grid.
 */
struct GridCell {
  int x{0};
  int y{0};

  [[nodiscard]] constexpr bool operator==(const GridCell& other) const noexcept = default;
};

/**
 * @brief Uniform-resolution 2D occupancy grid / costmap stored in row-major order.
 */
class OccupancyGrid2D {
 public:
  /**
   * @brief Constructs a `width x height` grid filled with `fill_cost`.
   *
   * @param width Number of columns (>= 0).
   * @param height Number of rows (>= 0).
   * @param resolution Cell side length in meters (clamped >= 1e-6).
   * @param origin Continuous world coordinates of the bottom-left corner of cell (0, 0).
   * @param fill_cost Initial cost assigned to every cell.
   */
  OccupancyGrid2D(int width, int height, double resolution,
                  math::Point2D origin = math::Point2D{0.0, 0.0},
                  std::uint8_t fill_cost = kFreeCost);

  [[nodiscard]] int width() const noexcept { return width_; }
  [[nodiscard]] int height() const noexcept { return height_; }
  [[nodiscard]] double resolution() const noexcept { return resolution_; }
  [[nodiscard]] const math::Point2D& origin() const noexcept { return origin_; }
  [[nodiscard]] const std::vector<std::uint8_t>& data() const noexcept { return data_; }

  /// @brief Returns true if (gx, gy) lies inside [0, width) x [0, height).
  [[nodiscard]] bool in_bounds(int gx, int gy) const noexcept;

  /// @brief Overload accepting a GridCell.
  [[nodiscard]] bool in_bounds(const GridCell& cell) const noexcept {
    return in_bounds(cell.x, cell.y);
  }

  /// @brief Returns cell cost at (gx, gy), or kLethalCost if out of bounds.
  [[nodiscard]] std::uint8_t cost_at(int gx, int gy) const noexcept;

  /// @brief Overload accepting a GridCell.
  [[nodiscard]] std::uint8_t cost_at(const GridCell& cell) const noexcept {
    return cost_at(cell.x, cell.y);
  }

  /// @brief Sets the cost of cell (gx, gy); safely ignored if out of bounds.
  void set_cost(int gx, int gy, std::uint8_t cost) noexcept;

  /// @brief Returns true if (gx, gy) is out of bounds or has cost >= threshold.
  [[nodiscard]] bool is_occupied(int gx, int gy,
                                 std::uint8_t threshold = kInscribedCost) const noexcept;

  /// @brief Overload accepting a GridCell.
  [[nodiscard]] bool is_occupied(const GridCell& cell,
                                 std::uint8_t threshold = kInscribedCost) const noexcept {
    return is_occupied(cell.x, cell.y, threshold);
  }

  /**
   * @brief Converts continuous world coordinates (x, y) [m] to grid cell indices.
   *
   * Uses std::floor so negative offsets cleanly map out of bounds (returning std::nullopt).
   */
  [[nodiscard]] std::optional<GridCell> world_to_grid(const math::Point2D& pt) const noexcept;

  /**
   * @brief Converts grid cell indices to continuous world coordinates at the cell center.
   */
  [[nodiscard]] math::Point2D grid_to_world(const GridCell& cell) const noexcept;

  /**
   * @brief Returns a new grid with C-space obstacle inflation applied around all lethal cells.
   *
   * Cells within `inscribed_radius` [m] of any lethal cell (cost == kLethalCost) are marked
   * at least `kInscribedCost`. Cells between `inscribed_radius` and `inflation_radius` receive
   * an exponentially decaying soft cost `252 * exp(-cost_scaling_factor * (d - inscribed_radius))`.
   *
   * @param inscribed_radius Hard collision radius [m] (robot inscribed radius).
   * @param inflation_radius Outer soft-cost decay radius [m] (set <= inscribed_radius to disable).
   * @param cost_scaling_factor Exponential decay steepness k > 0.
   * @return Inflated copy of this occupancy grid.
   */
  [[nodiscard]] OccupancyGrid2D inflated(double inscribed_radius, double inflation_radius = 0.0,
                                         double cost_scaling_factor = 3.0) const;

 private:
  [[nodiscard]] std::size_t flat_index(int gx, int gy) const noexcept {
    return static_cast<std::size_t>(gy) * static_cast<std::size_t>(width_) +
           static_cast<std::size_t>(gx);
  }

  int width_{0};
  int height_{0};
  double resolution_{0.05};
  math::Point2D origin_{0.0, 0.0};
  std::vector<std::uint8_t> data_;
};

}  // namespace apex::planning

#endif  // APEX_CORE_PLANNING_OCCUPANCY_GRID_HPP_
