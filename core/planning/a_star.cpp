#include "core/planning/a_star.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <functional>
#include <limits>
#include <numbers>
#include <queue>
#include <utility>
#include <vector>

namespace apex::planning {

namespace {

/**
 * @brief Admissible and consistent grid heuristic h(a, b).
 *
 * - 4-connected grid: Manhattan distance (|dx| + |dy|).
 * - 8-connected grid: Octile distance, the tightest admissible heuristic for unit
 *   cardinal moves (cost 1) and diagonal moves (cost sqrt(2)).
 */
[[nodiscard]] double heuristic(const GridCell& a, const GridCell& b, bool allow_diagonal) noexcept {
  const double dx = static_cast<double>(std::abs(a.x - b.x));
  const double dy = static_cast<double>(std::abs(a.y - b.y));
  if (!allow_diagonal) {
    return dx + dy;
  }
  return std::max(dx, dy) + (std::numbers::sqrt2 - 1.0) * std::min(dx, dy);
}

/**
 * @brief Priority-queue entry for the A* open set.
 *
 * Ordered by std::greater<OpenNode> so std::priority_queue behaves as a min-heap
 * on f_score = g_score + h_score. On equal f_score ties, preferring larger g_score
 * biases search deeper toward the goal, reducing unnecessary frontier expansion.
 */
struct OpenNode {
  double f_score{0.0};
  double g_score{0.0};
  int index{0};

  [[nodiscard]] bool operator>(const OpenNode& rhs) const noexcept {
    if (f_score != rhs.f_score) {
      return f_score > rhs.f_score;
    }
    return g_score < rhs.g_score;
  }
};

// First 4 entries are cardinal (N/S/E/W); last 4 entries are diagonal (NE/NW/SE/SW).
constexpr std::array<std::pair<int, int>, 8> kNeighborOffsets{{
    {1, 0},
    {-1, 0},
    {0, 1},
    {0, -1},
    {1, 1},
    {1, -1},
    {-1, 1},
    {-1, -1},
}};

}  // namespace

AStarPlanner::AStarPlanner(const AStarConfig& config) noexcept : config_(config) {
  config_.traversal_cost_weight = std::max(config_.traversal_cost_weight, 0.0);
}

std::optional<std::vector<math::Point2D>> AStarPlanner::plan(const OccupancyGrid2D& grid,
                                                             const math::Point2D& start,
                                                             const math::Point2D& goal) const {
  const std::optional<GridCell> start_cell = grid.world_to_grid(start);
  const std::optional<GridCell> goal_cell = grid.world_to_grid(goal);
  if (!start_cell.has_value() || !goal_cell.has_value()) {
    return std::nullopt;
  }

  const std::optional<std::vector<GridCell>> cell_path = plan_cells(grid, *start_cell, *goal_cell);
  if (!cell_path.has_value()) {
    return std::nullopt;
  }

  // Convert each discrete grid cell center back into continuous world coordinates [m].
  std::vector<math::Point2D> world_path;
  world_path.reserve(cell_path->size());
  for (const GridCell& cell : *cell_path) {
    world_path.push_back(grid.grid_to_world(cell));
  }
  return world_path;
}

std::optional<std::vector<GridCell>> AStarPlanner::plan_cells(const OccupancyGrid2D& grid,
                                                              const GridCell& start,
                                                              const GridCell& goal) const {
  // Reject out-of-bounds or obstructed endpoints immediately.
  if (!grid.in_bounds(start) || !grid.in_bounds(goal) ||
      grid.is_occupied(start, config_.obstacle_threshold) ||
      grid.is_occupied(goal, config_.obstacle_threshold)) {
    return std::nullopt;
  }

  if (start == goal) {
    return std::vector<GridCell>{start};
  }

  const int width = grid.width();
  const int height = grid.height();
  const std::size_t num_cells = static_cast<std::size_t>(width) * static_cast<std::size_t>(height);

  auto to_flat = [width](int x, int y) noexcept -> int { return y * width + x; };

  // Flat contiguous arrays (row-major) provide O(1) cache-friendly lookup without hash tables.
  std::vector<double> g_score(num_cells, std::numeric_limits<double>::infinity());
  std::vector<int> came_from(num_cells, -1);
  std::vector<std::uint8_t> closed(num_cells, 0);

  const int start_idx = to_flat(start.x, start.y);
  const int goal_idx = to_flat(goal.x, goal.y);

  std::priority_queue<OpenNode, std::vector<OpenNode>, std::greater<OpenNode>> open_set;
  g_score[static_cast<std::size_t>(start_idx)] = 0.0;
  open_set.push(OpenNode{heuristic(start, goal, config_.allow_diagonal), 0.0, start_idx});

  const std::size_t neighbor_count = config_.allow_diagonal ? 8U : 4U;

  while (!open_set.empty()) {
    const OpenNode curr = open_set.top();
    open_set.pop();

    const std::size_t curr_u = static_cast<std::size_t>(curr.index);
    // Lazy deletion: skip stale heap entries for cells already permanently settled.
    if (closed[curr_u] != 0) {
      continue;
    }
    closed[curr_u] = 1;

    // Admissible heuristic guarantees the first pop of goal_idx is globally optimal.
    if (curr.index == goal_idx) {
      std::vector<GridCell> path;
      for (int idx = goal_idx; idx != -1; idx = came_from[static_cast<std::size_t>(idx)]) {
        path.push_back(GridCell{idx % width, idx / width});
      }
      std::reverse(path.begin(), path.end());
      return path;
    }

    const int cx = curr.index % width;
    const int cy = curr.index / width;

    // Expand 4 cardinal (and optionally 4 diagonal) neighbors.
    for (std::size_t i = 0; i < neighbor_count; ++i) {
      const int dx = kNeighborOffsets[i].first;
      const int dy = kNeighborOffsets[i].second;
      const int nx = cx + dx;
      const int ny = cy + dy;

      if (grid.is_occupied(nx, ny, config_.obstacle_threshold)) {
        continue;
      }

      const int n_idx = to_flat(nx, ny);
      const std::size_t n_u = static_cast<std::size_t>(n_idx);
      if (closed[n_u] != 0) {
        continue;
      }

      const bool is_diagonal = (dx != 0 && dy != 0);
      // Prevent squeezing diagonally between two touching corner obstacles.
      if (is_diagonal && config_.prevent_corner_cutting) {
        if (grid.is_occupied(cx + dx, cy, config_.obstacle_threshold) ||
            grid.is_occupied(cx, cy + dy, config_.obstacle_threshold)) {
          continue;
        }
      }

      // Edge weight = geometric step length + non-negative proximity penalty (keeps h admissible).
      const double base_step = is_diagonal ? std::numbers::sqrt2 : 1.0;
      const double proximity_penalty =
          config_.traversal_cost_weight * static_cast<double>(grid.cost_at(nx, ny));
      const double tentative_g = g_score[curr_u] + base_step + proximity_penalty;

      // Relax edge if we found a strictly lower-cost path to neighbor (nx, ny).
      if (tentative_g < g_score[n_u]) {
        g_score[n_u] = tentative_g;
        came_from[n_u] = curr.index;
        const double f = tentative_g + heuristic(GridCell{nx, ny}, goal, config_.allow_diagonal);
        open_set.push(OpenNode{f, tentative_g, n_idx});
      }
    }
  }

  // Open set exhausted without reaching goal: goal lies in a disconnected component.
  return std::nullopt;
}

const AStarConfig& AStarPlanner::config() const noexcept { return config_; }

}  // namespace apex::planning
