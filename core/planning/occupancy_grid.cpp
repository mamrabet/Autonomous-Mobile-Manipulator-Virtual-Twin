#include "core/planning/occupancy_grid.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace apex::planning {

namespace {
constexpr double kMinResolution = 1e-6;
}  // namespace

OccupancyGrid2D::OccupancyGrid2D(int width, int height, double resolution, math::Point2D origin,
                                 std::uint8_t fill_cost)
    : width_(std::max(width, 0)),
      height_(std::max(height, 0)),
      resolution_(std::max(resolution, kMinResolution)),
      origin_(origin),
      data_(static_cast<std::size_t>(width_) * static_cast<std::size_t>(height_), fill_cost) {}

bool OccupancyGrid2D::in_bounds(int gx, int gy) const noexcept {
  return gx >= 0 && gx < width_ && gy >= 0 && gy < height_;
}

std::uint8_t OccupancyGrid2D::cost_at(int gx, int gy) const noexcept {
  if (!in_bounds(gx, gy)) {
    return kLethalCost;
  }
  return data_[flat_index(gx, gy)];
}

void OccupancyGrid2D::set_cost(int gx, int gy, std::uint8_t cost) noexcept {
  if (!in_bounds(gx, gy)) {
    return;
  }
  data_[flat_index(gx, gy)] = cost;
}

bool OccupancyGrid2D::is_occupied(int gx, int gy, std::uint8_t threshold) const noexcept {
  return !in_bounds(gx, gy) || cost_at(gx, gy) >= threshold;
}

std::optional<GridCell> OccupancyGrid2D::world_to_grid(const math::Point2D& pt) const noexcept {
  // Use std::floor (not integer truncation) so negative offsets map to -1 and fail in_bounds().
  const int gx = static_cast<int>(std::floor((pt.x - origin_.x) / resolution_));
  const int gy = static_cast<int>(std::floor((pt.y - origin_.y) / resolution_));
  if (!in_bounds(gx, gy)) {
    return std::nullopt;
  }
  return GridCell{gx, gy};
}

math::Point2D OccupancyGrid2D::grid_to_world(const GridCell& cell) const noexcept {
  // Offset by +0.5 cells to return the metric center of cell (gx, gy).
  return math::Point2D{
      origin_.x + (static_cast<double>(cell.x) + 0.5) * resolution_,
      origin_.y + (static_cast<double>(cell.y) + 0.5) * resolution_,
  };
}

OccupancyGrid2D OccupancyGrid2D::inflated(double inscribed_radius, double inflation_radius,
                                          double cost_scaling_factor) const {
  OccupancyGrid2D result = *this;
  const double safe_inscribed = std::max(inscribed_radius, 0.0);
  const double outer_radius = std::max(safe_inscribed, inflation_radius);
  const double safe_decay = std::max(cost_scaling_factor, 0.0);

  if (outer_radius <= 0.0 || width_ == 0 || height_ == 0) {
    return result;
  }

  // Precompute circular inflation kernel once (avoids calling hypot/exp per obstacle cell).
  struct KernelEntry {
    int dx;
    int dy;
    std::uint8_t cost;
  };
  const int radius_cells = static_cast<int>(std::ceil(outer_radius / resolution_));
  std::vector<KernelEntry> kernel;
  kernel.reserve(static_cast<std::size_t>((2 * radius_cells + 1) * (2 * radius_cells + 1)));

  for (int dy = -radius_cells; dy <= radius_cells; ++dy) {
    for (int dx = -radius_cells; dx <= radius_cells; ++dx) {
      const double dist =
          std::hypot(static_cast<double>(dx), static_cast<double>(dy)) * resolution_;
      if (dist > outer_radius) {
        continue;
      }

      std::uint8_t cost = kFreeCost;
      if (dist <= safe_inscribed) {
        // Inside robot inscribed radius: C-space lethal collision zone.
        cost = kInscribedCost;
      } else {
        // Nav2-style exponential cost decay pushes A* toward aisle centerlines.
        const double factor = std::exp(-safe_decay * (dist - safe_inscribed));
        const double raw = std::floor(factor * static_cast<double>(kInscribedCost - 1));
        cost = static_cast<std::uint8_t>(
            std::clamp(raw, 0.0, static_cast<double>(kInscribedCost - 1)));
      }
      if (cost > kFreeCost) {
        kernel.push_back(KernelEntry{dx, dy, cost});
      }
    }
  }

  // Stamp precomputed kernel around every lethal cell (excluding unknown cells = 255).
  for (int gy = 0; gy < height_; ++gy) {
    for (int gx = 0; gx < width_; ++gx) {
      if (cost_at(gx, gy) != kLethalCost) {
        continue;
      }
      for (const KernelEntry& entry : kernel) {
        const int nx = gx + entry.dx;
        const int ny = gy + entry.dy;
        if (!result.in_bounds(nx, ny)) {
          continue;
        }
        const std::uint8_t existing = result.cost_at(nx, ny);
        if (existing != kUnknownCost && entry.cost > existing) {
          result.set_cost(nx, ny, entry.cost);
        }
      }
    }
  }

  return result;
}

}  // namespace apex::planning
