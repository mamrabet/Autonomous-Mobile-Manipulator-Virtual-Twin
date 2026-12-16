#include "core/planning/a_star.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <numbers>

namespace apex::planning {
namespace {

constexpr double kEps = 1e-6;

TEST(OccupancyGridTest, WorldGridRoundTripAndBoundsSafety) {
  OccupancyGrid2D grid(20, 10, 0.05, math::Point2D{-1.0, -0.5});

  // Origin (-1.0, -0.5) maps to cell (0, 0); slightly negative offset must fail bounds
  // (std::floor).
  const auto origin_cell = grid.world_to_grid(math::Point2D{-1.0, -0.5});
  ASSERT_TRUE(origin_cell.has_value());
  EXPECT_EQ(origin_cell->x, 0);
  EXPECT_EQ(origin_cell->y, 0);
  EXPECT_FALSE(grid.world_to_grid(math::Point2D{-1.01, -0.5}).has_value());
  EXPECT_FALSE(grid.world_to_grid(math::Point2D{0.01, 0.0}).has_value());

  // Cell center round-trip.
  const GridCell target{7, 4};
  const math::Point2D world_pt = grid.grid_to_world(target);
  EXPECT_NEAR(world_pt.x, -1.0 + 7.5 * 0.05, kEps);
  EXPECT_NEAR(world_pt.y, -0.5 + 4.5 * 0.05, kEps);
  const auto back = grid.world_to_grid(world_pt);
  ASSERT_TRUE(back.has_value());
  EXPECT_EQ(*back, target);

  // Out-of-bounds queries safely report lethal / occupied.
  EXPECT_EQ(grid.cost_at(-1, 0), kLethalCost);
  EXPECT_TRUE(grid.is_occupied(20, 0));
}

TEST(OccupancyGridTest, InflationDilatesObstaclesAndAppliesSoftDecay) {
  OccupancyGrid2D grid(21, 21, 0.10);
  grid.set_cost(10, 10, kLethalCost);

  // Inscribed radius = 0.20 m (2 cells), outer inflation = 0.50 m (5 cells).
  const OccupancyGrid2D inf = grid.inflated(0.20, 0.50, 3.0);

  EXPECT_EQ(inf.cost_at(10, 10), kLethalCost);
  EXPECT_EQ(inf.cost_at(12, 10), kInscribedCost);  // dist = 0.20 m <= inscribed
  EXPECT_GT(inf.cost_at(13, 10), kFreeCost);       // dist = 0.30 m -> soft decay
  EXPECT_LT(inf.cost_at(13, 10), kInscribedCost);
  EXPECT_GT(inf.cost_at(13, 10), inf.cost_at(14, 10));  // Monotonically decays with distance
  EXPECT_EQ(inf.cost_at(16, 10), kFreeCost);            // dist = 0.60 m > outer inflation
}

TEST(AStarTest, OpenGridFindsOptimalOctilePath) {
  const OccupancyGrid2D grid(10, 10, 0.10);
  const AStarPlanner planner;

  const GridCell start{0, 0};
  const GridCell goal{4, 2};
  const auto path = planner.plan_cells(grid, start, goal);

  ASSERT_TRUE(path.has_value());
  EXPECT_EQ(path->front(), start);
  EXPECT_EQ(path->back(), goal);
  // Optimal 8-connected path from (0,0) to (4,2): 2 diagonal + 2 cardinal steps = 5 cells.
  EXPECT_EQ(path->size(), 5U);

  double total_length = 0.0;
  for (std::size_t i = 1; i < path->size(); ++i) {
    const double dx = static_cast<double>((*path)[i].x - (*path)[i - 1].x);
    const double dy = static_cast<double>((*path)[i].y - (*path)[i - 1].y);
    total_length += std::hypot(dx, dy);
  }
  EXPECT_NEAR(total_length, 2.0 * std::numbers::sqrt2 + 2.0, kEps);
}

TEST(AStarTest, RoutesAroundUShapedWarehouseObstacle) {
  OccupancyGrid2D grid(15, 15, 0.10);
  // Build a U-shaped warehouse rack blocking the direct path from (3, 7) to (11, 7).
  for (int y = 4; y <= 10; ++y) {
    grid.set_cost(7, y, kLethalCost);
  }
  for (int x = 4; x <= 7; ++x) {
    grid.set_cost(x, 4, kLethalCost);
    grid.set_cost(x, 10, kLethalCost);
  }

  const AStarPlanner planner;
  const auto world_path =
      planner.plan(grid, grid.grid_to_world(GridCell{3, 7}), grid.grid_to_world(GridCell{11, 7}));
  ASSERT_TRUE(world_path.has_value());
  EXPECT_GT(world_path->size(), 10U);

  // Every waypoint on the returned path must lie in free space.
  for (const math::Point2D& pt : *world_path) {
    const auto cell = grid.world_to_grid(pt);
    ASSERT_TRUE(cell.has_value());
    EXPECT_FALSE(grid.is_occupied(*cell));
  }
}

TEST(AStarTest, UnreachableGoalReturnsNullopt) {
  OccupancyGrid2D grid(10, 10, 0.10);
  // Complete vertical wall splitting the grid in half.
  for (int y = 0; y < 10; ++y) {
    grid.set_cost(5, y, kLethalCost);
  }

  const AStarPlanner planner;
  EXPECT_FALSE(planner.plan_cells(grid, GridCell{1, 5}, GridCell{8, 5}).has_value());
  // Goal directly inside an obstacle must also fail cleanly.
  EXPECT_FALSE(planner.plan_cells(grid, GridCell{1, 5}, GridCell{5, 5}).has_value());
}

TEST(AStarTest, PreventCornerCuttingBlocksDiagonalSqueeze) {
  OccupancyGrid2D grid(4, 4, 0.10);
  // Diagonal barrier from (1, 0) to (0, 1) and full wall sealing (0, 0) except a diagonal crack!
  grid.set_cost(1, 0, kLethalCost);
  grid.set_cost(0, 1, kLethalCost);

  AStarConfig strict_cfg;
  strict_cfg.allow_diagonal = true;
  strict_cfg.prevent_corner_cutting = true;
  const AStarPlanner strict_planner(strict_cfg);
  EXPECT_FALSE(strict_planner.plan_cells(grid, GridCell{0, 0}, GridCell{2, 2}).has_value());

  // With corner cutting allowed, A* can squeeze diagonally from (0, 0) -> (1, 1) -> (2, 2).
  AStarConfig loose_cfg = strict_cfg;
  loose_cfg.prevent_corner_cutting = false;
  const AStarPlanner loose_planner(loose_cfg);
  EXPECT_TRUE(loose_planner.plan_cells(grid, GridCell{0, 0}, GridCell{2, 2}).has_value());
}

TEST(AStarTest, SoftInflationCostPrefersAisleCenterline) {
  OccupancyGrid2D grid(20, 11, 0.10);
  // Horizontal factory hallway with walls at y = 0 and y = 10 (centerline at y = 5).
  for (int x = 0; x < 20; ++x) {
    grid.set_cost(x, 0, kLethalCost);
    grid.set_cost(x, 10, kLethalCost);
  }
  const OccupancyGrid2D inflated = grid.inflated(0.15, 0.45, 3.0);

  AStarConfig cfg;
  cfg.traversal_cost_weight = 0.05;
  const AStarPlanner planner(cfg);

  // Start and goal are both near the south wall (y = 3); soft inflation should pull the path
  // toward the zero-cost aisle centerline (y = 5)!
  const auto path = planner.plan_cells(inflated, GridCell{1, 3}, GridCell{18, 3});
  ASSERT_TRUE(path.has_value());

  bool reached_centerline = false;
  for (const GridCell& cell : *path) {
    if (cell.y == 5) {
      reached_centerline = true;
      break;
    }
  }
  EXPECT_TRUE(reached_centerline);
}

}  // namespace
}  // namespace apex::planning
