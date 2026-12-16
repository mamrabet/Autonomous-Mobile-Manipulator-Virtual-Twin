/**
 * @file microbenchmarks.cpp
 * @brief Google Benchmark latency suite for all core C++20 algorithms in apex_moma.
 */

#include <benchmark/benchmark.h>

#include <Eigen/Core>
#include <cmath>
#include <vector>

#include "core/estimation/ekf_2d.hpp"
#include "core/kinematics/ik_solver.hpp"
#include "core/kinematics/kinematic_chain.hpp"
#include "core/kinematics/trajectory.hpp"
#include "core/math/pose2d.hpp"
#include "core/math/vec3d.hpp"
#include "core/perception/point_cloud_processor.hpp"
#include "core/planning/a_star.hpp"
#include "core/planning/dwa.hpp"
#include "core/planning/occupancy_grid.hpp"
#include "core/planning/rrt_star.hpp"

namespace {

apex::planning::OccupancyGrid2D make_factory_costmap() {
  // 280 x 200 @ 0.05 m/cell = 14 m x 10 m factory matching worlds/factory.sdf.
  apex::planning::OccupancyGrid2D grid(280, 200, 0.05, apex::math::Point2D{-7.0, -5.0});
  auto mark_rect = [&](double x0, double x1, double y0, double y1) {
    for (double y = y0; y <= y1; y += 0.04) {
      for (double x = x0; x <= x1; x += 0.04) {
        if (const auto cell = grid.world_to_grid({x, y})) {
          grid.set_cost(cell->x, cell->y, apex::planning::kLethalCost);
        }
      }
    }
  };
  mark_rect(0.9, 4.1, 2.0, 2.8);    // shelf_rack_north
  mark_rect(0.9, 4.1, -2.8, -2.0);  // shelf_rack_south
  mark_rect(5.1, 6.1, -0.9, 0.9);   // workstation_east
  mark_rect(-5.1, -3.9, 1.6, 2.8);  // workstation_west
  mark_rect(-2.8, -2.2, -2.1, -1.5);
  return grid.inflated(0.40, 0.70, 3.0);
}

void BM_Ekf2D_PredictAndUpdate(benchmark::State& state) {
  apex::estimation::Ekf2D ekf;
  for (auto _ : state) {
    ekf.predict(0.5, 0.25, 0.02);
    ekf.update_yaw(0.1, 0.002);
    benchmark::DoNotOptimize(ekf.pose());
  }
}
BENCHMARK(BM_Ekf2D_PredictAndUpdate);

void BM_AStar_FactoryMapOctile(benchmark::State& state) {
  const auto grid = make_factory_costmap();
  const apex::planning::AStarPlanner planner;
  const apex::math::Point2D start{-4.0, -3.0};
  const apex::math::Point2D goal{4.5, 0.0};
  for (auto _ : state) {
    auto path = planner.plan(grid, start, goal);
    benchmark::DoNotOptimize(path);
  }
}
BENCHMARK(BM_AStar_FactoryMapOctile);

void BM_Dwa_LocalStep(benchmark::State& state) {
  const apex::planning::DwaPlanner planner;
  const apex::math::Pose2D pose{0.0, 0.0, 0.0};
  const apex::planning::DwaVelocity vel{0.4, 0.0};
  const apex::math::Point2D goal{4.0, 0.0};
  const std::vector<apex::math::Point2D> obs{{1.8, 0.1}, {1.8, 0.25}, {2.0, -0.4}, {2.2, 0.5}};
  for (auto _ : state) {
    auto res = planner.compute(pose, vel, goal, obs);
    benchmark::DoNotOptimize(res);
  }
}
BENCHMARK(BM_Dwa_LocalStep);

void BM_Ur5e_FK_And_Jacobian(benchmark::State& state) {
  const auto arm = apex::kinematics::make_ur5e_chain();
  Eigen::VectorXd q(6);
  q << 0.4, -0.5, 0.9, -0.4, 0.3, -0.2;
  for (auto _ : state) {
    auto J = arm.compute_jacobian(q);
    benchmark::DoNotOptimize(J);
  }
}
BENCHMARK(BM_Ur5e_FK_And_Jacobian);

void BM_DlsIk_SixDofSolve(benchmark::State& state) {
  const auto arm = apex::kinematics::make_ur5e_chain();
  const apex::kinematics::DlsIkSolver solver;
  Eigen::VectorXd q_true(6), q_seed(6);
  q_true << 0.4, -0.5, 1.0, -0.5, 0.3, -0.2;
  q_seed << 0.2, -0.35, 0.85, -0.3, 0.1, 0.0;
  const auto target = arm.forward_kinematics(q_true);
  for (auto _ : state) {
    auto res = solver.solve(arm, target, q_seed);
    benchmark::DoNotOptimize(res);
  }
}
BENCHMARK(BM_DlsIk_SixDofSolve);

void BM_Ransac_TabletopSegment(benchmark::State& state) {
  std::vector<apex::math::Vec3D> cloud;
  for (int ix = 0; ix < 20; ++ix) {
    for (int iy = 0; iy < 20; ++iy) {
      cloud.push_back({0.4 + 0.02 * ix, -0.2 + 0.02 * iy, 0.38});
    }
  }
  for (int i = 0; i < 30; ++i) {
    cloud.push_back({0.62 + 0.01 * (i % 5), 0.08 + 0.01 * ((i / 5) % 3), 0.42 + 0.02 * (i / 15)});
  }
  for (auto _ : state) {
    auto plane = apex::perception::fit_plane_ransac(cloud);
    benchmark::DoNotOptimize(plane);
  }
}
BENCHMARK(BM_Ransac_TabletopSegment);

}  // namespace
