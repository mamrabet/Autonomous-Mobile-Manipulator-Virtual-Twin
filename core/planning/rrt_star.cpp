#include "core/planning/rrt_star.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <random>
#include <vector>

namespace apex::planning {

namespace {

struct TreeNode {
  Eigen::VectorXd state{};
  int parent{-1};
  double cost{0.0};
  std::vector<int> children{};
};

// Iterative DFS cost propagation when RRT* rewires a node to a lower-cost parent.
void propagate_cost_delta(std::vector<TreeNode>& tree, int root_idx, double delta) {
  std::vector<int> stack{root_idx};
  while (!stack.empty()) {
    const int idx = stack.back();
    stack.pop_back();
    tree[static_cast<std::size_t>(idx)].cost += delta;
    for (int child : tree[static_cast<std::size_t>(idx)].children) {
      stack.push_back(child);
    }
  }
}

void remove_child(std::vector<int>& children, int child_idx) {
  const auto it = std::find(children.begin(), children.end(), child_idx);
  if (it != children.end()) {
    children.erase(it);
  }
}

}  // namespace

RrtStarPlanner::RrtStarPlanner(const RrtStarConfig& config) noexcept : config_(config) {
  config_.max_iterations = std::max(1, config_.max_iterations);
  config_.step_size = std::max(1e-4, config_.step_size);
  config_.rewire_radius = std::max(0.0, config_.rewire_radius);
  config_.goal_tolerance = std::max(1e-4, config_.goal_tolerance);
  config_.goal_bias = std::clamp(config_.goal_bias, 0.0, 1.0);
  config_.collision_check_step = std::max(1e-4, config_.collision_check_step);
}

bool RrtStarPlanner::is_segment_valid(const Eigen::VectorXd& a, const Eigen::VectorXd& b,
                                      const StateValidityFn& is_valid) const {
  if (!is_valid) {
    return false;
  }
  // Discretize edge [a, b] at resolution <= collision_check_step so thin obstacles aren't jumped.
  const double dist = (b - a).norm();
  const int steps = std::max(1, static_cast<int>(std::ceil(dist / config_.collision_check_step)));
  for (int k = 0; k <= steps; ++k) {
    const double alpha = static_cast<double>(k) / static_cast<double>(steps);
    const Eigen::VectorXd sample = a + alpha * (b - a);
    if (!is_valid(sample)) {
      return false;
    }
  }
  return true;
}

std::vector<Eigen::VectorXd> RrtStarPlanner::shortcut_path(const std::vector<Eigen::VectorXd>& path,
                                                           const StateValidityFn& is_valid) const {
  if (path.size() <= 2) {
    return path;
  }

  std::vector<Eigen::VectorXd> simplified;
  simplified.push_back(path.front());

  std::size_t current = 0;
  while (current + 1 < path.size()) {
    std::size_t next = current + 1;
    // Try connecting greedily to the farthest reachable waypoint along the path.
    for (std::size_t candidate = path.size() - 1; candidate > current + 1; --candidate) {
      if (is_segment_valid(path[current], path[candidate], is_valid)) {
        next = candidate;
        break;
      }
    }
    simplified.push_back(path[next]);
    current = next;
  }
  return simplified;
}

std::optional<std::vector<Eigen::VectorXd>> RrtStarPlanner::plan(
    const Eigen::VectorXd& start, const Eigen::VectorXd& goal, const Eigen::VectorXd& lower_bounds,
    const Eigen::VectorXd& upper_bounds, const StateValidityFn& is_valid) const {
  const Eigen::Index dim = start.size();
  if (dim == 0 || goal.size() != dim || lower_bounds.size() != dim || upper_bounds.size() != dim ||
      !is_valid) {
    return std::nullopt;
  }

  for (Eigen::Index d = 0; d < dim; ++d) {
    if (lower_bounds(d) > upper_bounds(d)) {
      return std::nullopt;
    }
  }

  if (!is_valid(start) || !is_valid(goal)) {
    return std::nullopt;
  }

  if ((goal - start).norm() <= 1e-12) {
    return std::vector<Eigen::VectorXd>{start};
  }

  // Fast path: straight line between start and goal is already collision-free.
  if (is_segment_valid(start, goal, is_valid)) {
    return std::vector<Eigen::VectorXd>{start, goal};
  }

  std::mt19937_64 rng(config_.seed);
  std::uniform_real_distribution<double> unit_dist(0.0, 1.0);

  std::vector<TreeNode> tree;
  tree.reserve(static_cast<std::size_t>(config_.max_iterations) + 2);
  tree.push_back(TreeNode{start, -1, 0.0, {}});

  int best_goal_parent = -1;
  double best_goal_cost = std::numeric_limits<double>::infinity();

  Eigen::VectorXd q_rand(dim);

  for (int iter = 0; iter < config_.max_iterations; ++iter) {
    // 1. Sample random configuration in [lower_bounds, upper_bounds] with goal bias.
    if (unit_dist(rng) < config_.goal_bias) {
      q_rand = goal;
    } else {
      for (Eigen::Index d = 0; d < dim; ++d) {
        q_rand(d) = lower_bounds(d) + unit_dist(rng) * (upper_bounds(d) - lower_bounds(d));
      }
    }

    // 2. Find nearest existing node in the tree.
    int nearest_idx = 0;
    double nearest_dist = (tree[0].state - q_rand).norm();
    for (std::size_t i = 1; i < tree.size(); ++i) {
      const double d = (tree[i].state - q_rand).norm();
      if (d < nearest_dist) {
        nearest_dist = d;
        nearest_idx = static_cast<int>(i);
      }
    }

    // 3. Steer at most `step_size` from q_nearest toward q_rand.
    Eigen::VectorXd q_new = q_rand;
    if (nearest_dist > config_.step_size) {
      q_new = tree[static_cast<std::size_t>(nearest_idx)].state +
              (config_.step_size / nearest_dist) *
                  (q_rand - tree[static_cast<std::size_t>(nearest_idx)].state);
    }

    // 4. Reject if the extension edge collides.
    if (!is_segment_valid(tree[static_cast<std::size_t>(nearest_idx)].state, q_new, is_valid)) {
      continue;
    }

    // 5. Choose best parent inside neighborhood ball X_near (RRT* optimality step 1).
    int best_parent = nearest_idx;
    double best_cost = tree[static_cast<std::size_t>(nearest_idx)].cost +
                       (q_new - tree[static_cast<std::size_t>(nearest_idx)].state).norm();

    std::vector<int> near_indices;
    if (config_.rewire_radius > 0.0) {
      for (std::size_t i = 0; i < tree.size(); ++i) {
        const double d = (tree[i].state - q_new).norm();
        if (d <= config_.rewire_radius) {
          near_indices.push_back(static_cast<int>(i));
          const double candidate_cost = tree[i].cost + d;
          if (candidate_cost + 1e-12 < best_cost &&
              is_segment_valid(tree[i].state, q_new, is_valid)) {
            best_parent = static_cast<int>(i);
            best_cost = candidate_cost;
          }
        }
      }
    }

    const int new_idx = static_cast<int>(tree.size());
    tree.push_back(TreeNode{q_new, best_parent, best_cost, {}});
    tree[static_cast<std::size_t>(best_parent)].children.push_back(new_idx);

    // 6. Rewire neighbors through q_new if doing so strictly lowers their cost (RRT* step 2).
    for (int near_idx : near_indices) {
      if (near_idx == best_parent) {
        continue;
      }
      const double edge_dist = (tree[static_cast<std::size_t>(near_idx)].state - q_new).norm();
      const double new_cost = best_cost + edge_dist;
      const double old_cost = tree[static_cast<std::size_t>(near_idx)].cost;
      if (new_cost + 1e-12 < old_cost &&
          is_segment_valid(q_new, tree[static_cast<std::size_t>(near_idx)].state, is_valid)) {
        const int old_parent = tree[static_cast<std::size_t>(near_idx)].parent;
        if (old_parent >= 0) {
          remove_child(tree[static_cast<std::size_t>(old_parent)].children, near_idx);
        }
        tree[static_cast<std::size_t>(near_idx)].parent = new_idx;
        tree[static_cast<std::size_t>(new_idx)].children.push_back(near_idx);
        propagate_cost_delta(tree, near_idx, new_cost - old_cost);
      }
    }

    // 7. Check if q_new can connect directly to goal and update best solution.
    const double dist_to_goal = (goal - q_new).norm();
    if (dist_to_goal <= config_.goal_tolerance && is_segment_valid(q_new, goal, is_valid)) {
      const double total_cost = tree[static_cast<std::size_t>(new_idx)].cost + dist_to_goal;
      if (total_cost < best_goal_cost) {
        best_goal_cost = total_cost;
        best_goal_parent = new_idx;
      }
    }

    // Re-evaluate existing goal parent cost in case rewiring shortened its branch.
    if (best_goal_parent >= 0) {
      const double updated_cost =
          tree[static_cast<std::size_t>(best_goal_parent)].cost +
          (goal - tree[static_cast<std::size_t>(best_goal_parent)].state).norm();
      if (updated_cost < best_goal_cost) {
        best_goal_cost = updated_cost;
      }
    }
  }

  if (best_goal_parent < 0) {
    return std::nullopt;
  }

  // Reconstruct optimal path from best_goal_parent back to root, then append goal.
  std::vector<Eigen::VectorXd> path;
  if ((goal - tree[static_cast<std::size_t>(best_goal_parent)].state).norm() > 1e-9) {
    path.push_back(goal);
  }
  for (int idx = best_goal_parent; idx >= 0; idx = tree[static_cast<std::size_t>(idx)].parent) {
    path.push_back(tree[static_cast<std::size_t>(idx)].state);
  }
  std::reverse(path.begin(), path.end());
  return path;
}

}  // namespace apex::planning
