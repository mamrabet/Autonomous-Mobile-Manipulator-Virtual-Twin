#include "apex_navigation/a_star_nav2_planner.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <utility>

#include "core/math/pose2d.hpp"
#include "core/planning/occupancy_grid.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace apex_navigation {

void AStarNav2Planner::configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr& parent,
                                 std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
                                 std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) {
  node_ = parent;
  name_ = std::move(name);
  tf_ = std::move(tf);

  auto node = node_.lock();
  if (!node) {
    return;
  }

  costmap_ = costmap_ros->getCostmap();
  global_frame_ = costmap_ros->getGlobalFrameID();
  clock_ = node->get_clock();
  logger_ = node->get_logger();

  // Nav2 prefixes each planner plugin's parameters with "<plugin_name>." from nav2_params.yaml.
  nav2_util::declare_parameter_if_not_declared(node, name_ + ".allow_diagonal",
                                               rclcpp::ParameterValue(true));
  nav2_util::declare_parameter_if_not_declared(node, name_ + ".prevent_corner_cutting",
                                               rclcpp::ParameterValue(true));
  nav2_util::declare_parameter_if_not_declared(node, name_ + ".allow_unknown",
                                               rclcpp::ParameterValue(true));
  nav2_util::declare_parameter_if_not_declared(node, name_ + ".traversal_cost_weight",
                                               rclcpp::ParameterValue(0.05));

  node->get_parameter(name_ + ".allow_diagonal", a_star_config_.allow_diagonal);
  node->get_parameter(name_ + ".prevent_corner_cutting", a_star_config_.prevent_corner_cutting);
  node->get_parameter(name_ + ".allow_unknown", allow_unknown_);
  node->get_parameter(name_ + ".traversal_cost_weight", a_star_config_.traversal_cost_weight);

  RCLCPP_INFO(logger_,
              "Configured plugin %s (apex_navigation::AStarNav2Planner): frame='%s', "
              "allow_diagonal=%s, prevent_corner_cutting=%s, allow_unknown=%s, "
              "traversal_cost_weight=%.3f",
              name_.c_str(), global_frame_.c_str(),
              a_star_config_.allow_diagonal ? "true" : "false",
              a_star_config_.prevent_corner_cutting ? "true" : "false",
              allow_unknown_ ? "true" : "false", a_star_config_.traversal_cost_weight);
}

void AStarNav2Planner::cleanup() {
  RCLCPP_INFO(logger_, "Cleaning up plugin %s (apex_navigation::AStarNav2Planner)", name_.c_str());
}

void AStarNav2Planner::activate() {
  RCLCPP_INFO(logger_, "Activating plugin %s (apex_navigation::AStarNav2Planner)", name_.c_str());
}

void AStarNav2Planner::deactivate() {
  RCLCPP_INFO(logger_, "Deactivating plugin %s (apex_navigation::AStarNav2Planner)", name_.c_str());
}

nav_msgs::msg::Path AStarNav2Planner::createPlan(const geometry_msgs::msg::PoseStamped& start,
                                                 const geometry_msgs::msg::PoseStamped& goal,
                                                 std::function<bool()> cancel_checker) {
  nav_msgs::msg::Path global_path;
  global_path.header.stamp = clock_->now();
  global_path.header.frame_id = global_frame_;

  // 1. Validate costmap availability, cancellation state, and TF frames.
  if (costmap_ == nullptr) {
    RCLCPP_ERROR(logger_, "AStarNav2Planner: global costmap pointer is null.");
    return global_path;
  }
  if (cancel_checker && cancel_checker()) {
    RCLCPP_WARN(logger_, "AStarNav2Planner: planning request canceled before search.");
    return global_path;
  }
  if (start.header.frame_id != global_frame_ || goal.header.frame_id != global_frame_) {
    RCLCPP_ERROR(logger_, "AStarNav2Planner: expected frame '%s', got start='%s' and goal='%s'.",
                 global_frame_.c_str(), start.header.frame_id.c_str(),
                 goal.header.frame_id.c_str());
    return global_path;
  }

  // 2. Thread-safely snapshot Nav2's Costmap2D into apex::planning::OccupancyGrid2D.
  //    Both share the exact 0..255 cost convention, and Nav2's InflationLayer already inflated
  //    obstacles, so we copy cells directly and only remap NO_INFORMATION (255).
  int width = 0;
  int height = 0;
  double resolution = 0.05;
  apex::math::Point2D origin{0.0, 0.0};
  apex::planning::OccupancyGrid2D grid(0, 0, resolution, origin);

  {
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(costmap_->getMutex()));
    width = static_cast<int>(costmap_->getSizeInCellsX());
    height = static_cast<int>(costmap_->getSizeInCellsY());
    resolution = costmap_->getResolution();
    origin = apex::math::Point2D{costmap_->getOriginX(), costmap_->getOriginY()};

    grid = apex::planning::OccupancyGrid2D(width, height, resolution, origin);
    for (int y = 0; y < height; ++y) {
      for (int x = 0; x < width; ++x) {
        unsigned char c =
            costmap_->getCost(static_cast<unsigned int>(x), static_cast<unsigned int>(y));
        if (c == nav2_costmap_2d::NO_INFORMATION) {
          c = allow_unknown_ ? apex::planning::kFreeCost : apex::planning::kLethalCost;
        }
        grid.set_cost(x, y, static_cast<std::uint8_t>(c));
      }
    }
  }

  // 3. Run our pure C++20 Octile A* global path planner.
  const apex::planning::AStarPlanner planner(a_star_config_);
  const auto waypoints =
      planner.plan(grid, apex::math::Point2D{start.pose.position.x, start.pose.position.y},
                   apex::math::Point2D{goal.pose.position.x, goal.pose.position.y});

  if (cancel_checker && cancel_checker()) {
    RCLCPP_WARN(logger_, "AStarNav2Planner: planning request canceled after search.");
    return global_path;
  }
  if (!waypoints.has_value() || waypoints->empty()) {
    RCLCPP_WARN(
        logger_, "AStarNav2Planner: failed to find a valid path from (%.2f, %.2f) to (%.2f, %.2f).",
        start.pose.position.x, start.pose.position.y, goal.pose.position.x, goal.pose.position.y);
    return global_path;
  }

  // 4. Convert world-frame waypoints into stamped PoseStamped messages with tangent orientations.
  global_path.poses.reserve(waypoints->size());
  for (std::size_t i = 0; i < waypoints->size(); ++i) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header = global_path.header;
    pose.pose.position.x = (*waypoints)[i].x;
    pose.pose.position.y = (*waypoints)[i].y;
    pose.pose.position.z = 0.0;

    // Orient intermediate poses along the path tangent; preserve exact requested goal yaw at end.
    if (i + 1 < waypoints->size()) {
      const double dx = (*waypoints)[i + 1].x - (*waypoints)[i].x;
      const double dy = (*waypoints)[i + 1].y - (*waypoints)[i].y;
      const double yaw = std::atan2(dy, dx);
      pose.pose.orientation.x = 0.0;
      pose.pose.orientation.y = 0.0;
      pose.pose.orientation.z = std::sin(0.5 * yaw);
      pose.pose.orientation.w = std::cos(0.5 * yaw);
    } else {
      pose.pose.orientation = goal.pose.orientation;
    }

    global_path.poses.push_back(pose);
  }

  RCLCPP_INFO(logger_, "AStarNav2Planner: planned %zu waypoints from (%.2f, %.2f) to (%.2f, %.2f).",
              global_path.poses.size(), start.pose.position.x, start.pose.position.y,
              goal.pose.position.x, goal.pose.position.y);
  return global_path;
}

}  // namespace apex_navigation

// Register our class with pluginlib so nav2_planner can load it dynamically at runtime.
PLUGINLIB_EXPORT_CLASS(apex_navigation::AStarNav2Planner, nav2_core::GlobalPlanner)
