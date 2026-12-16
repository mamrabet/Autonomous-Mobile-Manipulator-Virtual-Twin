/**
 * @file a_star_nav2_planner.hpp
 * @brief Nav2 GlobalPlanner pluginlib adapter around apex::planning::AStarPlanner.
 */

#ifndef APEX_NAVIGATION_A_STAR_NAV2_PLANNER_HPP_
#define APEX_NAVIGATION_A_STAR_NAV2_PLANNER_HPP_

#include <functional>
#include <memory>
#include <string>

#include "core/planning/a_star.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_core/global_planner.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "tf2_ros/buffer.h"

namespace apex_navigation {

/**
 * @brief Nav2 GlobalPlanner plugin that delegates path search to apex::planning::AStarPlanner.
 *
 * Translates Nav2's live Costmap2D (0..255) into apex::planning::OccupancyGrid2D (which shares
 * Nav2's exact 0..255 cost convention), invokes our pure C++20 Octile A* implementation, and
 * returns a stamped nav_msgs::msg::Path.
 */
class AStarNav2Planner final : public nav2_core::GlobalPlanner {
 public:
  AStarNav2Planner() = default;
  ~AStarNav2Planner() override = default;

  /// @brief Reads plugin parameters and binds to the Nav2 lifecycle node and global costmap.
  void configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr& parent, std::string name,
                 std::shared_ptr<tf2_ros::Buffer> tf,
                 std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

  /// @brief Releases resources on lifecycle cleanup.
  void cleanup() override;

  /// @brief Called when planner_server transitions to Active.
  void activate() override;

  /// @brief Called when planner_server transitions to Inactive.
  void deactivate() override;

  /**
   * @brief Plans a global collision-free path from start to goal on the current global costmap.
   *
   * @param start Current robot pose in the global frame.
   * @param goal Requested goal pose in the global frame.
   * @param cancel_checker Callback returning true if the Nav2 action was preempted/canceled.
   * @return Stamped nav_msgs::msg::Path (empty if no path exists or canceled).
   */
  nav_msgs::msg::Path createPlan(const geometry_msgs::msg::PoseStamped& start,
                                 const geometry_msgs::msg::PoseStamped& goal,
                                 std::function<bool()> cancel_checker) override;

 private:
  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  std::string name_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  nav2_costmap_2d::Costmap2D* costmap_{nullptr};
  std::string global_frame_{"map"};

  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Logger logger_{rclcpp::get_logger("AStarNav2Planner")};

  apex::planning::AStarConfig a_star_config_{};
  bool allow_unknown_{true};
};

}  // namespace apex_navigation

#endif  // APEX_NAVIGATION_A_STAR_NAV2_PLANNER_HPP_
