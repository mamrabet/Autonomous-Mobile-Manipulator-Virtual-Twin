/**
 * @file pure_pursuit_node.cpp
 * @brief Thin ROS 2 C++20 node wrapping apex::control::PurePursuitController.
 *
 * Subscribes to `/diff_drive_controller/odom`, publishes a factory-aisle demo
 * loop on `/planned_path` (for RViz2 visualization), and drives `apex_moma`
 * autonomously via `/diff_drive_controller/cmd_vel` (TwistStamped).
 */

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <memory>
#include <numbers>
#include <vector>

#include "core/control/pure_pursuit.hpp"
#include "core/math/pose2d.hpp"
#include "core/math/quaternion.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"

namespace apex::control {
namespace {

/**
 * @brief Generates a collision-free stadium loop down the factory.sdf central aisle.
 *
 * Starts at (0, 0) facing +X, drives East to (3.4, 0), performs a smooth 0.65 m
 * radius U-turn to y = 1.30 m, drives West to (-1.5, 1.30), U-turns back to y = 0,
 * and returns to the origin.
 */
std::vector<math::Point2D> build_factory_loop_path() {
  std::vector<math::Point2D> path;
  constexpr double kStep = 0.10;
  constexpr double kEastX = 3.4;
  constexpr double kWestX = -1.5;
  constexpr double kRadius = 0.65;
  constexpr double kPi = std::numbers::pi;

  // Leg 1: East along y = 0.0 from x = 0.0 to x = 3.4.
  for (double x = 0.0; x <= kEastX; x += kStep) {
    path.push_back(math::Point2D{x, 0.0});
  }

  // Turn 1: 180 deg CCW semicircle centered at (3.4, 0.65) from -pi/2 to +pi/2.
  constexpr int kArcSteps = 24;
  for (int i = 1; i <= kArcSteps; ++i) {
    const double angle = -kPi / 2.0 + kPi * (static_cast<double>(i) / kArcSteps);
    path.push_back(math::Point2D{kEastX + kRadius * std::cos(angle),
                                 kRadius + kRadius * std::sin(angle)});
  }

  // Leg 2: West along y = 1.30 from x = 3.4 to x = -1.5.
  for (double x = kEastX - kStep; x >= kWestX; x -= kStep) {
    path.push_back(math::Point2D{x, 2.0 * kRadius});
  }

  // Turn 2: 180 deg CCW semicircle centered at (-1.5, 0.65) from +pi/2 to 3*pi/2.
  for (int i = 1; i <= kArcSteps; ++i) {
    const double angle = kPi / 2.0 + kPi * (static_cast<double>(i) / kArcSteps);
    path.push_back(math::Point2D{kWestX + kRadius * std::cos(angle),
                                 kRadius + kRadius * std::sin(angle)});
  }

  // Leg 3: East along y = 0.0 from x = -1.5 back to x = 0.0.
  for (double x = kWestX + kStep; x <= 0.0; x += kStep) {
    path.push_back(math::Point2D{x, 0.0});
  }
  path.push_back(math::Point2D{0.0, 0.0});
  return path;
}

class PurePursuitNode : public rclcpp::Node {
 public:
  PurePursuitNode() : Node("pure_pursuit_node"), controller_(load_config()) {
    path_ = build_factory_loop_path();

    // Publish TwistStamped commands at 20 Hz to ros2_control's diff_drive_controller.
    cmd_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>(
        "/diff_drive_controller/cmd_vel", rclcpp::QoS(10));

    // Latch the planned path (TRANSIENT_LOCAL) so RViz2 always displays it even if opened later.
    path_pub_ = this->create_publisher<nav_msgs::msg::Path>(
        "/planned_path", rclcpp::QoS(1).reliable().transient_local());

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "/diff_drive_controller/odom", rclcpp::QoS(10),
        [this](const nav_msgs::msg::Odometry::SharedPtr msg) { on_odometry(*msg); });

    publish_planned_path();

    control_timer_ = this->create_wall_timer(std::chrono::milliseconds(50),
                                             [this]() { control_step(); });

    RCLCPP_INFO(this->get_logger(),
                "PurePursuitNode started (%zu waypoints, lookahead=%.2f m, speed=%.2f m/s).",
                path_.size(), controller_.config().lookahead_distance,
                controller_.config().linear_velocity);
  }

 private:
  PurePursuitConfig load_config() {
    PurePursuitConfig cfg;
    cfg.lookahead_distance = this->declare_parameter<double>("lookahead_distance", 0.55);
    cfg.linear_velocity = this->declare_parameter<double>("linear_velocity", 0.45);
    cfg.min_linear_velocity = this->declare_parameter<double>("min_linear_velocity", 0.15);
    cfg.max_angular_velocity = this->declare_parameter<double>("max_angular_velocity", 1.0);
    cfg.goal_tolerance = this->declare_parameter<double>("goal_tolerance", 0.15);
    return cfg;
  }

  void publish_planned_path() {
    nav_msgs::msg::Path msg;
    msg.header.stamp = this->now();
    msg.header.frame_id = "odom";
    msg.poses.reserve(path_.size());

    for (const math::Point2D& wp : path_) {
      geometry_msgs::msg::PoseStamped pose_msg;
      pose_msg.header = msg.header;
      pose_msg.pose.position.x = wp.x;
      pose_msg.pose.position.y = wp.y;
      pose_msg.pose.orientation.w = 1.0;
      msg.poses.push_back(pose_msg);
    }
    path_pub_->publish(msg);
  }

  void on_odometry(const nav_msgs::msg::Odometry& msg) {
    // Reuse our pure C++20 //core/math Quaternion to extract planar yaw from ROS 2 odometry.
    const auto& q_msg = msg.pose.pose.orientation;
    const math::Quaternion q(q_msg.w, q_msg.x, q_msg.y, q_msg.z);
    current_pose_ =
        math::Pose2D{msg.pose.pose.position.x, msg.pose.pose.position.y, q.to_rpy().yaw};
    has_odom_ = true;
  }

  void control_step() {
    if (!has_odom_) {
      return;
    }

    // Track active slice of the loop so we don't immediately match the final point at (0, 0)
    // before departing on lap 1!
    if (!departed_origin_ && current_pose_.position().distance_to(path_.front()) > 0.5) {
      departed_origin_ = true;
    }

    const std::vector<math::Point2D>& active_path =
        departed_origin_ ? path_ : first_leg_preview();
    const VelocityCommand cmd = controller_.compute(current_pose_, active_path);

    geometry_msgs::msg::TwistStamped twist_msg;
    twist_msg.header.stamp = this->now();
    twist_msg.header.frame_id = "base_footprint";
    twist_msg.twist.linear.x = cmd.linear_x;
    twist_msg.twist.angular.z = cmd.angular_z;
    cmd_pub_->publish(twist_msg);

    if (departed_origin_ && cmd.goal_reached && !goal_logged_) {
      RCLCPP_INFO(this->get_logger(),
                  "Factory loop complete! Reached goal at (%.2f, %.2f).", current_pose_.x,
                  current_pose_.y);
      goal_logged_ = true;
    }
  }

  // First 20 waypoints (East leg) used for the first 0.5 m of departure so closed-loop
  // path_.back() == (0, 0) doesn't trigger goal_reached immediately on startup.
  const std::vector<math::Point2D>& first_leg_preview() {
    if (departure_slice_.empty()) {
      const std::size_t count = std::min<std::size_t>(20, path_.size());
      departure_slice_.assign(path_.begin(), path_.begin() + static_cast<std::ptrdiff_t>(count));
    }
    return departure_slice_;
  }

  PurePursuitController controller_;
  std::vector<math::Point2D> path_;
  std::vector<math::Point2D> departure_slice_;
  math::Pose2D current_pose_{};
  bool has_odom_{false};
  bool departed_origin_{false};
  bool goal_logged_{false};

  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::TimerBase::SharedPtr control_timer_;
};

}  // namespace
}  // namespace apex::control

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<apex::control::PurePursuitNode>());
  rclcpp::shutdown();
  return 0;
}
