/**
 * @file mission_executive_node.cpp
 * @brief BehaviorTree.CPP v4 whole-body mission executive uniting Navigation, Perception,
 *        Manipulation, Coordinated Base Docking, and Fault Recovery for apex_moma.
 */

#include <Eigen/Core>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <future>
#include <memory>
#include <mutex>
#include <numbers>
#include <optional>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "behaviortree_cpp/bt_factory.h"
#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "core/autonomy/docking_planner.hpp"
#include "core/kinematics/ik_solver.hpp"
#include "core/kinematics/kinematic_chain.hpp"
#include "core/kinematics/trajectory.hpp"
#include "core/math/pose2d.hpp"
#include "core/math/quaternion.hpp"
#include "core/math/transform3d.hpp"
#include "core/math/vec3d.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"

namespace {

using FollowJointTrajectory = control_msgs::action::FollowJointTrajectory;
using NavigateToPoseAction = nav2_msgs::action::NavigateToPose;

const std::array<std::string, 6> kArmJointNames = {
    "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
    "wrist_1_joint",      "wrist_2_joint",       "wrist_3_joint",
};

const std::array<std::string, 2> kGripperJointNames = {
    "left_finger_joint",
    "right_finger_joint",
};

/**
 * @brief Shared ROS 2 hardware/perception interface accessed by all BehaviorTree.CPP leaf nodes.
 */
class RobotMissionContext {
 public:
  explicit RobotMissionContext(const rclcpp::Node::SharedPtr& node)
      : node_(node),
        arm_(apex::kinematics::make_ur5e_chain()),
        ik_solver_(apex::kinematics::IkConfig{
            .max_iterations = 300,
            .pos_tolerance = 2e-3,
            .rot_tolerance = 5e-3,
            .damping = 0.03,
            .max_step_norm = 0.4,
        }),
        current_q_(Eigen::VectorXd::Zero(6)),
        battery_monitor_(20.0, 95.0) {
    joint_sub_ = node_->create_subscription<sensor_msgs::msg::JointState>(
        "/joint_states", 10, [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
          std::scoped_lock lock(state_mtx_);
          std::unordered_map<std::string, double> by_name;
          for (std::size_t i = 0; i < msg->name.size() && i < msg->position.size(); ++i) {
            by_name[msg->name[i]] = msg->position[i];
          }
          bool all_arm = true;
          for (std::size_t j = 0; j < kArmJointNames.size(); ++j) {
            const auto it = by_name.find(kArmJointNames[j]);
            if (it == by_name.end()) {
              all_arm = false;
              break;
            }
            current_q_(static_cast<Eigen::Index>(j)) = it->second;
          }
          if (all_arm) {
            has_joint_state_ = true;
          }
          if (const auto it = by_name.find("left_finger_joint"); it != by_name.end()) {
            left_finger_pos_ = it->second;
          }
          if (const auto it = by_name.find("right_finger_joint"); it != by_name.end()) {
            right_finger_pos_ = it->second;
          }
        });

    battery_sub_ = node_->create_subscription<sensor_msgs::msg::BatteryState>(
        "/robot/battery_state", 10, [this](const sensor_msgs::msg::BatteryState::SharedPtr msg) {
          std::scoped_lock lock(state_mtx_);
          battery_soc_pct_ = static_cast<double>(msg->percentage) * 100.0;
          (void)battery_monitor_.update(battery_soc_pct_);
        });

    detection_sub_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
        "/perception/detected_object", 10,
        [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
          std::scoped_lock lock(state_mtx_);
          if (collecting_detections_) {
            detections_.push_back(apex::math::Vec3D{
                msg->pose.position.x,
                msg->pose.position.y,
                msg->pose.position.z,
            });
          }
        });

    arm_client_ = rclcpp_action::create_client<FollowJointTrajectory>(
        node_, "/arm_controller/follow_joint_trajectory");
    gripper_client_ = rclcpp_action::create_client<FollowJointTrajectory>(
        node_, "/gripper_controller/follow_joint_trajectory");
    nav_client_ = rclcpp_action::create_client<NavigateToPoseAction>(node_, "/navigate_to_pose");
    recharge_client_ = node_->create_client<std_srvs::srv::Trigger>("/fault_injector/recharge");
  }

  rclcpp::Logger logger() const { return node_->get_logger(); }
  rclcpp::Node::SharedPtr node() const { return node_; }

  bool wait_for_joint_states(double timeout_sec = 15.0) {
    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::milliseconds(static_cast<int>(timeout_sec * 1000));
    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
      {
        std::scoped_lock lock(state_mtx_);
        if (has_joint_state_) return true;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    return false;
  }

  double battery_soc_pct() const {
    std::scoped_lock lock(state_mtx_);
    return battery_soc_pct_;
  }

  bool needs_recharge() const {
    std::scoped_lock lock(state_mtx_);
    return battery_monitor_.needs_recharge();
  }

  std::pair<double, double> finger_positions() const {
    std::scoped_lock lock(state_mtx_);
    return {left_finger_pos_, right_finger_pos_};
  }

  bool move_arm_joints(const Eigen::VectorXd& target_q, double duration_sec) {
    if (!arm_client_->wait_for_action_server(std::chrono::seconds(10))) {
      RCLCPP_ERROR(logger(), "arm_controller action server unavailable.");
      return false;
    }

    Eigen::VectorXd start_q(6);
    {
      std::scoped_lock lock(state_mtx_);
      start_q = current_q_;
    }

    const apex::kinematics::QuinticTrajectory traj(start_q, target_q, duration_sec);
    const auto samples = traj.sample_uniform(0.05);

    FollowJointTrajectory::Goal goal_msg;
    goal_msg.trajectory.joint_names.assign(kArmJointNames.begin(), kArmJointNames.end());
    goal_msg.trajectory.points.reserve(samples.size());
    for (std::size_t k = 1; k < samples.size(); ++k) {
      trajectory_msgs::msg::JointTrajectoryPoint pt;
      pt.positions.resize(6);
      pt.velocities.resize(6);
      pt.accelerations.resize(6);
      for (int j = 0; j < 6; ++j) {
        pt.positions[static_cast<std::size_t>(j)] = samples[k].position(j);
        pt.velocities[static_cast<std::size_t>(j)] = samples[k].velocity(j);
        pt.accelerations[static_cast<std::size_t>(j)] = samples[k].acceleration(j);
      }
      const auto sec = static_cast<int32_t>(std::floor(samples[k].time));
      pt.time_from_start.sec = sec;
      pt.time_from_start.nanosec =
          static_cast<uint32_t>((samples[k].time - static_cast<double>(sec)) * 1e9);
      goal_msg.trajectory.points.push_back(std::move(pt));
    }

    return send_fjt_blocking(arm_client_, goal_msg);
  }

  bool move_tcp_to(const std::string& label, const apex::math::Transform3D& target_pose,
                   double duration_sec) {
    Eigen::VectorXd seed_q(6);
    {
      std::scoped_lock lock(state_mtx_);
      seed_q = current_q_;
    }
    const apex::kinematics::IkResult ik = ik_solver_.solve(arm_, target_pose, seed_q);
    if (!ik.converged) {
      RCLCPP_ERROR(logger(), "[%s] DLS IK failed (pos_err=%.4f m, rot_err=%.4f rad).",
                   label.c_str(), ik.position_error, ik.orientation_error);
      return false;
    }
    RCLCPP_INFO(logger(), "[%s] DLS IK converged in %d iters -> executing %.1f s motion.",
                label.c_str(), ik.iterations, duration_sec);
    return move_arm_joints(ik.joint_angles, duration_sec);
  }

  bool set_gripper(double finger_pos_m, double duration_sec = 0.9) {
    if (!gripper_client_->wait_for_action_server(std::chrono::seconds(10))) {
      RCLCPP_ERROR(logger(), "gripper_controller action server unavailable.");
      return false;
    }
    FollowJointTrajectory::Goal goal_msg;
    goal_msg.trajectory.joint_names.assign(kGripperJointNames.begin(), kGripperJointNames.end());
    trajectory_msgs::msg::JointTrajectoryPoint pt;
    pt.positions = {finger_pos_m, finger_pos_m};
    pt.time_from_start.sec = static_cast<int32_t>(std::floor(duration_sec));
    pt.time_from_start.nanosec =
        static_cast<uint32_t>((duration_sec - std::floor(duration_sec)) * 1e9);
    goal_msg.trajectory.points.push_back(std::move(pt));
    return send_fjt_blocking(gripper_client_, goal_msg);
  }

  bool navigate_to(double x, double y, double yaw, const std::string& label,
                   bool allow_low_battery) {
    RCLCPP_INFO(logger(), "[Nav2] Navigating to %s (%.2f, %.2f, yaw=%.2f rad)...", label.c_str(), x,
                y, yaw);
    if (!nav_client_->wait_for_action_server(std::chrono::seconds(15))) {
      RCLCPP_ERROR(logger(), "[Nav2] /navigate_to_pose action server unavailable!");
      return false;
    }

    NavigateToPoseAction::Goal goal;
    goal.pose.header.frame_id = "map";
    goal.pose.header.stamp = node_->get_clock()->now();
    goal.pose.pose.position.x = x;
    goal.pose.pose.position.y = y;
    goal.pose.pose.orientation.z = std::sin(0.5 * yaw);
    goal.pose.pose.orientation.w = std::cos(0.5 * yaw);

    auto goal_future = nav_client_->async_send_goal(goal);
    if (goal_future.wait_for(std::chrono::seconds(10)) != std::future_status::ready) {
      RCLCPP_ERROR(logger(), "[Nav2] Timed out sending goal to %s.", label.c_str());
      return false;
    }
    auto goal_handle = goal_future.get();
    if (!goal_handle) {
      RCLCPP_WARN(logger(),
                  "[Nav2] Goal to %s rejected (is bt_navigator active yet? Waiting 2 s...).",
                  label.c_str());
      std::this_thread::sleep_for(std::chrono::seconds(2));
      return false;
    }

    auto result_future = nav_client_->async_get_result(goal_handle);
    while (rclcpp::ok()) {
      if (result_future.wait_for(std::chrono::milliseconds(150)) == std::future_status::ready) {
        const auto wrapped = result_future.get();
        const bool ok = (wrapped.code == rclcpp_action::ResultCode::SUCCEEDED);
        RCLCPP_INFO(logger(), "[Nav2] %s %s.", label.c_str(), ok ? "REACHED" : "FAILED");
        return ok;
      }
      // Preempt navigation immediately if battery fault triggers mid-transit!
      if (!allow_low_battery && needs_recharge()) {
        RCLCPP_WARN(logger(),
                    "[Nav2] LOW BATTERY (%.1f%%) detected mid-transit! Canceling goal to %s.",
                    battery_soc_pct(), label.c_str());
        (void)nav_client_->async_cancel_goal(goal_handle);
        return false;
      }
    }
    return false;
  }

  std::optional<apex::math::Vec3D> collect_detections(double timeout_sec,
                                                      std::size_t required_samples = 3) {
    {
      std::scoped_lock lock(state_mtx_);
      detections_.clear();
      collecting_detections_ = true;
    }
    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::milliseconds(static_cast<int>(timeout_sec * 1000));
    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
      {
        std::scoped_lock lock(state_mtx_);
        if (detections_.size() >= required_samples) {
          collecting_detections_ = false;
          apex::math::Vec3D avg{0.0, 0.0, 0.0};
          for (const auto& d : detections_) avg = avg + d;
          return avg * (1.0 / static_cast<double>(detections_.size()));
        }
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    std::scoped_lock lock(state_mtx_);
    collecting_detections_ = false;
    return std::nullopt;
  }

  bool trigger_recharge() {
    just_recharged_.store(true);
    if (!recharge_client_->wait_for_service(std::chrono::seconds(5))) {
      RCLCPP_WARN(logger(), "Recharge service unavailable; assuming simulated dock charge.");
      return true;
    }
    auto req = std::make_shared<std_srvs::srv::Trigger::Request>();
    auto fut = recharge_client_->async_send_request(req);
    return fut.wait_for(std::chrono::seconds(5)) == std::future_status::ready;
  }

  bool consume_just_recharged() { return just_recharged_.exchange(false); }

 private:
  bool send_fjt_blocking(const rclcpp_action::Client<FollowJointTrajectory>::SharedPtr& client,
                         const FollowJointTrajectory::Goal& goal) {
    auto goal_future = client->async_send_goal(goal);
    if (goal_future.wait_for(std::chrono::seconds(10)) != std::future_status::ready) {
      return false;
    }
    auto handle = goal_future.get();
    if (!handle) {
      return false;
    }
    auto res_future = client->async_get_result(handle);
    while (rclcpp::ok()) {
      if (res_future.wait_for(std::chrono::milliseconds(100)) == std::future_status::ready) {
        return res_future.get().code == rclcpp_action::ResultCode::SUCCEEDED;
      }
    }
    return false;
  }

  rclcpp::Node::SharedPtr node_;
  apex::kinematics::KinematicChain arm_;
  apex::kinematics::DlsIkSolver ik_solver_;

  mutable std::mutex state_mtx_;
  Eigen::VectorXd current_q_;
  bool has_joint_state_{false};
  double left_finger_pos_{0.02};
  double right_finger_pos_{0.02};
  double battery_soc_pct_{100.0};
  apex::autonomy::BatteryMonitor battery_monitor_;
  bool collecting_detections_{false};
  std::vector<apex::math::Vec3D> detections_;
  std::atomic<bool> just_recharged_{false};

  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  rclcpp::Subscription<sensor_msgs::msg::BatteryState>::SharedPtr battery_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr detection_sub_;
  rclcpp_action::Client<FollowJointTrajectory>::SharedPtr arm_client_;
  rclcpp_action::Client<FollowJointTrajectory>::SharedPtr gripper_client_;
  rclcpp_action::Client<NavigateToPoseAction>::SharedPtr nav_client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr recharge_client_;
};

using ContextPtr = std::shared_ptr<RobotMissionContext>;

// -------------------- BehaviorTree.CPP v4 Leaf Nodes --------------------

/// @brief Condition leaf: returns SUCCESS when BatteryMonitor hysteresis is in recharge mode.
class IsBatteryLow : public BT::ConditionNode {
 public:
  IsBatteryLow(const std::string& name, const BT::NodeConfig& cfg, ContextPtr ctx)
      : BT::ConditionNode(name, cfg), ctx_(std::move(ctx)) {}

  static BT::PortsList providedPorts() {
    return {BT::InputPort<double>("threshold", 20.0, "SOC %")};
  }

  BT::NodeStatus tick() override {
    if (ctx_->needs_recharge()) {
      RCLCPP_WARN(ctx_->logger(), "[BT] IsBatteryLow TRIGGERED (SOC = %.1f%%)!",
                  ctx_->battery_soc_pct());
      return BT::NodeStatus::SUCCESS;
    }
    return BT::NodeStatus::FAILURE;
  }

 private:
  ContextPtr ctx_;
};

/// @brief Action leaf: simulates charging dwell at dock and calls /fault_injector/recharge.
class RechargeBattery : public BT::SyncActionNode {
 public:
  RechargeBattery(const std::string& name, const BT::NodeConfig& cfg, ContextPtr ctx)
      : BT::SyncActionNode(name, cfg), ctx_(std::move(ctx)) {}

  static BT::PortsList providedPorts() {
    return {BT::InputPort<double>("target_soc", 95.0, "Target SOC %")};
  }

  BT::NodeStatus tick() override {
    RCLCPP_INFO(ctx_->logger(), "[BT] Docked at charger — recharging battery...");
    std::this_thread::sleep_for(std::chrono::seconds(2));
    if (!ctx_->trigger_recharge()) {
      return BT::NodeStatus::FAILURE;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(400));
    RCLCPP_INFO(ctx_->logger(), "[BT] Battery recharged to %.1f%%! Resuming operations.",
                ctx_->battery_soc_pct());
    return BT::NodeStatus::SUCCESS;
  }

 private:
  ContextPtr ctx_;
};

/// @brief Action leaf: computes optimal SE(2) docking pose via apex::autonomy::compute_dock_pose.
class ComputeDockPose : public BT::SyncActionNode {
 public:
  ComputeDockPose(const std::string& name, const BT::NodeConfig& cfg, ContextPtr ctx)
      : BT::SyncActionNode(name, cfg), ctx_(std::move(ctx)) {}

  static BT::PortsList providedPorts() {
    return {
        BT::InputPort<double>("target_x"),     BT::InputPort<double>("target_y"),
        BT::InputPort<double>("approach_yaw"), BT::OutputPort<double>("dock_x"),
        BT::OutputPort<double>("dock_y"),      BT::OutputPort<double>("dock_yaw"),
    };
  }

  BT::NodeStatus tick() override {
    const auto tx = getInput<double>("target_x");
    const auto ty = getInput<double>("target_y");
    const auto yaw = getInput<double>("approach_yaw");
    if (!tx || !ty || !yaw) {
      return BT::NodeStatus::FAILURE;
    }
    const apex::math::Pose2D dock =
        apex::autonomy::compute_dock_pose(apex::math::Point2D{*tx, *ty}, *yaw);
    setOutput("dock_x", dock.x);
    setOutput("dock_y", dock.y);
    setOutput("dock_yaw", dock.theta);
    RCLCPP_INFO(ctx_->logger(),
                "[BT] Coordinated dock pose for target (%.2f, %.2f) -> base (%.2f, %.2f, %.2f rad)",
                *tx, *ty, dock.x, dock.y, dock.theta);
    return BT::NodeStatus::SUCCESS;
  }

 private:
  ContextPtr ctx_;
};

/// @brief Action leaf: sends a map-frame goal to Nav2 /navigate_to_pose with battery preemption.
class NavigateToPoseNode : public BT::SyncActionNode {
 public:
  NavigateToPoseNode(const std::string& name, const BT::NodeConfig& cfg, ContextPtr ctx)
      : BT::SyncActionNode(name, cfg), ctx_(std::move(ctx)) {}

  static BT::PortsList providedPorts() {
    return {
        BT::InputPort<double>("x"),
        BT::InputPort<double>("y"),
        BT::InputPort<double>("yaw"),
        BT::InputPort<std::string>("label", "Goal", "Human label"),
        BT::InputPort<bool>("allow_low_battery", false,
                            "Allow transit during low-battery recovery"),
    };
  }

  BT::NodeStatus tick() override {
    const auto x = getInput<double>("x");
    const auto y = getInput<double>("y");
    const auto yaw = getInput<double>("yaw");
    const std::string label = getInput<std::string>("label").value_or("Goal");
    const bool allow_low = getInput<bool>("allow_low_battery").value_or(false);
    if (!x || !y || !yaw) {
      return BT::NodeStatus::FAILURE;
    }
    return ctx_->navigate_to(*x, *y, *yaw, label, allow_low) ? BT::NodeStatus::SUCCESS
                                                             : BT::NodeStatus::FAILURE;
  }

 private:
  ContextPtr ctx_;
};

/// @brief Action leaf: folds the 6-DOF arm into a compact transit pose above the chassis.
class StowArmNode : public BT::SyncActionNode {
 public:
  StowArmNode(const std::string& name, const BT::NodeConfig& cfg, ContextPtr ctx)
      : BT::SyncActionNode(name, cfg), ctx_(std::move(ctx)) {}

  static BT::PortsList providedPorts() {
    return {BT::InputPort<bool>("keep_gripper", false, "Preserve current gripper finger state")};
  }

  BT::NodeStatus tick() override {
    const bool keep_gripper = getInput<bool>("keep_gripper").value_or(false);
    RCLCPP_INFO(ctx_->logger(), "[BT] Stowing 6-DOF arm safely for transit (keep_gripper=%s).",
                keep_gripper ? "true" : "false");
    Eigen::VectorXd stow_q(6);
    stow_q << 0.0, -0.55, 1.35, -0.80, 0.0, 0.0;
    if (!ctx_->move_arm_joints(stow_q, 2.0)) {
      return BT::NodeStatus::FAILURE;
    }
    if (!keep_gripper) {
      (void)ctx_->set_gripper(0.038, 0.7);
    }
    return BT::NodeStatus::SUCCESS;
  }

 private:
  ContextPtr ctx_;
};

/// @brief Action leaf: aims eye-in-hand camera at table and averages 3 live 3D object detections.
class DetectWorkpieceNode : public BT::SyncActionNode {
 public:
  DetectWorkpieceNode(const std::string& name, const BT::NodeConfig& cfg, ContextPtr ctx)
      : BT::SyncActionNode(name, cfg), ctx_(std::move(ctx)) {}

  static BT::PortsList providedPorts() {
    return {
        BT::InputPort<double>("timeout_sec", 12.0, "Max wait for RGB-D detections"),
        BT::OutputPort<double>("obj_x"),
        BT::OutputPort<double>("obj_y"),
        BT::OutputPort<double>("obj_z"),
    };
  }

  BT::NodeStatus tick() override {
    const double timeout = getInput<double>("timeout_sec").value_or(12.0);
    if (!ctx_->set_gripper(0.038, 0.7)) {
      return BT::NodeStatus::FAILURE;
    }
    Eigen::VectorXd scan_q(6);
    scan_q << 0.0, -0.35, 0.85, -0.05, 0.0, 0.0;
    RCLCPP_INFO(ctx_->logger(), "[BT] Moving to scan_table pose & detecting workpiece...");
    if (!ctx_->move_arm_joints(scan_q, 2.0)) {
      return BT::NodeStatus::FAILURE;
    }
    const auto obj = ctx_->collect_detections(timeout, 3);
    if (!obj.has_value()) {
      RCLCPP_WARN(ctx_->logger(), "[BT] Sensor dropout / no workpiece detected within %.1f s!",
                  timeout);
      return BT::NodeStatus::FAILURE;
    }
    setOutput("obj_x", obj->x);
    setOutput("obj_y", obj->y);
    setOutput("obj_z", obj->z);
    RCLCPP_INFO(ctx_->logger(), "[BT] Detected workpiece at (%.3f, %.3f, %.3f) m.", obj->x, obj->y,
                obj->z);
    return BT::NodeStatus::SUCCESS;
  }

 private:
  ContextPtr ctx_;
};

/// @brief Action leaf: executes top-down vertical grasp via DLS IK + QuinticTrajectory splines.
class ExecuteVisionGraspNode : public BT::SyncActionNode {
 public:
  ExecuteVisionGraspNode(const std::string& name, const BT::NodeConfig& cfg, ContextPtr ctx)
      : BT::SyncActionNode(name, cfg), ctx_(std::move(ctx)) {}

  static BT::PortsList providedPorts() {
    return {
        BT::InputPort<double>("obj_x"),
        BT::InputPort<double>("obj_y"),
        BT::InputPort<double>("obj_z"),
    };
  }

  BT::NodeStatus tick() override {
    const auto ox = getInput<double>("obj_x");
    const auto oy = getInput<double>("obj_y");
    const auto oz = getInput<double>("obj_z");
    if (!ox || !oy || !oz) {
      return BT::NodeStatus::FAILURE;
    }

    const auto top_down = apex::math::Quaternion::from_rpy(0.0, 0.5 * std::numbers::pi, 0.0);
    // Keep pre_grasp & lift well inside the 0.817 m arm reach sphere even at Nav2 docking
    // tolerance.
    const apex::math::Transform3D pre_grasp({*ox, *oy, *oz + 0.10}, top_down);
    const apex::math::Transform3D grasp({*ox, *oy, *oz}, top_down);
    const apex::math::Transform3D lift({*ox - 0.06, *oy, *oz + 0.14}, top_down);

    if (!ctx_->move_tcp_to("Pre-Grasp", pre_grasp, 2.4)) return BT::NodeStatus::FAILURE;
    if (!ctx_->move_tcp_to("Descend Grasp", grasp, 1.8)) return BT::NodeStatus::FAILURE;
    if (!ctx_->set_gripper(0.006, 1.0)) return BT::NodeStatus::FAILURE;
    std::this_thread::sleep_for(std::chrono::milliseconds(400));
    if (!ctx_->move_tcp_to("Lift Part", lift, 2.0)) return BT::NodeStatus::FAILURE;
    return BT::NodeStatus::SUCCESS;
  }

 private:
  ContextPtr ctx_;
};

/// @brief Action leaf: checks live finger gap to detect dropped-part faults for BT retry.
class VerifyGraspHeldNode : public BT::SyncActionNode {
 public:
  VerifyGraspHeldNode(const std::string& name, const BT::NodeConfig& cfg, ContextPtr ctx)
      : BT::SyncActionNode(name, cfg), ctx_(std::move(ctx)) {}

  static BT::PortsList providedPorts() { return {}; }

  BT::NodeStatus tick() override {
    const auto [left, right] = ctx_->finger_positions();
    const bool held = apex::autonomy::is_grasp_held(left, right);
    if (held) {
      RCLCPP_INFO(ctx_->logger(),
                  "[BT] VerifyGraspHeld PASSED (fingers = %.4f m, %.4f m — part securely gripped).",
                  left, right);
      return BT::NodeStatus::SUCCESS;
    }
    RCLCPP_WARN(ctx_->logger(),
                "[BT] VerifyGraspHeld FAILED (fingers = %.4f m, %.4f m — dropped/empty jaws! "
                "Triggering retry recovery).",
                left, right);
    return BT::NodeStatus::FAILURE;
  }

 private:
  ContextPtr ctx_;
};

/// @brief Action leaf: lowers workpiece onto destination workstation, opens jaws, and retreats.
class PlaceWorkpieceNode : public BT::SyncActionNode {
 public:
  PlaceWorkpieceNode(const std::string& name, const BT::NodeConfig& cfg, ContextPtr ctx)
      : BT::SyncActionNode(name, cfg), ctx_(std::move(ctx)) {}

  static BT::PortsList providedPorts() { return {}; }

  BT::NodeStatus tick() override {
    const auto top_down = apex::math::Quaternion::from_rpy(0.0, 0.5 * std::numbers::pi, 0.0);
    const apex::math::Transform3D pre_place({0.62, -0.10, 0.56}, top_down);
    const apex::math::Transform3D place({0.62, -0.10, 0.455}, top_down);

    RCLCPP_INFO(ctx_->logger(), "[BT] Placing workpiece cleanly on drop zone...");
    if (!ctx_->move_tcp_to("Move Above Place", pre_place, 2.2)) return BT::NodeStatus::FAILURE;
    if (!ctx_->move_tcp_to("Lower to Place", place, 1.8)) return BT::NodeStatus::FAILURE;
    if (!ctx_->set_gripper(0.038, 0.9)) return BT::NodeStatus::FAILURE;
    if (!ctx_->move_tcp_to("Retreat Upward", pre_place, 1.6)) return BT::NodeStatus::FAILURE;
    return BT::NodeStatus::SUCCESS;
  }

 private:
  ContextPtr ctx_;
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("mission_executive_node");

  const std::string default_tree =
      ament_index_cpp::get_package_share_directory("apex_autonomy") + "/trees/kitting_mission.xml";
  const std::string tree_file = node->declare_parameter<std::string>("tree_file", default_tree);

  auto ctx = std::make_shared<RobotMissionContext>(node);

  // Spin ROS 2 callbacks on a dedicated background thread so BT nodes stay non-blocking.
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  std::thread spin_thread([&executor]() { executor.spin(); });

  if (!ctx->wait_for_joint_states(15.0)) {
    RCLCPP_ERROR(node->get_logger(),
                 "Timed out waiting for /joint_states. Is sim.launch.py running?");
    executor.cancel();
    spin_thread.join();
    rclcpp::shutdown();
    return 1;
  }

  BT::BehaviorTreeFactory factory;
  factory.registerNodeType<IsBatteryLow>("IsBatteryLow", ctx);
  factory.registerNodeType<RechargeBattery>("RechargeBattery", ctx);
  factory.registerNodeType<ComputeDockPose>("ComputeDockPose", ctx);
  factory.registerNodeType<NavigateToPoseNode>("NavigateToPose", ctx);
  factory.registerNodeType<StowArmNode>("StowArm", ctx);
  factory.registerNodeType<DetectWorkpieceNode>("DetectWorkpiece", ctx);
  factory.registerNodeType<ExecuteVisionGraspNode>("ExecuteVisionGrasp", ctx);
  factory.registerNodeType<VerifyGraspHeldNode>("VerifyGraspHeld", ctx);
  factory.registerNodeType<PlaceWorkpieceNode>("PlaceWorkpiece", ctx);

  RCLCPP_INFO(node->get_logger(), "Loading BehaviorTree XML: %s", tree_file.c_str());
  BT::Tree tree = factory.createTreeFromFile(tree_file);

  // Tick the Behavior Tree until nominal mission succeeds (or recovers & retries cleanly).
  BT::NodeStatus status = BT::NodeStatus::RUNNING;
  while (rclcpp::ok()) {
    status = tree.tickOnce();
    if (status == BT::NodeStatus::SUCCESS) {
      if (ctx->consume_just_recharged()) {
        RCLCPP_INFO(node->get_logger(),
                    "Battery recovery finished — automatically resuming nominal kitting mission!");
      } else {
        RCLCPP_INFO(node->get_logger(), "BehaviorTree mission completed with SUCCESS!");
        break;
      }
    } else if (status == BT::NodeStatus::FAILURE) {
      RCLCPP_WARN(node->get_logger(),
                  "BehaviorTree returned FAILURE; retrying tree in 1.0 s for fault recovery...");
      std::this_thread::sleep_for(std::chrono::seconds(1));
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }

  executor.cancel();
  spin_thread.join();
  rclcpp::shutdown();
  return (status == BT::NodeStatus::SUCCESS) ? 0 : 1;
}
