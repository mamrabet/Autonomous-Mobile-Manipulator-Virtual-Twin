/**
 * @file ik_pick_demo_node.cpp
 * @brief Live Gazebo manipulation demo powered by our pure C++20 //core/kinematics library.
 *
 * Reads current arm joint angles from /joint_states, solves 6-DOF Damped Least Squares IK
 * (apex::kinematics::DlsIkSolver) for a sequence of 3D Cartesian TCP waypoints in arm_base_link,
 * generates C^2-smooth minimum-jerk QuinticTrajectory segments, and executes them on Gazebo's
 * arm_controller and gripper_controller via FollowJointTrajectory actions.
 */

#include <Eigen/Core>
#include <array>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <thread>
#include <tuple>
#include <unordered_map>
#include <vector>

#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "core/kinematics/ik_solver.hpp"
#include "core/kinematics/kinematic_chain.hpp"
#include "core/kinematics/trajectory.hpp"
#include "core/math/quaternion.hpp"
#include "core/math/transform3d.hpp"
#include "core/math/vec3d.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"

namespace {

using FollowJointTrajectory = control_msgs::action::FollowJointTrajectory;
using GoalHandleFjt = rclcpp_action::ClientGoalHandle<FollowJointTrajectory>;

const std::array<std::string, 6> kArmJointNames = {
    "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
    "wrist_1_joint",      "wrist_2_joint",       "wrist_3_joint",
};

const std::array<std::string, 2> kGripperJointNames = {
    "left_finger_joint",
    "right_finger_joint",
};

class IkPickDemoNode : public rclcpp::Node {
 public:
  IkPickDemoNode()
      : Node("ik_pick_demo_node"),
        arm_(apex::kinematics::make_ur5e_chain()),
        ik_solver_(apex::kinematics::IkConfig{
            .max_iterations = 200,
            .pos_tolerance = 1e-4,
            .rot_tolerance = 1e-3,
            .damping = 0.05,
            .max_step_norm = 0.4,
        }),
        current_q_(Eigen::VectorXd::Zero(6)) {
    joint_state_sub_ = create_subscription<sensor_msgs::msg::JointState>(
        "/joint_states", 10,
        [this](const sensor_msgs::msg::JointState::SharedPtr msg) { on_joint_state(*msg); });

    arm_client_ = rclcpp_action::create_client<FollowJointTrajectory>(
        this, "/arm_controller/follow_joint_trajectory");
    gripper_client_ = rclcpp_action::create_client<FollowJointTrajectory>(
        this, "/gripper_controller/follow_joint_trajectory");
  }

  bool wait_for_ready() {
    RCLCPP_INFO(get_logger(),
                "Waiting for arm_controller, gripper_controller, and /joint_states...");
    if (!arm_client_->wait_for_action_server(std::chrono::seconds(15)) ||
        !gripper_client_->wait_for_action_server(std::chrono::seconds(15))) {
      RCLCPP_ERROR(get_logger(), "Action servers not available. Is sim.launch.py running?");
      return false;
    }

    auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (rclcpp::ok() && !has_joint_state_ && std::chrono::steady_clock::now() < deadline) {
      rclcpp::spin_some(shared_from_this());
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    if (!has_joint_state_) {
      RCLCPP_ERROR(get_logger(), "Timed out waiting for /joint_states.");
      return false;
    }
    return true;
  }

  bool move_tcp_to(const std::string& label, const apex::math::Transform3D& target_pose,
                   double duration_sec) {
    const apex::kinematics::IkResult ik = ik_solver_.solve(arm_, target_pose, current_q_);
    if (!ik.converged) {
      RCLCPP_ERROR(get_logger(), "[%s] DLS IK did not converge (pos_err=%.4f m, rot_err=%.4f rad).",
                   label.c_str(), ik.position_error, ik.orientation_error);
      return false;
    }

    RCLCPP_INFO(get_logger(),
                "[%s] DLS IK converged in %d iters (pos_err=%.5f m, rot_err=%.5f rad). "
                "Executing %.1f s quintic trajectory...",
                label.c_str(), ik.iterations, ik.position_error, ik.orientation_error,
                duration_sec);

    // Generate C^2-smooth minimum-jerk quintic trajectory from current_q_ -> ik.joint_angles.
    const apex::kinematics::QuinticTrajectory traj(current_q_, ik.joint_angles, duration_sec);
    const auto samples = traj.sample_uniform(0.05);

    FollowJointTrajectory::Goal goal_msg;
    goal_msg.trajectory.joint_names.assign(kArmJointNames.begin(), kArmJointNames.end());
    goal_msg.trajectory.points.reserve(samples.size());

    // Skip t = 0 sample (controller starts from current state cleanly).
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
      const auto nsec = static_cast<uint32_t>((samples[k].time - static_cast<double>(sec)) * 1e9);
      pt.time_from_start.sec = sec;
      pt.time_from_start.nanosec = nsec;
      goal_msg.trajectory.points.push_back(std::move(pt));
    }

    if (!send_and_wait(arm_client_, goal_msg)) {
      return false;
    }
    current_q_ = ik.joint_angles;
    return true;
  }

  bool set_gripper(const std::string& label, double finger_pos_m, double duration_sec = 0.8) {
    RCLCPP_INFO(get_logger(), "[%s] Commanding gripper fingers -> %.3f m", label.c_str(),
                finger_pos_m);
    FollowJointTrajectory::Goal goal_msg;
    goal_msg.trajectory.joint_names.assign(kGripperJointNames.begin(), kGripperJointNames.end());

    trajectory_msgs::msg::JointTrajectoryPoint pt;
    pt.positions = {finger_pos_m, finger_pos_m};
    pt.time_from_start.sec = static_cast<int32_t>(std::floor(duration_sec));
    pt.time_from_start.nanosec =
        static_cast<uint32_t>((duration_sec - std::floor(duration_sec)) * 1e9);
    goal_msg.trajectory.points.push_back(std::move(pt));
    return send_and_wait(gripper_client_, goal_msg);
  }

  void run_demo() {
    // 3D Cartesian TCP targets expressed in arm_base_link (orientation = level forward +X).
    const auto level_fwd = apex::math::Quaternion::identity();
    const auto slight_down = apex::math::Quaternion::from_rpy(0.0, 0.35, 0.0);
    const auto turn_right = apex::math::Quaternion::from_rpy(0.0, 0.25, -0.55);

    const std::vector<std::tuple<std::string, apex::math::Transform3D, double>> pick_steps = {
        {"1. Pre-Grasp (Front)", apex::math::Transform3D({0.55, 0.11, 0.65}, level_fwd), 2.5},
        {"2. Grasp Reach", apex::math::Transform3D({0.68, 0.11, 0.48}, slight_down), 2.0},
    };
    const std::vector<std::tuple<std::string, apex::math::Transform3D, double>> place_steps = {
        {"3. Lift Part", apex::math::Transform3D({0.52, 0.11, 0.72}, level_fwd), 2.0},
        {"4. Swing to Workstation", apex::math::Transform3D({0.48, -0.32, 0.55}, turn_right), 2.5},
        {"5. Return to Ready", apex::math::Transform3D({0.46, 0.11, 0.78}, level_fwd), 2.5},
    };

    if (!set_gripper("Open Gripper", 0.038)) return;
    for (const auto& [name, pose, dur] : pick_steps) {
      if (!move_tcp_to(name, pose, dur)) return;
    }
    if (!set_gripper("Close Gripper (Grasp)", 0.004)) return;
    for (const auto& [name, pose, dur] : place_steps) {
      if (!move_tcp_to(name, pose, dur)) return;
    }
    if (!set_gripper("Release Gripper", 0.038)) return;

    RCLCPP_INFO(get_logger(),
                "6-DOF custom DLS IK + Quintic Trajectory pick-and-place demo complete!");
  }

 private:
  void on_joint_state(const sensor_msgs::msg::JointState& msg) {
    std::unordered_map<std::string, double> by_name;
    for (std::size_t i = 0; i < msg.name.size() && i < msg.position.size(); ++i) {
      by_name[msg.name[i]] = msg.position[i];
    }
    for (std::size_t j = 0; j < kArmJointNames.size(); ++j) {
      const auto it = by_name.find(kArmJointNames[j]);
      if (it == by_name.end()) {
        return;
      }
      current_q_(static_cast<Eigen::Index>(j)) = it->second;
    }
    has_joint_state_ = true;
  }

  bool send_and_wait(const rclcpp_action::Client<FollowJointTrajectory>::SharedPtr& client,
                     const FollowJointTrajectory::Goal& goal) {
    auto goal_future = client->async_send_goal(goal);
    if (rclcpp::spin_until_future_complete(shared_from_this(), goal_future) !=
        rclcpp::FutureReturnCode::SUCCESS) {
      RCLCPP_ERROR(get_logger(), "Failed to send trajectory goal.");
      return false;
    }
    auto goal_handle = goal_future.get();
    if (!goal_handle) {
      RCLCPP_ERROR(get_logger(), "Trajectory goal was rejected by controller.");
      return false;
    }
    auto result_future = client->async_get_result(goal_handle);
    if (rclcpp::spin_until_future_complete(shared_from_this(), result_future) !=
        rclcpp::FutureReturnCode::SUCCESS) {
      RCLCPP_ERROR(get_logger(), "Failed while waiting for trajectory execution result.");
      return false;
    }
    const auto wrapped = result_future.get();
    if (wrapped.code != rclcpp_action::ResultCode::SUCCEEDED) {
      RCLCPP_ERROR(get_logger(), "Trajectory execution failed (result code %d).",
                   static_cast<int>(wrapped.code));
      return false;
    }
    return true;
  }

  apex::kinematics::KinematicChain arm_;
  apex::kinematics::DlsIkSolver ik_solver_;
  Eigen::VectorXd current_q_;
  bool has_joint_state_{false};

  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
  rclcpp_action::Client<FollowJointTrajectory>::SharedPtr arm_client_;
  rclcpp_action::Client<FollowJointTrajectory>::SharedPtr gripper_client_;
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<IkPickDemoNode>();
  if (node->wait_for_ready()) {
    node->run_demo();
  }
  rclcpp::shutdown();
  return 0;
}
