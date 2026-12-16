/**
 * @file vision_grasp_node.cpp
 * @brief End-to-end Vision-Guided Grasping node uniting //core/perception + //core/kinematics.
 *
 * Sequence:
 *   1. Open parallel gripper and move arm to `scan_table` pose (eye-in-hand camera looks at table).
 *   2. Collect and average 3 live 3D object detections from /perception/detected_object.
 *   3. Dynamically compute Pre-Grasp -> Grasp -> Lift -> Swing-to-Side poses from the detection.
 *   4. Solve each pose with DlsIkSolver, smooth with QuinticTrajectory, and execute on Gazebo!
 */

#include <Eigen/Core>
#include <array>
#include <chrono>
#include <cmath>
#include <memory>
#include <numbers>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "core/kinematics/ik_solver.hpp"
#include "core/kinematics/kinematic_chain.hpp"
#include "core/kinematics/trajectory.hpp"
#include "core/math/quaternion.hpp"
#include "core/math/transform3d.hpp"
#include "core/math/vec3d.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"

namespace {

using FollowJointTrajectory = control_msgs::action::FollowJointTrajectory;

const std::array<std::string, 6> kArmJointNames = {
    "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
    "wrist_1_joint",      "wrist_2_joint",       "wrist_3_joint",
};

const std::array<std::string, 2> kGripperJointNames = {
    "left_finger_joint",
    "right_finger_joint",
};

class VisionGraspNode : public rclcpp::Node {
 public:
  VisionGraspNode()
      : Node("vision_grasp_node"),
        arm_(apex::kinematics::make_ur5e_chain()),
        ik_solver_(apex::kinematics::IkConfig{
            .max_iterations = 250,
            .pos_tolerance = 1e-4,
            .rot_tolerance = 1e-3,
            .damping = 0.05,
            .max_step_norm = 0.4,
        }),
        current_q_(Eigen::VectorXd::Zero(6)) {
    joint_state_sub_ = create_subscription<sensor_msgs::msg::JointState>(
        "/joint_states", 10,
        [this](const sensor_msgs::msg::JointState::SharedPtr msg) { on_joint_state(*msg); });

    detection_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        "/perception/detected_object", 10,
        [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
          if (collecting_detections_) {
            detections_.push_back(apex::math::Vec3D{
                msg->pose.position.x,
                msg->pose.position.y,
                msg->pose.position.z,
            });
          }
        });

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
      RCLCPP_ERROR(get_logger(), "Action servers unavailable. Is sim.launch.py running?");
      return false;
    }

    auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (rclcpp::ok() && !has_joint_state_ && std::chrono::steady_clock::now() < deadline) {
      rclcpp::spin_some(shared_from_this());
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    return has_joint_state_;
  }

  void run_vision_pick() {
    // 1. Open gripper & move to scan_table vantage point so eye-in-hand camera sees tabletop.
    if (!set_gripper("Open Gripper", 0.038)) return;

    Eigen::VectorXd scan_q(6);
    scan_q << 0.0, -0.35, 0.85, -0.05, 0.0, 0.0;
    RCLCPP_INFO(get_logger(), "Moving arm to scan_table pose to observe workstation_east...");
    if (!move_joints_to(scan_q, 2.0)) return;

    // 2. Collect 3 fresh detections from object_detector_node and average for stability.
    detections_.clear();
    collecting_detections_ = true;
    RCLCPP_INFO(get_logger(),
                "Scanning tabletop via RGB-D camera (/perception/detected_object)...");

    auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(15);
    while (rclcpp::ok() && detections_.size() < 3U && std::chrono::steady_clock::now() < deadline) {
      rclcpp::spin_some(shared_from_this());
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    collecting_detections_ = false;

    if (detections_.empty()) {
      RCLCPP_ERROR(get_logger(),
                   "No object detected on /perception/detected_object! "
                   "Make sure enable_camera:=true and perception.launch.py are running.");
      return;
    }

    apex::math::Vec3D avg{0.0, 0.0, 0.0};
    for (const auto& d : detections_) {
      avg = avg + d;
    }
    const apex::math::Vec3D obj = avg * (1.0 / static_cast<double>(detections_.size()));
    RCLCPP_INFO(get_logger(),
                "Locked onto workpiece in arm_base_link at (%.3f, %.3f, %.3f) m (%zu samples)!",
                obj.x, obj.y, obj.z, detections_.size());

    // 3. Dynamically plan and execute Vertical Top-Down Grasp (pitch = +pi/2 -> gripper points -Z)!
    //    Pointing the gripper straight down keeps wrist_1/wrist_2/camera 12-18 cm ABOVE the
    //    wooden tabletop (z_arm = 0.38 m) so no wrist link can collide with the table!
    const auto top_down_rot = apex::math::Quaternion::from_rpy(0.0, 0.5 * std::numbers::pi, 0.0);
    const apex::math::Transform3D pre_grasp({obj.x, obj.y, obj.z + 0.16}, top_down_rot);
    const apex::math::Transform3D grasp_pose({obj.x, obj.y, obj.z}, top_down_rot);
    const apex::math::Transform3D lift_pose({obj.x, obj.y, obj.z + 0.18}, top_down_rot);
    const apex::math::Transform3D pre_place({obj.x - 0.05, obj.y - 0.28, obj.z + 0.18},
                                            top_down_rot);
    const apex::math::Transform3D place_pose({obj.x - 0.05, obj.y - 0.28, obj.z + 0.015},
                                             top_down_rot);

    if (!move_tcp_to("1. Top-Down Pre-Grasp", pre_grasp, 2.5)) return;
    if (!move_tcp_to("2. Descend Over Workpiece", grasp_pose, 1.8)) return;
    // Command firm inward pinch (0.006 m < 0.0195 m contact) so gz_ros2_control applies grip force.
    if (!set_gripper("3. Firmly Grip Workpiece", 0.006, 1.0)) return;
    std::this_thread::sleep_for(std::chrono::milliseconds(400));
    if (!move_tcp_to("4. Lift Workpiece", lift_pose, 2.0)) return;
    if (!move_tcp_to("5. Move Above Drop Zone", pre_place, 2.2)) return;
    if (!move_tcp_to("6. Lower to Drop Zone", place_pose, 1.8)) return;
    if (!set_gripper("7. Release Workpiece", 0.038, 1.0)) return;
    if (!move_tcp_to("8. Retreat Upward", pre_place, 1.5)) return;
    if (!move_joints_to(scan_q, 2.0)) return;

    RCLCPP_INFO(get_logger(), "Vision-guided pick-and-place mission complete!");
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

  bool move_joints_to(const Eigen::VectorXd& target_q, double duration_sec) {
    const apex::kinematics::QuinticTrajectory traj(current_q_, target_q, duration_sec);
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
      const auto nsec = static_cast<uint32_t>((samples[k].time - static_cast<double>(sec)) * 1e9);
      pt.time_from_start.sec = sec;
      pt.time_from_start.nanosec = nsec;
      goal_msg.trajectory.points.push_back(std::move(pt));
    }

    if (!send_and_wait(arm_client_, goal_msg)) {
      return false;
    }
    current_q_ = target_q;
    return true;
  }

  bool move_tcp_to(const std::string& label, const apex::math::Transform3D& target_pose,
                   double duration_sec) {
    const apex::kinematics::IkResult ik = ik_solver_.solve(arm_, target_pose, current_q_);
    if (!ik.converged) {
      RCLCPP_ERROR(get_logger(),
                   "[%s] DLS IK failed to converge (pos_err=%.4f m, rot_err=%.4f rad).",
                   label.c_str(), ik.position_error, ik.orientation_error);
      return false;
    }
    RCLCPP_INFO(get_logger(), "[%s] IK solved in %d iters -> executing %.1f s quintic motion.",
                label.c_str(), ik.iterations, duration_sec);
    return move_joints_to(ik.joint_angles, duration_sec);
  }

  bool set_gripper(const std::string& label, double finger_pos_m, double duration_sec = 0.8) {
    RCLCPP_INFO(get_logger(), "[%s] fingers -> %.3f m", label.c_str(), finger_pos_m);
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

  bool send_and_wait(const rclcpp_action::Client<FollowJointTrajectory>::SharedPtr& client,
                     const FollowJointTrajectory::Goal& goal) {
    auto goal_future = client->async_send_goal(goal);
    if (rclcpp::spin_until_future_complete(shared_from_this(), goal_future) !=
        rclcpp::FutureReturnCode::SUCCESS) {
      return false;
    }
    auto goal_handle = goal_future.get();
    if (!goal_handle) {
      return false;
    }
    auto result_future = client->async_get_result(goal_handle);
    if (rclcpp::spin_until_future_complete(shared_from_this(), result_future) !=
        rclcpp::FutureReturnCode::SUCCESS) {
      return false;
    }
    return result_future.get().code == rclcpp_action::ResultCode::SUCCEEDED;
  }

  apex::kinematics::KinematicChain arm_;
  apex::kinematics::DlsIkSolver ik_solver_;
  Eigen::VectorXd current_q_;
  bool has_joint_state_{false};
  bool collecting_detections_{false};
  std::vector<apex::math::Vec3D> detections_;

  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr detection_sub_;
  rclcpp_action::Client<FollowJointTrajectory>::SharedPtr arm_client_;
  rclcpp_action::Client<FollowJointTrajectory>::SharedPtr gripper_client_;
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<VisionGraspNode>();
  if (node->wait_for_ready()) {
    node->run_vision_pick();
  }
  rclcpp::shutdown();
  return 0;
}
