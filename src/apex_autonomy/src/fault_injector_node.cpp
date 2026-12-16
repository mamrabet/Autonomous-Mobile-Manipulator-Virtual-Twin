/**
 * @file fault_injector_node.cpp
 * @brief Simulated battery telemetry and on-demand fault injection services for apex_moma.
 *
 * Publishes /robot/battery_state (sensor_msgs/msg/BatteryState) at 2 Hz and exposes:
 *   - /fault_injector/drain_battery (std_srvs/srv/Trigger): drops SOC to 15% (triggers auto-charge)
 *   - /fault_injector/recharge      (std_srvs/srv/Trigger): restores SOC to 100%
 *   - /fault_injector/simulate_drop (std_srvs/srv/Trigger): snaps gripper open (dropped-part fault)
 */

#include <chrono>
#include <cmath>
#include <memory>
#include <string>

#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"

namespace {

using FollowJointTrajectory = control_msgs::action::FollowJointTrajectory;

class FaultInjectorNode : public rclcpp::Node {
 public:
  FaultInjectorNode() : Node("fault_injector_node") {
    battery_soc_ = declare_parameter<double>("initial_battery_pct", 100.0);
    drain_rate_pct_per_sec_ = declare_parameter<double>("drain_rate_pct_per_sec", 0.05);

    battery_pub_ = create_publisher<sensor_msgs::msg::BatteryState>("/robot/battery_state", 10);
    gripper_client_ = rclcpp_action::create_client<FollowJointTrajectory>(
        this, "/gripper_controller/follow_joint_trajectory");

    drain_srv_ = create_service<std_srvs::srv::Trigger>(
        "/fault_injector/drain_battery",
        [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
               std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
          battery_soc_ = 15.0;
          publish_battery();
          RCLCPP_WARN(get_logger(), "FAULT INJECTED: Battery drained to 15.0%%!");
          res->success = true;
          res->message = "Battery SOC dropped to 15.0% (low-battery recovery triggered).";
        });

    recharge_srv_ = create_service<std_srvs::srv::Trigger>(
        "/fault_injector/recharge", [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                                           std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
          battery_soc_ = 100.0;
          publish_battery();
          RCLCPP_INFO(get_logger(), "Battery recharged to 100.0%%.");
          res->success = true;
          res->message = "Battery SOC restored to 100.0%.";
        });

    drop_srv_ = create_service<std_srvs::srv::Trigger>(
        "/fault_injector/simulate_drop",
        [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
               std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
          RCLCPP_WARN(get_logger(), "FAULT INJECTED: Simulating dropped workpiece (opening jaws)!");
          if (!gripper_client_->wait_for_action_server(std::chrono::seconds(2))) {
            res->success = false;
            res->message = "gripper_controller action server unavailable.";
            return;
          }
          FollowJointTrajectory::Goal goal;
          goal.trajectory.joint_names = {"left_finger_joint", "right_finger_joint"};
          trajectory_msgs::msg::JointTrajectoryPoint pt;
          pt.positions = {0.038, 0.038};
          pt.time_from_start.sec = 0;
          pt.time_from_start.nanosec = 300000000U;
          goal.trajectory.points.push_back(pt);
          (void)gripper_client_->async_send_goal(goal);
          res->success = true;
          res->message = "Gripper opened to simulate a dropped-part fault.";
        });

    timer_ = create_wall_timer(std::chrono::milliseconds(500), [this]() {
      battery_soc_ = std::max(0.0, battery_soc_ - 0.5 * drain_rate_pct_per_sec_);
      publish_battery();
    });

    RCLCPP_INFO(get_logger(),
                "FaultInjectorNode started (SOC=%.1f%%). Services: "
                "/fault_injector/{drain_battery,recharge,simulate_drop}",
                battery_soc_);
  }

 private:
  void publish_battery() {
    sensor_msgs::msg::BatteryState msg;
    msg.header.stamp = get_clock()->now();
    msg.voltage = static_cast<float>(21.0 + 0.042 * battery_soc_);
    msg.percentage = static_cast<float>(battery_soc_ / 100.0);
    msg.present = true;
    msg.power_supply_status = sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_DISCHARGING;
    battery_pub_->publish(msg);
  }

  double battery_soc_{100.0};
  double drain_rate_pct_per_sec_{0.05};

  rclcpp::Publisher<sensor_msgs::msg::BatteryState>::SharedPtr battery_pub_;
  rclcpp_action::Client<FollowJointTrajectory>::SharedPtr gripper_client_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr drain_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr recharge_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr drop_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<FaultInjectorNode>());
  rclcpp::shutdown();
  return 0;
}
