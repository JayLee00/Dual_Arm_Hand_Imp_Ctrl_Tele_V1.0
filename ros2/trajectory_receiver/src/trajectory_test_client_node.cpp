#include <chrono>
#include <cmath>
#include <future>
#include <memory>
#include <string>
#include <vector>

#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"

class TrajectoryTestClientNode : public rclcpp::Node {
public:
  using FollowJT = control_msgs::action::FollowJointTrajectory;
  using GoalHandleFollowJT = rclcpp_action::ClientGoalHandle<FollowJT>;

  TrajectoryTestClientNode()
  : Node("trajectory_test_client_node") {
    action_name_ = this->declare_parameter<std::string>(
      "action_name", "/fr3_arm_controller/follow_joint_trajectory");
    joint_names_ = this->declare_parameter<std::vector<std::string>>(
      "joint_names",
      std::vector<std::string>{
        "fr3_joint1", "fr3_joint2", "fr3_joint3", "fr3_joint4",
        "fr3_joint5", "fr3_joint6", "fr3_joint7"});
    target_positions_ = this->declare_parameter<std::vector<double>>(
      "target_positions",
      std::vector<double>{0.1, -0.6, 0.0, -2.2, 0.0, 1.6, 0.8});
    target_duration_sec_ = this->declare_parameter<double>("target_duration_sec", 2.0);
    start_delay_sec_ = this->declare_parameter<double>("start_delay_sec", 0.5);
    server_wait_timeout_sec_ = this->declare_parameter<double>("server_wait_timeout_sec", 5.0);

    if (joint_names_.empty()) {
      RCLCPP_ERROR(get_logger(), "joint_names is empty.");
      rclcpp::shutdown();
      return;
    }
    if (joint_names_.size() != target_positions_.size()) {
      RCLCPP_ERROR(
        get_logger(),
        "joint_names size (%zu) != target_positions size (%zu).",
        joint_names_.size(), target_positions_.size());
      rclcpp::shutdown();
      return;
    }

    client_ = rclcpp_action::create_client<FollowJT>(this, action_name_);
    timer_ = this->create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(start_delay_sec_)),
      std::bind(&TrajectoryTestClientNode::send_goal_once, this));

    RCLCPP_INFO(
      get_logger(),
      "Trajectory test client ready. action='%s', joints=%zu",
      action_name_.c_str(),
      joint_names_.size());
  }

private:
  void send_goal_once() {
    timer_->cancel();

    if (!client_->wait_for_action_server(std::chrono::duration<double>(server_wait_timeout_sec_))) {
      RCLCPP_ERROR(
        get_logger(),
        "Action server '%s' not available within %.2f sec.",
        action_name_.c_str(),
        server_wait_timeout_sec_);
      rclcpp::shutdown();
      return;
    }

    FollowJT::Goal goal_msg;
    goal_msg.trajectory.joint_names = joint_names_;

    trajectory_msgs::msg::JointTrajectoryPoint p0;
    p0.positions.assign(joint_names_.size(), 0.0);
    p0.velocities.assign(joint_names_.size(), 0.0);
    p0.time_from_start = rclcpp::Duration::from_seconds(0.0);

    trajectory_msgs::msg::JointTrajectoryPoint p1;
    p1.positions = target_positions_;
    p1.velocities.assign(joint_names_.size(), 0.0);
    p1.time_from_start = rclcpp::Duration::from_seconds(target_duration_sec_);

    goal_msg.trajectory.points.push_back(p0);
    goal_msg.trajectory.points.push_back(p1);

    rclcpp_action::Client<FollowJT>::SendGoalOptions options;
    options.goal_response_callback =
      [this](std::shared_ptr<GoalHandleFollowJT> goal_handle) {
        if (!goal_handle) {
          RCLCPP_ERROR(this->get_logger(), "Goal was rejected by server.");
          rclcpp::shutdown();
          return;
        }
        RCLCPP_INFO(this->get_logger(), "Goal accepted by server.");
      };

    options.result_callback =
      [this](const GoalHandleFollowJT::WrappedResult & result) {
        RCLCPP_INFO(
          this->get_logger(),
          "Result received. code=%d, error_code=%d, error_string='%s'",
          static_cast<int>(result.code),
          result.result ? result.result->error_code : -999,
          result.result ? result.result->error_string.c_str() : "");
        rclcpp::shutdown();
      };

    client_->async_send_goal(goal_msg, options);
    RCLCPP_INFO(
      get_logger(),
      "Sent test goal with 2 points (duration=%.2f sec).",
      target_duration_sec_);
  }

  std::string action_name_;
  std::vector<std::string> joint_names_;
  std::vector<double> target_positions_;
  double target_duration_sec_{2.0};
  double start_delay_sec_{0.5};
  double server_wait_timeout_sec_{5.0};
  rclcpp_action::Client<FollowJT>::SharedPtr client_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<TrajectoryTestClientNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
