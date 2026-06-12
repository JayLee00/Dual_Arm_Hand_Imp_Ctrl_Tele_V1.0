#include <array>
#include <chrono>
#include <fstream>
#include <iomanip>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <type_traits>
#include <vector>

#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

class TrajectoryRawLoggerNode : public rclcpp::Node {
public:
  using FollowJT = control_msgs::action::FollowJointTrajectory;
  using GoalHandleFollowJT = rclcpp_action::ServerGoalHandle<FollowJT>;

  TrajectoryRawLoggerNode()
  : Node("trajectory_raw_logger_node") {
    action_name_ = this->declare_parameter<std::string>(
      "action_name", "/fr3_arm_controller/follow_joint_trajectory");
    log_path_ = this->declare_parameter<std::string>(
      "log_path", "/tmp/trajectory_raw_goal.log");
    append_log_ = this->declare_parameter<bool>("append", true);

    server_ = rclcpp_action::create_server<FollowJT>(
      this,
      action_name_,
      std::bind(&TrajectoryRawLoggerNode::handle_goal, this, std::placeholders::_1, std::placeholders::_2),
      std::bind(&TrajectoryRawLoggerNode::handle_cancel, this, std::placeholders::_1),
      std::bind(&TrajectoryRawLoggerNode::handle_accepted, this, std::placeholders::_1));

    RCLCPP_INFO(
      get_logger(),
      "Listening action '%s' and writing raw goal logs to '%s' (append=%s)",
      action_name_.c_str(),
      log_path_.c_str(),
      append_log_ ? "true" : "false");
  }

private:
  template<typename T>
  static std::string joinVector(const std::vector<T> &values, int precision = 8) {
    std::ostringstream oss;
    oss << "[";
    for (size_t i = 0; i < values.size(); ++i) {
      if constexpr (std::is_floating_point_v<T>) {
        oss << std::fixed << std::setprecision(precision) << values[i];
      } else {
        oss << values[i];
      }
      if (i + 1 < values.size()) {
        oss << ", ";
      }
    }
    oss << "]";
    return oss.str();
  }

  static std::string toHexUuid(const std::array<uint8_t, 16> &uuid) {
    std::ostringstream oss;
    oss << std::hex << std::setfill('0');
    for (size_t i = 0; i < uuid.size(); ++i) {
      oss << std::setw(2) << static_cast<int>(uuid[i]);
      if (i == 3 || i == 5 || i == 7 || i == 9) {
        oss << "-";
      }
    }
    return oss.str();
  }

  static std::string formatStamp(const builtin_interfaces::msg::Time &t) {
    std::ostringstream oss;
    oss << t.sec << "." << std::setw(9) << std::setfill('0') << t.nanosec;
    return oss.str();
  }

  static std::string formatDuration(const builtin_interfaces::msg::Duration &d) {
    std::ostringstream oss;
    oss << d.sec << "." << std::setw(9) << std::setfill('0') << d.nanosec;
    return oss.str();
  }

  void appendGoalLog(
    const std::array<uint8_t, 16> &goal_id,
    const std::shared_ptr<const FollowJT::Goal> &goal)
  {
    const std::ios_base::openmode mode =
      std::ios::out | (append_log_ ? std::ios::app : std::ios::trunc);
    std::ofstream ofs(log_path_, mode);
    if (!ofs) {
      RCLCPP_ERROR(get_logger(), "Failed to open log file: %s", log_path_.c_str());
      return;
    }

    const auto now = this->get_clock()->now();
    const auto &traj = goal->trajectory;
    ofs << "============================================================\n";
    ofs << "received_at_ros_time: " << std::fixed << std::setprecision(9) << now.seconds() << "\n";
    ofs << "goal_id: " << toHexUuid(goal_id) << "\n";
    ofs << "trajectory.header.stamp: " << formatStamp(traj.header.stamp) << "\n";
    ofs << "trajectory.header.frame_id: " << traj.header.frame_id << "\n";
    ofs << "trajectory.joint_names: " << joinVector(traj.joint_names, 0) << "\n";
    ofs << "trajectory.points.size: " << traj.points.size() << "\n";

    for (size_t i = 0; i < traj.points.size(); ++i) {
      const auto &pt = traj.points[i];
      ofs << "point[" << i << "].positions: " << joinVector(pt.positions) << "\n";
      ofs << "point[" << i << "].velocities: " << joinVector(pt.velocities) << "\n";
      ofs << "point[" << i << "].accelerations: " << joinVector(pt.accelerations) << "\n";
      ofs << "point[" << i << "].effort: " << joinVector(pt.effort) << "\n";
      ofs << "point[" << i << "].time_from_start: " << formatDuration(pt.time_from_start) << "\n";
    }

    ofs << "path_tolerance.size: " << goal->path_tolerance.size() << "\n";
    for (size_t i = 0; i < goal->path_tolerance.size(); ++i) {
      const auto &tol = goal->path_tolerance[i];
      ofs << "path_tolerance[" << i << "]: name=" << tol.name
          << ", position=" << tol.position
          << ", velocity=" << tol.velocity
          << ", acceleration=" << tol.acceleration << "\n";
    }

    ofs << "goal_tolerance.size: " << goal->goal_tolerance.size() << "\n";
    for (size_t i = 0; i < goal->goal_tolerance.size(); ++i) {
      const auto &tol = goal->goal_tolerance[i];
      ofs << "goal_tolerance[" << i << "]: name=" << tol.name
          << ", position=" << tol.position
          << ", velocity=" << tol.velocity
          << ", acceleration=" << tol.acceleration << "\n";
    }

    ofs << "goal_time_tolerance: " << formatDuration(goal->goal_time_tolerance) << "\n";
    ofs.flush();
  }

  rclcpp_action::GoalResponse handle_goal(
    const rclcpp_action::GoalUUID &uuid,
    std::shared_ptr<const FollowJT::Goal> goal)
  {
    (void)goal;
    RCLCPP_INFO(
      get_logger(),
      "Goal received (uuid=%s, points=%zu).",
      toHexUuid(uuid).c_str(),
      goal->trajectory.points.size());

    std::lock_guard<std::mutex> lock(file_mutex_);
    appendGoalLog(uuid, goal);
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse handle_cancel(const std::shared_ptr<GoalHandleFollowJT> goal_handle) {
    (void)goal_handle;
    RCLCPP_INFO(get_logger(), "Cancel request accepted.");
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void handle_accepted(const std::shared_ptr<GoalHandleFollowJT> goal_handle) {
    std::thread{std::bind(&TrajectoryRawLoggerNode::execute, this, std::placeholders::_1), goal_handle}.detach();
  }

  void execute(const std::shared_ptr<GoalHandleFollowJT> goal_handle) {
    auto result = std::make_shared<FollowJT::Result>();
    result->error_code = control_msgs::action::FollowJointTrajectory::Result::SUCCESSFUL;
    result->error_string = "raw goal logged";
    goal_handle->succeed(result);
  }

  std::string action_name_;
  std::string log_path_;
  bool append_log_{true};
  std::mutex file_mutex_;

  rclcpp_action::Server<FollowJT>::SharedPtr server_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<TrajectoryRawLoggerNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
