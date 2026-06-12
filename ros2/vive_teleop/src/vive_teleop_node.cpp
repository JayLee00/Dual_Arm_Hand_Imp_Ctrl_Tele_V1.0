#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <fstream>
#include <functional>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>

#include <Eigen/Dense>

#include "geometry_msgs/msg/twist_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "vive_teleop/msg/vive_tracker_delta.hpp"

#include "vive_teleop/delta_json_parser.hpp"
#include "vive_teleop/pose_utils.hpp"
#include "vive_teleop/shm_bridge.hpp"

#if defined(VIVE_TELEOP_HAS_FRANKA)
#include <franka/model.h>
#include <franka/robot_model.h>
#endif

namespace {

constexpr int kArmDof = 7;

struct DeltaSample {
  double dx{0.0};
  double dy{0.0};
  double dz{0.0};
  double drx{0.0};
  double dry{0.0};
  double drz{0.0};
  bool engage{false};
  bool valid{false};
};

std::string loadUrdfXml(const std::string& path) {
  std::ifstream file(path);
  if (!file.is_open()) {
    throw std::runtime_error("Failed to open URDF file: " + path);
  }
  std::ostringstream buffer;
  buffer << file.rdbuf();
  const std::string xml = buffer.str();
  if (xml.empty()) {
    throw std::runtime_error("URDF file is empty: " + path);
  }
  return xml;
}

std::array<double, kArmDof> clampJointDelta(const std::array<double, kArmDof>& q_current,
                                            const std::array<double, kArmDof>& q_target,
                                            double max_step) {
  std::array<double, kArmDof> q_out = q_target;
  for (int i = 0; i < kArmDof; ++i) {
    const double delta = q_target[i] - q_current[i];
    q_out[i] = q_current[i] + std::clamp(delta, -max_step, max_step);
  }
  return q_out;
}

double norm6(const std::array<double, 6>& v) {
  return std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2] +
                   v[3] * v[3] + v[4] * v[4] + v[5] * v[5]);
}

}  // namespace

class ViveTeleopNode : public rclcpp::Node {
 public:
  ViveTeleopNode() : Node("vive_teleop_node") {
    arm_index_ = this->declare_parameter<int>("arm_index", 0);
    arm_index_ = std::clamp(arm_index_, 0, Arm_Num - 1);
    arm_label_ = (arm_index_ == 0) ? "R" : "L";

    const std::string default_delta_topic =
      (arm_index_ == 0) ? "/teleop/delta/right" : "/teleop/delta/left";

    delta_topic_ = this->declare_parameter<std::string>("delta_topic", default_delta_topic);
    delta_input_type_ = this->declare_parameter<std::string>("delta_input_type", "json");
    use_twist_input_ = this->declare_parameter<bool>("use_twist_input", false);
    control_hz_ = this->declare_parameter<double>("control_hz", 500.0);
    teleop_scale_ = this->declare_parameter<double>("teleop_scale", 1.0);
    pos_scale_ = this->declare_parameter<double>("pos_scale", 1.0);
    rot_scale_ = this->declare_parameter<double>("rot_scale", 1.0);
    ik_gain_ = this->declare_parameter<double>("ik_gain", 0.35);
    ik_damping_ = this->declare_parameter<double>("ik_damping", 0.08);
    max_joint_step_rad_ = this->declare_parameter<double>("max_joint_step_rad", 0.02);
    hold_when_disengaged_ = this->declare_parameter<bool>("hold_when_disengaged", true);
    delta_mode_ = this->declare_parameter<std::string>("delta_mode", "cumulative");
    delta_deadband_ = this->declare_parameter<double>("delta_deadband", 1e-6);
    ik_solve_iters_ = this->declare_parameter<int>("ik_solve_iters", 24);
    ik_pose_tol_ = this->declare_parameter<double>("ik_pose_tol", 1e-4);
    urdf_path_ = this->declare_parameter<std::string>(
      "urdf_path",
      std::string(VIVE_TELEOP_PROJECT_ROOT) + "/libfranka/test/fr3.urdf");

    shm_ = std::make_unique<ShmBridge>(arm_index_);
    if (!shm_->attach()) {
      RCLCPP_ERROR(get_logger(), "[%s] SHM attach failed. Start C++ main first.", arm_label_.c_str());
    } else {
      RCLCPP_INFO(get_logger(), "[%s] SHM attached (key=0x7951).", arm_label_.c_str());
    }

#if defined(VIVE_TELEOP_HAS_FRANKA)
    try {
      const std::string urdf_xml = loadUrdfXml(urdf_path_);
      auto robot_model = std::make_unique<franka::RobotModel>(urdf_xml);
      franka_model_ = std::make_unique<franka::Model>(std::move(robot_model));
      f_t_ee_ = vive_teleop::identityTransform();
      ee_t_k_ = vive_teleop::identityTransform();
      RCLCPP_INFO(get_logger(), "[%s] Franka IK model loaded: %s", arm_label_.c_str(), urdf_path_.c_str());
    } catch (const std::exception& e) {
      RCLCPP_FATAL(get_logger(), "[%s] Failed to load URDF model: %s", arm_label_.c_str(), e.what());
      throw;
    }
#else
    RCLCPP_FATAL(get_logger(),
      "[%s] Built without libfranka IK. Build main project first, then rebuild vive_teleop.",
      arm_label_.c_str());
    throw std::runtime_error("vive_teleop built without libfranka");
#endif

    if (use_twist_input_ || delta_input_type_ == "twist") {
      twist_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
        delta_topic_, rclcpp::SensorDataQoS(),
        std::bind(&ViveTeleopNode::onTwist, this, std::placeholders::_1));
    } else if (delta_input_type_ == "msg") {
      delta_sub_ = create_subscription<vive_teleop::msg::ViveTrackerDelta>(
        delta_topic_, rclcpp::SensorDataQoS(),
        std::bind(&ViveTeleopNode::onDelta, this, std::placeholders::_1));
    } else {
      json_sub_ = create_subscription<std_msgs::msg::String>(
        delta_topic_, rclcpp::QoS(10),
        std::bind(&ViveTeleopNode::onDeltaJson, this, std::placeholders::_1));
    }

    desired_pose_ = vive_teleop::identityTransform();
    engaged_ = false;
    has_desired_pose_ = false;

    const auto period = std::chrono::duration<double>(1.0 / std::max(control_hz_, 1.0));
    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      std::bind(&ViveTeleopNode::onControlTick, this));

    RCLCPP_INFO(get_logger(),
      "[%s] Vive teleop ready. topic=%s input=%s delta_mode=%s control_hz=%.1f "
      "teleop_scale=%.3f delta_deadband=%.1e ik_solve_iters=%d",
      arm_label_.c_str(), delta_topic_.c_str(), delta_input_type_.c_str(), delta_mode_.c_str(),
      control_hz_, teleop_scale_, delta_deadband_, ik_solve_iters_);
  }

 private:
  bool deltaChanged(const DeltaSample& sample) const {
    const double raw[6] = {sample.dx, sample.dy, sample.dz,
                           sample.drx, sample.dry, sample.drz};
    return !has_last_delta_ ||
           !vive_teleop::deltaNear(raw, last_delta_raw_, delta_deadband_);
  }

#if defined(VIVE_TELEOP_HAS_FRANKA)
  std::array<double, kArmDof> solveIkToPose(
      const std::array<double, kArmDof>& q_seed,
      const std::array<double, 16>& desired_pose) const {
    std::array<double, kArmDof> q_solve = q_seed;
    for (int iter = 0; iter < ik_solve_iters_; ++iter) {
      const auto model_pose =
        franka_model_->pose(franka::Frame::kEndEffector, q_solve, f_t_ee_, ee_t_k_);
      const auto pose_err = vive_teleop::poseErrorBody(model_pose, desired_pose);
      if (norm6(pose_err) < ik_pose_tol_) {
        break;
      }

      const auto jacobian_array = franka_model_->bodyJacobian(
        franka::Frame::kEndEffector, q_solve, f_t_ee_, ee_t_k_);
      Eigen::Matrix<double, 6, 7> jacobian =
        Eigen::Map<const Eigen::Matrix<double, 6, 7>>(jacobian_array.data());
      Eigen::Matrix<double, 6, 1> error;
      for (int i = 0; i < 6; ++i) {
        error(i) = pose_err[static_cast<size_t>(i)];
      }

      const Eigen::Matrix<double, 6, 6> jj_t = jacobian * jacobian.transpose();
      const Eigen::Matrix<double, 6, 6> damped =
        jj_t + (ik_damping_ * ik_damping_) * Eigen::Matrix<double, 6, 6>::Identity();
      const Eigen::Matrix<double, 7, 1> dq_cmd =
        jacobian.transpose() * damped.ldlt().solve(error);

      for (int i = 0; i < kArmDof; ++i) {
        q_solve[static_cast<size_t>(i)] +=
          ik_gain_ * dq_cmd(static_cast<Eigen::Index>(i));
      }
    }
    return q_solve;
  }
#endif
  double effectivePosScale() const { return teleop_scale_ * pos_scale_; }
  double effectiveRotScale() const { return teleop_scale_ * rot_scale_; }

  void onDeltaJson(const std_msgs::msg::String::SharedPtr msg) {
    const auto parsed = vive_teleop::parseTeleopDeltaJson(msg->data);
    if (!parsed.parsed) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "[%s] Failed to parse teleop delta JSON.", arm_label_.c_str());
      return;
    }

    DeltaSample sample;
    const double pos_k = effectivePosScale();
    const double rot_k = effectiveRotScale();
    sample.dx = parsed.pos[0] * pos_k;
    sample.dy = parsed.pos[1] * pos_k;
    sample.dz = parsed.pos[2] * pos_k;
    sample.drx = parsed.rot[0] * rot_k;
    sample.dry = parsed.rot[1] * rot_k;
    sample.drz = parsed.rot[2] * rot_k;
    sample.engage = parsed.engaged;
    sample.valid = parsed.valid;
    applyDeltaSample(sample);
  }

  void onDelta(const vive_teleop::msg::ViveTrackerDelta::SharedPtr msg) {
    DeltaSample sample;
    const double pos_k = effectivePosScale();
    const double rot_k = effectiveRotScale();
    sample.dx = msg->dx * pos_k;
    sample.dy = msg->dy * pos_k;
    sample.dz = msg->dz * pos_k;
    sample.drx = msg->drx * rot_k;
    sample.dry = msg->dry * rot_k;
    sample.drz = msg->drz * rot_k;
    sample.engage = msg->engage;
    sample.valid = true;
    applyDeltaSample(sample);
  }

  void onTwist(const geometry_msgs::msg::TwistStamped::SharedPtr msg) {
    DeltaSample sample;
    const double pos_k = effectivePosScale();
    const double rot_k = effectiveRotScale();
    sample.dx = msg->twist.linear.x * pos_k;
    sample.dy = msg->twist.linear.y * pos_k;
    sample.dz = msg->twist.linear.z * pos_k;
    sample.drx = msg->twist.angular.x * rot_k;
    sample.dry = msg->twist.angular.y * rot_k;
    sample.drz = msg->twist.angular.z * rot_k;
    sample.engage = true;
    sample.valid = true;
    applyDeltaSample(sample);
  }

  void applyDeltaSample(const DeltaSample& sample) {
    std::lock_guard<std::mutex> lock(state_mutex_);

    if (sample.engage && !engaged_) {
      std::array<double, kArmDof> q{};
      std::array<double, kArmDof> dq{};
      std::array<double, 16> o_t_ee{};
      if (shm_->readArmState(q, dq, o_t_ee)) {
        engage_robot_pose_ = o_t_ee;
        desired_pose_ = o_t_ee;
        has_desired_pose_ = true;
        hold_q_tar_ = q;
        has_hold_q_tar_ = true;
        has_latched_q_tar_ = false;
        delta_command_dirty_ = true;
        has_last_delta_ = false;
        RCLCPP_INFO(get_logger(), "[%s] Teleop engaged. Pose synced from SHM.", arm_label_.c_str());
      }
    }

    tracker_valid_ = sample.valid;
    engaged_ = sample.engage;

    if (!engaged_) {
      has_desired_pose_ = false;
      return;
    }

    if (!sample.valid || !has_desired_pose_) {
      return;
    }

    const auto delta_tf = vive_teleop::deltaToTransform(
      sample.dx, sample.dy, sample.dz, sample.drx, sample.dry, sample.drz);

    // vive_teleop_delta publishes cumulative pos/rot since engage (not per-frame increment).
    // "cumulative": desired = engage_pose * T(delta)   — set each message
    // "incremental": desired = desired * T(delta)     — legacy / per-step deltas only
    std::array<double, 16> updated{};
    if (delta_mode_ == "incremental") {
      vive_teleop::multiplyTransform(desired_pose_, delta_tf, updated);
    } else {
      vive_teleop::multiplyTransform(engage_robot_pose_, delta_tf, updated);
    }
    desired_pose_ = updated;

    if (deltaChanged(sample)) {
      last_delta_raw_[0] = sample.dx;
      last_delta_raw_[1] = sample.dy;
      last_delta_raw_[2] = sample.dz;
      last_delta_raw_[3] = sample.drx;
      last_delta_raw_[4] = sample.dry;
      last_delta_raw_[5] = sample.drz;
      has_last_delta_ = true;
      delta_command_dirty_ = true;
    }
  }

  void onControlTick() {
    if (!shm_->isAttached() && !shm_->attach()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "[%s] SHM not available.", arm_label_.c_str());
      return;
    }

    std::array<double, kArmDof> q{};
    std::array<double, kArmDof> dq{};
    std::array<double, 16> o_t_ee{};
    if (!shm_->readArmState(q, dq, o_t_ee)) {
      return;
    }

    bool engaged = false;
    bool tracker_valid = false;
    bool has_desired = false;
    bool delta_dirty = false;
    bool has_latched = false;
    std::array<double, 16> desired_pose{};
    std::array<double, kArmDof> hold_q{};
    std::array<double, kArmDof> latched_q{};
    bool has_hold = false;

    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      engaged = engaged_;
      tracker_valid = tracker_valid_;
      has_desired = has_desired_pose_;
      delta_dirty = delta_command_dirty_;
      has_latched = has_latched_q_tar_;
      desired_pose = desired_pose_;
      hold_q = hold_q_tar_;
      latched_q = latched_q_tar_;
      has_hold = has_hold_q_tar_;
    }

    std::array<double, kArmDof> q_tar = q;
    std::array<double, kArmDof> dq_tar{};

    if (!tracker_valid) {
      if (hold_when_disengaged_ && has_hold) {
        q_tar = hold_q;
      }
      shm_->writeArmTargets(q_tar, dq_tar);
      return;
    }

    if (!engaged) {
      if (hold_when_disengaged_ && has_hold) {
        q_tar = hold_q;
      }
      shm_->writeArmTargets(q_tar, dq_tar);
      return;
    }

    if (!has_desired) {
      shm_->writeArmTargets(q_tar, dq_tar);
      return;
    }

#if defined(VIVE_TELEOP_HAS_FRANKA)
    // IK only when teleop delta changes. Otherwise hold latched q_tar (no 500Hz re-integration).
    const bool need_ik = delta_dirty || !has_latched;

    if (!need_ik) {
      q_tar = latched_q;
      dq_tar.fill(0.0);
    } else {
      const auto q_solved = solveIkToPose(q, desired_pose);
      q_tar = clampJointDelta(q, q_solved, max_joint_step_rad_);
      dq_tar.fill(0.0);

      std::lock_guard<std::mutex> lock(state_mutex_);
      latched_q_tar_ = q_tar;
      has_latched_q_tar_ = true;
      delta_command_dirty_ = false;
    }
#endif

    shm_->writeArmTargets(q_tar, dq_tar);

    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      hold_q_tar_ = q_tar;
      has_hold_q_tar_ = true;
    }
  }

  int arm_index_{0};
  std::string arm_label_{"?"};
  std::string delta_topic_;
  std::string delta_input_type_{"json"};
  std::string delta_mode_{"cumulative"};
  std::string urdf_path_;
  bool use_twist_input_{false};
  double control_hz_{500.0};
  double teleop_scale_{1.0};
  double pos_scale_{1.0};
  double rot_scale_{1.0};
  double ik_gain_{0.35};
  double ik_damping_{0.08};
  double max_joint_step_rad_{0.02};
  bool hold_when_disengaged_{true};
  double delta_deadband_{1e-6};
  int ik_solve_iters_{24};
  double ik_pose_tol_{1e-4};

  std::unique_ptr<ShmBridge> shm_;
  std::mutex state_mutex_;
  bool engaged_{false};
  bool tracker_valid_{false};
  bool has_desired_pose_{false};
  bool delta_command_dirty_{false};
  bool has_last_delta_{false};
  double last_delta_raw_[6]{};
  std::array<double, 16> desired_pose_{};
  std::array<double, 16> engage_robot_pose_{};
  std::array<double, kArmDof> hold_q_tar_{};
  std::array<double, kArmDof> latched_q_tar_{};
  bool has_hold_q_tar_{false};
  bool has_latched_q_tar_{false};

#if defined(VIVE_TELEOP_HAS_FRANKA)
  std::unique_ptr<franka::Model> franka_model_;
  std::array<double, 16> f_t_ee_{};
  std::array<double, 16> ee_t_k_{};
#endif

  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr json_sub_;
  rclcpp::Subscription<vive_teleop::msg::ViveTrackerDelta>::SharedPtr delta_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr twist_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ViveTeleopNode>());
  rclcpp::shutdown();
  return 0;
}
