#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <functional>
#include <iomanip>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"

#include "shm_arm_target_writer.hpp"
#include <sys/shm.h>

// ─────────────────────────────────────────────────────────────────────────────
// TrajectoryReceiverNode
//   arm_index=0 → R arm  /  arm_index=1 → L arm
//   각 팔마다 별도 인스턴스로 실행 (dual_arm.launch.py 참조)
// ─────────────────────────────────────────────────────────────────────────────
class TrajectoryReceiverNode : public rclcpp::Node {
public:
  using FollowJT = control_msgs::action::FollowJointTrajectory;
  using GoalHandleFollowJT = rclcpp_action::ServerGoalHandle<FollowJT>;

  TrajectoryReceiverNode()
  : Node("trajectory_receiver_node") {

    // ── arm 식별 파라미터 (가장 먼저 선언) ──────────────────────────────
    arm_index_ = this->declare_parameter<int>("arm_index", 0);
    arm_index_ = std::clamp(arm_index_, 0, Arm_Num - 1);
    arm_label_ = (arm_index_ == 0) ? "R" : "L";

    // arm별 기본 action name / joint 이름 구성
    const std::string default_action =
      (arm_index_ == 0)
        ? "/fr3_r_arm_controller/follow_joint_trajectory"
        : "/fr3_l_arm_controller/follow_joint_trajectory";

    const std::string prefix = (arm_index_ == 0) ? "fr3_r_" : "fr3_l_";
    const std::vector<std::string> default_joint_names = {
      prefix + "joint1", prefix + "joint2", prefix + "joint3",
      prefix + "joint4", prefix + "joint5", prefix + "joint6",
      prefix + "joint7"};

    const std::string default_js_topic =
      (arm_index_ == 0) ? "/joint_states_r" : "/joint_states_l";

    // ── 파라미터 선언 ────────────────────────────────────────────────────
    action_name_    = this->declare_parameter<std::string>("action_name", default_action);
    expected_joints_= this->declare_parameter<int>("expected_joint_count", 7);
    expected_joint_names_ = this->declare_parameter<std::vector<std::string>>(
      "expected_joint_names", default_joint_names);
    write_shm_       = this->declare_parameter<bool>("write_shm", true);
    loop_hz_         = this->declare_parameter<double>("loop_hz", 1000.0);
    publish_joint_state_ = this->declare_parameter<bool>("publish_joint_state", true);
    joint_state_topic_ = this->declare_parameter<std::string>("joint_state_topic", default_js_topic);
    joint_state_hz_  = this->declare_parameter<double>("joint_state_hz", 1000.0);
    joint_state_names_ = this->declare_parameter<std::vector<std::string>>(
      "joint_state_names", default_joint_names);

    // Hand joint 이름: R hand → index=0, L hand → index=1
    const std::string hp = (arm_index_ == 0) ? "r_" : "l_";
    hand_joint_state_names_ = this->declare_parameter<std::vector<std::string>>(
      "hand_joint_state_names",
      std::vector<std::string>{
        hp + "index_joint_0",  hp + "index_joint_1",
        hp + "index_joint_2",  hp + "index_joint_3",
        hp + "thumb_joint_0",  hp + "thumb_joint_1",
        hp + "thumb_joint_2",  hp + "thumb_joint_3",
        hp + "middle_joint_0", hp + "middle_joint_1",
        hp + "middle_joint_2", hp + "middle_joint_3",
        hp + "ring_joint_0",   hp + "ring_joint_1",
        hp + "ring_joint_2",   hp + "ring_joint_3"});

    joint_state_frame_id_ = this->declare_parameter<std::string>("joint_state_frame_id", "");
    status_log_hz_ = this->declare_parameter<double>("status_log_hz", 10.0);

    // ── 검증 ─────────────────────────────────────────────────────────────
    if (joint_state_names_.size() != 7) {
      RCLCPP_WARN(get_logger(),
        "[%s] joint_state_names size is %zu (expected 7). Falling back to expected_joint_names.",
        arm_label_.c_str(), joint_state_names_.size());
      joint_state_names_ = expected_joint_names_;
    }
    if (hand_joint_state_names_.size() != static_cast<size_t>(Hand_DOF)) {
      RCLCPP_WARN(get_logger(),
        "[%s] hand_joint_state_names size is %zu (expected %d). Using default.",
        arm_label_.c_str(), hand_joint_state_names_.size(), Hand_DOF);
      hand_joint_state_names_ = {
        hp + "index_joint_0",  hp + "index_joint_1",
        hp + "index_joint_2",  hp + "index_joint_3",
        hp + "thumb_joint_0",  hp + "thumb_joint_1",
        hp + "thumb_joint_2",  hp + "thumb_joint_3",
        hp + "middle_joint_0", hp + "middle_joint_1",
        hp + "middle_joint_2", hp + "middle_joint_3",
        hp + "ring_joint_0",   hp + "ring_joint_1",
        hp + "ring_joint_2",   hp + "ring_joint_3"};
    }

    // ── SHM writer (arm_index 전달) ───────────────────────────────────────
    shm_writer_ = ShmArmTargetWriter(arm_index_);

    // ── Action server ─────────────────────────────────────────────────────
    server_ = rclcpp_action::create_server<FollowJT>(
      this, action_name_,
      std::bind(&TrajectoryReceiverNode::handle_goal,     this, std::placeholders::_1, std::placeholders::_2),
      std::bind(&TrajectoryReceiverNode::handle_cancel,   this, std::placeholders::_1),
      std::bind(&TrajectoryReceiverNode::handle_accepted, this, std::placeholders::_1));

    // ── JointState publisher ──────────────────────────────────────────────
    if (publish_joint_state_) {
      joint_state_pub_ = this->create_publisher<sensor_msgs::msg::JointState>(joint_state_topic_, 10);
      const double js_dt = 1.0 / std::max(1.0, joint_state_hz_);
      joint_state_timer_ = this->create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
          std::chrono::duration<double>(js_dt)),
        std::bind(&TrajectoryReceiverNode::publishJointStateFromShm, this));
    }
    if (status_log_hz_ > 0.0) {
      const double log_dt = 1.0 / std::max(1.0, status_log_hz_);
      status_log_timer_ = this->create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
          std::chrono::duration<double>(log_dt)),
        std::bind(&TrajectoryReceiverNode::logArmStatusFromShm, this));
    }

    RCLCPP_INFO(get_logger(),
      "[%s arm | index=%d] FollowJointTrajectory server: '%s' "
      "(expected_joints=%d, write_shm=%s, loop_hz=%.1f, "
      "publish_joint_state=%s, js_topic='%s', js_hz=%.1f, status_log_hz=%.1f)",
      arm_label_.c_str(), arm_index_,
      action_name_.c_str(), expected_joints_,
      write_shm_ ? "true" : "false", loop_hz_,
      publish_joint_state_ ? "true" : "false",
      joint_state_topic_.c_str(), joint_state_hz_, status_log_hz_);
  }

  ~TrajectoryReceiverNode() override {
    if (status_line_active_) {
      std::printf("\n");
      std::fflush(stdout);
    }
    detachStateShm();
  }

private:
  // ── Quintic spline 내부 구조 ─────────────────────────────────────────────
  struct QuinticCoeff {
    double a0{0.0}, a1{0.0}, a2{0.0}, a3{0.0}, a4{0.0}, a5{0.0};
  };
  struct Segment {
    double t0{0.0}, t1{0.0};
    std::array<QuinticCoeff, 7> coeff;
  };

  static std::array<double, 7> toArray7OrZero(const std::vector<double> &v) {
    std::array<double, 7> out{};
    for (size_t i = 0; i < out.size() && i < v.size(); ++i) out[i] = v[i];
    return out;
  }

  static QuinticCoeff makeQuintic(double q0, double v0, double acc0,
                                  double q1, double v1, double acc1, double T) {
    QuinticCoeff c;
    c.a0 = q0; c.a1 = v0; c.a2 = 0.5 * acc0;
    const double T2 = T*T, T3 = T2*T, T4 = T3*T, T5 = T4*T;
    c.a3 = (20.0*(q1-q0) - (8.0*v1+12.0*v0)*T - (3.0*acc0-acc1)*T2) / (2.0*T3);
    c.a4 = (30.0*(q0-q1) + (14.0*v1+16.0*v0)*T + (3.0*acc0-2.0*acc1)*T2) / (2.0*T4);
    c.a5 = (12.0*(q1-q0) - (6.0*v1+6.0*v0)*T - (acc0-acc1)*T2) / (2.0*T5);
    return c;
  }

  static void evalQuintic(const QuinticCoeff &c, double t, double &q, double &dq) {
    const double t2=t*t, t3=t2*t, t4=t3*t, t5=t4*t;
    q  = c.a0 + c.a1*t + c.a2*t2 + c.a3*t3 + c.a4*t4 + c.a5*t5;
    dq = c.a1 + 2.0*c.a2*t + 3.0*c.a3*t2 + 4.0*c.a4*t3 + 5.0*c.a5*t4;
  }

  static std::string formatArray(const std::array<double, 7> &arr) {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(4) << "[";
    for (size_t i = 0; i < arr.size(); ++i) {
      oss << arr[i];
      if (i + 1 < arr.size()) oss << ", ";
    }
    oss << "]";
    return oss.str();
  }

  template <size_t N>
  static std::string formatArrayPreview(const std::array<double, N> &arr, size_t count) {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(4) << "[";
    const size_t n = std::min(count, N);
    for (size_t i = 0; i < n; ++i) {
      oss << arr[i];
      if (i + 1 < n) oss << ", ";
    }
    if (n < N) oss << ", ...";
    oss << "]";
    return oss.str();
  }

  // ── Trajectory 검증 ──────────────────────────────────────────────────────
  bool validateTrajectory(const trajectory_msgs::msg::JointTrajectory &traj,
                          std::string &reason) const {
    if (traj.points.empty()) { reason = "trajectory points is empty"; return false; }
    if (static_cast<int>(traj.joint_names.size()) != expected_joints_ && expected_joints_ > 0) {
      reason = "joint count mismatch"; return false;
    }
    if (!expected_joint_names_.empty() && traj.joint_names != expected_joint_names_) {
      reason = "joint names/order mismatch"; return false;
    }
    double prev_t = -1.0;
    for (size_t i = 0; i < traj.points.size(); ++i) {
      const auto &p = traj.points[i];
      if (p.positions.size() != traj.joint_names.size()) { reason = "positions size mismatch"; return false; }
      if (!p.velocities.empty() && p.velocities.size() != traj.joint_names.size()) { reason = "velocities size mismatch"; return false; }
      if (!p.accelerations.empty() && p.accelerations.size() != traj.joint_names.size()) { reason = "accelerations size mismatch"; return false; }
      const double t = rclcpp::Duration(p.time_from_start).seconds();
      if (t < 0.0) { reason = "negative time_from_start"; return false; }
      if (i > 0 && t <= prev_t) { reason = "time_from_start must be strictly increasing"; return false; }
      prev_t = t;
    }
    return true;
  }

  // ── Quintic segment 구성 ─────────────────────────────────────────────────
  std::vector<Segment> buildSegments(const trajectory_msgs::msg::JointTrajectory &traj) const {
    std::vector<Segment> segments;
    if (traj.points.size() < 2) return segments;

    std::vector<std::array<double, 7>> vel(traj.points.size());
    std::vector<std::array<double, 7>> acc(traj.points.size());
    for (size_t i = 0; i < traj.points.size(); ++i)
      for (size_t j = 0; j < 7; ++j)
        acc[i][j] = traj.points[i].accelerations.empty() ? 0.0 : traj.points[i].accelerations[j];

    for (size_t i = 0; i < traj.points.size(); ++i) {
      const auto &pi = traj.points[i];
      if (!pi.velocities.empty()) {
        for (size_t j = 0; j < 7; ++j) vel[i][j] = pi.velocities[j];
        continue;
      }
      for (size_t j = 0; j < 7; ++j) {
        if (traj.points.size() == 1) {
          vel[i][j] = 0.0;
        } else if (i == 0) {
          const double t0 = rclcpp::Duration(traj.points[0].time_from_start).seconds();
          const double t1 = rclcpp::Duration(traj.points[1].time_from_start).seconds();
          vel[i][j] = (traj.points[1].positions[j] - traj.points[0].positions[j]) / (t1 - t0);
        } else if (i + 1 == traj.points.size()) {
          const double t0 = rclcpp::Duration(traj.points[i-1].time_from_start).seconds();
          const double t1 = rclcpp::Duration(traj.points[i].time_from_start).seconds();
          vel[i][j] = (traj.points[i].positions[j] - traj.points[i-1].positions[j]) / (t1 - t0);
        } else {
          const double tm = rclcpp::Duration(traj.points[i-1].time_from_start).seconds();
          const double tp = rclcpp::Duration(traj.points[i+1].time_from_start).seconds();
          vel[i][j] = (traj.points[i+1].positions[j] - traj.points[i-1].positions[j]) / (tp - tm);
        }
      }
    }

    segments.reserve(traj.points.size() - 1);
    for (size_t i = 0; i + 1 < traj.points.size(); ++i) {
      const auto &p0 = traj.points[i];
      const auto &p1 = traj.points[i + 1];
      const double t0 = rclcpp::Duration(p0.time_from_start).seconds();
      const double t1 = rclcpp::Duration(p1.time_from_start).seconds();
      const double T  = t1 - t0;
      Segment seg;
      seg.t0 = t0; seg.t1 = t1;
      for (size_t j = 0; j < 7; ++j) {
        seg.coeff[j] = makeQuintic(
          p0.positions[j], vel[i][j],   acc[i][j],
          p1.positions[j], vel[i+1][j], acc[i+1][j], T);
      }
      segments.push_back(seg);
    }
    return segments;
  }

  void logTrajectory(const trajectory_msgs::msg::JointTrajectory &traj) const {
    for (size_t i = 0; i < traj.points.size(); ++i) {
      const auto &pt = traj.points[i];
      RCLCPP_INFO(get_logger(), "[%s] point[%zu] t=%.6f q=%s dq=%s",
        arm_label_.c_str(), i,
        rclcpp::Duration(pt.time_from_start).seconds(),
        formatArray(toArray7OrZero(pt.positions)).c_str(),
        formatArray(toArray7OrZero(pt.velocities)).c_str());
    }
  }

  // ── SHM 쓰기 헬퍼 ────────────────────────────────────────────────────────
  bool writeTargetsToShm(const std::array<double, 7> &q, const std::array<double, 7> &dq) {
    if (!write_shm_) return true;
    if (!shm_writer_.writeTargets(q, dq)) return false;
    std::lock_guard<std::mutex> lock(last_cmd_mutex_);
    last_q_cmd_ = q;
    has_last_q_cmd_ = true;
    return true;
  }

  void writeHoldCommand() {
    std::array<double, 7> q_hold{};
    {
      std::lock_guard<std::mutex> lock(last_cmd_mutex_);
      if (has_last_q_cmd_) q_hold = last_q_cmd_;
    }
    const std::array<double, 7> dq_zero{};
    (void)writeTargetsToShm(q_hold, dq_zero);
  }

  // ── 상태 SHM attach/detach ────────────────────────────────────────────────
  bool attachStateShm() {
    if (state_shm_msgs_ != nullptr) return true;
    // shm_msg_key (0x7951) 사용
    state_shm_id_ = shmget(shm_msg_key, sizeof(SHMmsgs), IPC_CREAT | 0666);
    if (state_shm_id_ == -1) return false;
    state_shm_msgs_ = static_cast<SHMmsgs *>(shmat(state_shm_id_, nullptr, 0));
    if (state_shm_msgs_ == reinterpret_cast<SHMmsgs *>(-1)) {
      state_shm_msgs_ = nullptr;
      return false;
    }
    state_shm_msgs_->process_num++;
    return true;
  }

  void detachStateShm() {
    if (state_shm_msgs_ == nullptr) return;
    state_shm_msgs_->process_num--;
    shmdt(state_shm_msgs_);
    state_shm_msgs_ = nullptr;
  }

  // ── JointState 발행 (SHM → ROS) ──────────────────────────────────────────
  void publishJointStateFromShm() {
    if (!publish_joint_state_ || joint_state_pub_ == nullptr) return;
    if (state_shm_msgs_ == nullptr && !attachStateShm()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "[%s] JointState publish skipped: SHM attach failed (%s).",
        arm_label_.c_str(), std::strerror(errno));
      return;
    }

    sensor_msgs::msg::JointState msg;
    msg.header.stamp    = this->get_clock()->now();
    msg.header.frame_id = joint_state_frame_id_;
    msg.name = joint_state_names_;
    msg.name.insert(msg.name.end(),
                    hand_joint_state_names_.begin(),
                    hand_joint_state_names_.end());
    msg.position.resize(Arm_DOF + Hand_DOF);
    msg.velocity.resize(Arm_DOF + Hand_DOF);
    msg.effort.resize(Arm_DOF + Hand_DOF);

    for (size_t i = 0; i < static_cast<size_t>(Arm_DOF); ++i) {
      msg.position[i] = state_shm_msgs_->Arm_q_pos[arm_index_][i];
      msg.velocity[i] = state_shm_msgs_->Arm_q_vel[arm_index_][i];
      msg.effort[i]   = state_shm_msgs_->Arm_q_tq[arm_index_][i];
    }
    for (size_t i = 0; i < static_cast<size_t>(Hand_DOF); ++i) {
      const size_t idx  = Arm_DOF + i;
      const int    shm_i = kHandPublishOrder[i];
      msg.position[idx] = static_cast<double>(state_shm_msgs_->Hand_q_pos[arm_index_][shm_i]);
      msg.velocity[idx] = 0.0;
      msg.effort[idx]   = 0.0;
    }
    joint_state_pub_->publish(msg);
  }

  // ── 터미널 상태 로그 ──────────────────────────────────────────────────────
  void logArmStatusFromShm() {
    if (state_shm_msgs_ == nullptr && !attachStateShm()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "[%s] Arm status log skipped: SHM attach failed (%s).",
        arm_label_.c_str(), std::strerror(errno));
      return;
    }

    std::array<double, 7>       q_pos{};
    std::array<double, 7>       q_tar{};
    std::array<double, Hand_DOF> hand_q_pos{};
    std::array<double, Hand_DOF> hand_q_tar{};

    for (size_t i = 0; i < 7; ++i) {
      q_pos[i] = state_shm_msgs_->Arm_q_pos[arm_index_][i];
      q_tar[i] = state_shm_msgs_->Arm_q_tar[arm_index_][i];
    }
    for (size_t i = 0; i < static_cast<size_t>(Hand_DOF); ++i) {
      const int shm_i   = kHandPublishOrder[i];
      hand_q_pos[i] = static_cast<double>(state_shm_msgs_->Hand_q_pos[arm_index_][shm_i]);
      hand_q_tar[i] = static_cast<double>(state_shm_msgs_->Hand_q_tar[arm_index_][shm_i]);
    }

    const std::string line =
      std::string("[") + arm_label_ + "] "
      "Arm q_pos=" + formatArrayPreview(q_pos, 7) +
      " q_tar=" + formatArrayPreview(q_tar, 7) +
      " | Hand q_pos=" + formatArrayPreview(hand_q_pos, Hand_DOF) +
      " q_tar=" + formatArrayPreview(hand_q_tar, Hand_DOF);

    std::printf("\r\033[2K%s", line.c_str());
    std::fflush(stdout);
    last_status_line_len_ = line.size();
    status_line_active_   = true;
  }

  // ── Action 콜백 ──────────────────────────────────────────────────────────
  rclcpp_action::GoalResponse handle_goal(
    const rclcpp_action::GoalUUID &,
    std::shared_ptr<const FollowJT::Goal> goal)
  {
    const auto &traj = goal->trajectory;
    std::string reason;
    if (!validateTrajectory(traj, reason)) {
      RCLCPP_WARN(get_logger(), "[%s] Rejected goal: %s.", arm_label_.c_str(), reason.c_str());
      return rclcpp_action::GoalResponse::REJECT;
    }
    RCLCPP_INFO(get_logger(),
      "[%s] Accepted goal: joints=%zu, points=%zu, t=[%.3f..%.3f] sec",
      arm_label_.c_str(),
      traj.joint_names.size(), traj.points.size(),
      traj.points.empty() ? 0.0 : rclcpp::Duration(traj.points.front().time_from_start).seconds(),
      traj.points.empty() ? 0.0 : rclcpp::Duration(traj.points.back().time_from_start).seconds());
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse handle_cancel(const std::shared_ptr<GoalHandleFollowJT>) {
    RCLCPP_INFO(get_logger(), "[%s] Cancel request accepted.", arm_label_.c_str());
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void handle_accepted(const std::shared_ptr<GoalHandleFollowJT> goal_handle) {
    std::shared_ptr<GoalHandleFollowJT> prev;
    {
      std::lock_guard<std::mutex> lock(active_goal_mutex_);
      prev = active_goal_;
      active_goal_ = goal_handle;
    }
    if (prev && prev != goal_handle && prev->is_active()) {
      auto result = std::make_shared<FollowJT::Result>();
      result->error_code   = FollowJT::Result::GOAL_TOLERANCE_VIOLATED;
      result->error_string = "preempted by newer goal";
      prev->abort(result);
      RCLCPP_WARN(get_logger(), "[%s] Previous goal aborted by preemption.", arm_label_.c_str());
    }
    const uint64_t token = active_execution_token_.fetch_add(1) + 1;
    std::thread{std::bind(&TrajectoryReceiverNode::execute,
                          this, std::placeholders::_1, std::placeholders::_2),
                goal_handle, token}.detach();
  }

  void execute(const std::shared_ptr<GoalHandleFollowJT> goal_handle, uint64_t token) {
    const auto &traj = goal_handle->get_goal()->trajectory;

    if (write_shm_ && !shm_writer_.attach()) {
      auto result = std::make_shared<FollowJT::Result>();
      result->error_code   = FollowJT::Result::GOAL_TOLERANCE_VIOLATED;
      result->error_string = "execution failed: shared memory attach failed";
      goal_handle->abort(result);
      RCLCPP_ERROR(get_logger(), "[%s] Goal aborted: SHM attach failed.", arm_label_.c_str());
      std::lock_guard<std::mutex> lock(active_goal_mutex_);
      if (active_goal_ == goal_handle) active_goal_.reset();
      return;
    }

    logTrajectory(traj);
    auto segments = buildSegments(traj);

    // ── 단일 포인트 ───────────────────────────────────────────────────────
    if (segments.empty()) {
      const auto q  = toArray7OrZero(traj.points.front().positions);
      const auto dq = toArray7OrZero(traj.points.front().velocities);
      if (!writeTargetsToShm(q, dq)) {
        auto result = std::make_shared<FollowJT::Result>();
        result->error_code   = FollowJT::Result::GOAL_TOLERANCE_VIOLATED;
        result->error_string = "execution failed: SHM write failed";
        goal_handle->abort(result);
        RCLCPP_ERROR(get_logger(), "[%s] Goal aborted: SHM write failed (single point).",
                     arm_label_.c_str());
        std::lock_guard<std::mutex> lock(active_goal_mutex_);
        if (active_goal_ == goal_handle) active_goal_.reset();
        return;
      }
      auto result = std::make_shared<FollowJT::Result>();
      result->error_code   = FollowJT::Result::SUCCESSFUL;
      result->error_string = "single-point trajectory applied";
      goal_handle->succeed(result);
      RCLCPP_INFO(get_logger(), "[%s] Goal SUCCESSFUL (single point).", arm_label_.c_str());
      std::lock_guard<std::mutex> lock(active_goal_mutex_);
      if (active_goal_ == goal_handle) active_goal_.reset();
      return;
    }

    // ── 다중 포인트 quintic 보간 루프 ─────────────────────────────────────
    const double dt         = 1.0 / std::max(1.0, loop_hz_);
    auto   next_tick        = std::chrono::steady_clock::now();
    std::optional<std::chrono::steady_clock::time_point> start_time;
    const double total_time = segments.back().t1;
    size_t segment_idx      = 0;

    while (rclcpp::ok()) {
      if (token != active_execution_token_.load()) {
        auto result = std::make_shared<FollowJT::Result>();
        result->error_code   = FollowJT::Result::GOAL_TOLERANCE_VIOLATED;
        result->error_string = "preempted by newer goal";
        if (goal_handle->is_active()) goal_handle->abort(result);
        RCLCPP_WARN(get_logger(), "[%s] Goal preempted.", arm_label_.c_str());
        std::lock_guard<std::mutex> lock(active_goal_mutex_);
        if (active_goal_ == goal_handle) active_goal_.reset();
        return;
      }
      if (goal_handle->is_canceling()) {
        writeHoldCommand();
        auto result = std::make_shared<FollowJT::Result>();
        result->error_code   = FollowJT::Result::SUCCESSFUL;
        result->error_string = "trajectory canceled and hold command applied";
        goal_handle->canceled(result);
        RCLCPP_INFO(get_logger(), "[%s] Goal canceled.", arm_label_.c_str());
        std::lock_guard<std::mutex> lock(active_goal_mutex_);
        if (active_goal_ == goal_handle) active_goal_.reset();
        return;
      }

      const auto now = std::chrono::steady_clock::now();
      if (!start_time.has_value()) start_time = now;
      const double t = std::chrono::duration<double>(now - *start_time).count();
      if (t >= total_time) break;

      while (segment_idx + 1 < segments.size() && t > segments[segment_idx].t1)
        ++segment_idx;

      const auto  &seg    = segments[segment_idx];
      const double local_t = std::clamp(t - seg.t0, 0.0, seg.t1 - seg.t0);

      std::array<double, 7> q{}, dq{};
      for (size_t j = 0; j < 7; ++j) evalQuintic(seg.coeff[j], local_t, q[j], dq[j]);

      if (!writeTargetsToShm(q, dq)) {
        writeHoldCommand();
        auto result = std::make_shared<FollowJT::Result>();
        result->error_code   = FollowJT::Result::GOAL_TOLERANCE_VIOLATED;
        result->error_string = "execution failed: SHM write failed";
        goal_handle->abort(result);
        RCLCPP_ERROR(get_logger(), "[%s] Goal aborted: SHM write failed during execution.",
                     arm_label_.c_str());
        std::lock_guard<std::mutex> lock(active_goal_mutex_);
        if (active_goal_ == goal_handle) active_goal_.reset();
        return;
      }

      next_tick += std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(dt));
      std::this_thread::sleep_until(next_tick);
    }

    // ── 최종 포인트 정확히 적용 ──────────────────────────────────────────
    if (token != active_execution_token_.load()) {
      auto result = std::make_shared<FollowJT::Result>();
      result->error_code   = FollowJT::Result::GOAL_TOLERANCE_VIOLATED;
      result->error_string = "preempted before final point";
      if (goal_handle->is_active()) goal_handle->abort(result);
      RCLCPP_WARN(get_logger(), "[%s] Goal preempted before final point.", arm_label_.c_str());
      std::lock_guard<std::mutex> lock(active_goal_mutex_);
      if (active_goal_ == goal_handle) active_goal_.reset();
      return;
    }
    const auto q_end  = toArray7OrZero(traj.points.back().positions);
    const auto dq_end = toArray7OrZero(traj.points.back().velocities);
    if (!writeTargetsToShm(q_end, dq_end)) {
      writeHoldCommand();
      auto result = std::make_shared<FollowJT::Result>();
      result->error_code   = FollowJT::Result::GOAL_TOLERANCE_VIOLATED;
      result->error_string = "execution failed: SHM write failed on final point";
      goal_handle->abort(result);
      RCLCPP_ERROR(get_logger(), "[%s] Goal aborted: SHM write failed on final point.",
                   arm_label_.c_str());
      std::lock_guard<std::mutex> lock(active_goal_mutex_);
      if (active_goal_ == goal_handle) active_goal_.reset();
      return;
    }

    auto result = std::make_shared<FollowJT::Result>();
    result->error_code   = FollowJT::Result::SUCCESSFUL;
    result->error_string = "trajectory applied to shared memory";
    goal_handle->succeed(result);
    RCLCPP_INFO(get_logger(), "[%s] Goal SUCCESSFUL.", arm_label_.c_str());
    std::lock_guard<std::mutex> lock(active_goal_mutex_);
    if (active_goal_ == goal_handle) active_goal_.reset();
  }

  // ── 멤버 변수 ────────────────────────────────────────────────────────────
  int         arm_index_{0};
  std::string arm_label_{"R"};

  std::string              action_name_;
  int                      expected_joints_;
  std::vector<std::string> expected_joint_names_;
  bool                     write_shm_{true};
  double                   loop_hz_{1000.0};
  bool                     publish_joint_state_{true};
  std::string              joint_state_topic_;
  double                   joint_state_hz_{1000.0};
  std::vector<std::string> joint_state_names_;
  std::vector<std::string> hand_joint_state_names_;
  std::string              joint_state_frame_id_;
  double                   status_log_hz_{10.0};

  std::atomic<uint64_t>                        active_execution_token_{0};
  std::mutex                                   active_goal_mutex_;
  std::shared_ptr<GoalHandleFollowJT>          active_goal_;
  std::mutex                                   last_cmd_mutex_;
  std::array<double, 7>                        last_q_cmd_{};
  bool                                         has_last_q_cmd_{false};

  ShmArmTargetWriter shm_writer_;
  int      state_shm_id_{-1};
  SHMmsgs *state_shm_msgs_{nullptr};

  rclcpp_action::Server<FollowJT>::SharedPtr             server_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;
  rclcpp::TimerBase::SharedPtr                           joint_state_timer_;
  rclcpp::TimerBase::SharedPtr                           status_log_timer_;
  size_t last_status_line_len_{0};
  bool   status_line_active_{false};

  // Hand 채널 발행 순서 (하드웨어 고정)
  static constexpr std::array<int, Hand_DOF> kHandPublishOrder{
    4, 5, 6, 7,    // index
    0, 1, 2, 3,    // thumb
    8, 9, 10, 11,  // middle
    12, 13, 14, 15 // ring
  };
};

// ─────────────────────────────────────────────────────────────────────────────
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<TrajectoryReceiverNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
