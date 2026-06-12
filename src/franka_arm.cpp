#include "franka_arm.h"

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <mutex>
#include <sstream>
#include <thread>

#include <franka/exception.h>
#include <franka/model.h>
#include <franka/rate_limiting.h>
#include <franka/robot.h>

#include "examples_common.h"
#include "shm.h"
#include "Ethercat_setting.h"

// ── 팔별 제어 준비 완료 플래그 (franka_arm.h에 extern 선언) ─────────────────
std::atomic<bool> g_arm_control_ready[2]{false, false};

namespace {

constexpr int kArmIndexR = 0;
constexpr int kArmIndexL = 1;
constexpr int kDefaultPrintIntervalUs = 100000;
constexpr double kDefaultSpeedFactor = 0.1;

// ── 뮤텍스 분리: 초기화용 / 팔별 RT 경쟁 방지 ─────────────────────────────
std::mutex g_shm_init_mutex;           // init only (non-RT path)
std::mutex g_shm_arm_mutex[2];         // [0]=R arm, [1]=L arm (RT path)
SHMmsgs* g_shm_msgs = nullptr;
int g_shm_id = -1;

// RT 콜백 실행 카운터 (진단용)
std::atomic<uint64_t> g_rt_callback_count[2]{};

// Collision/contact event reporting (RT-safe: control loop only updates atomics).
std::atomic<uint32_t> g_collision_event_mask[Arm_Num];
std::atomic<uint64_t> g_collision_event_seq[Arm_Num];

struct ArmJointTarget {
  std::array<double, 7> q{};
  std::array<double, 7> dq{};
};

void ensureShmAttached() {
  std::lock_guard<std::mutex> lock(g_shm_init_mutex);  // 초기화 전용
  if (g_shm_msgs == nullptr) {
    init_shm(shm_msg_key, g_shm_id, &g_shm_msgs);
  }
}

void updateArmStateToShm(int arm_index, const franka::RobotState& state) {
  std::lock_guard<std::mutex> lock(g_shm_arm_mutex[arm_index]);  // per-arm
  if (g_shm_msgs == nullptr) {
    return;
  }
  for (int i = 0; i < Arm_DOF; ++i) {
    g_shm_msgs->Arm_q_pos[arm_index][i] = state.q[i];
    g_shm_msgs->Arm_q_vel[arm_index][i] = state.dq[i];
    g_shm_msgs->Arm_q_tq[arm_index][i] = state.tau_J[i];
  }
  std::memcpy(g_shm_msgs->Arm_c_pos[arm_index], state.O_T_EE.data(), 16 * sizeof(double));
}

void updateArmStateToShmRt(int arm_index, const franka::RobotState& state) {
  // per-arm 뮤텍스: R/L RT 스레드가 서로 독립적으로 SHM 업데이트
  if (!g_shm_arm_mutex[arm_index].try_lock()) {
    return;
  }
  if (g_shm_msgs != nullptr) {
    for (int i = 0; i < Arm_DOF; ++i) {
      g_shm_msgs->Arm_q_pos[arm_index][i] = state.q[i];
      g_shm_msgs->Arm_q_vel[arm_index][i] = state.dq[i];
      g_shm_msgs->Arm_q_tq[arm_index][i] = state.tau_J[i];
    }
    std::memcpy(g_shm_msgs->Arm_c_pos[arm_index], state.O_T_EE.data(), 16 * sizeof(double));
  }
  g_shm_arm_mutex[arm_index].unlock();
}

ArmJointTarget readArmTargetFromShmRt(int arm_index,
                                      const std::array<double, 7>& fallback_q,
                                      const std::array<double, 7>& fallback_dq) {
  ArmJointTarget target{fallback_q, fallback_dq};
  if (!g_shm_arm_mutex[arm_index].try_lock()) {
    return target;
  }
  if (g_shm_msgs != nullptr) {
    for (int i = 0; i < Arm_DOF; ++i) {
      target.q[i] = g_shm_msgs->Arm_q_tar[arm_index][i];
      target.dq[i] = g_shm_msgs->Arm_dq_tar[arm_index][i];
    }
  }
  g_shm_arm_mutex[arm_index].unlock();
  return target;
}

uint32_t collisionMaskFromState(const franka::RobotState& state) {
  // Bit layout:
  // - 0..6   : joint_contact[0..6]
  // - 7..13  : joint_collision[0..6]
  // - 14..19 : cartesian_contact[0..5]
  // - 20..25 : cartesian_collision[0..5]
  uint32_t mask = 0u;
  for (size_t i = 0; i < 7; ++i) {
    if (state.joint_contact[i]) {
      mask |= (1u << static_cast<uint32_t>(i));
    }
    if (state.joint_collision[i]) {
      mask |= (1u << static_cast<uint32_t>(7u + i));
    }
  }
  for (size_t i = 0; i < 6; ++i) {
    if (state.cartesian_contact[i]) {
      mask |= (1u << static_cast<uint32_t>(14u + i));
    }
    if (state.cartesian_collision[i]) {
      mask |= (1u << static_cast<uint32_t>(20u + i));
    }
  }
  return mask;
}

void reportCollisionEventsRt(int arm_index, const franka::RobotState& state) {
  const uint32_t current = collisionMaskFromState(state);
  // Detect any change in RT thread, then publish the latest mask + sequence.
  static thread_local uint32_t last = 0u;
  if (current == last) {
    return;
  }
  last = current;
  g_collision_event_mask[arm_index].store(current, std::memory_order_relaxed);
  g_collision_event_seq[arm_index].fetch_add(1u, std::memory_order_relaxed);
}

void printCollisionMask(std::ostream& os, uint32_t mask) {
  const char* kCartesianAxis[6] = {"Fx", "Fy", "Fz", "Tx", "Ty", "Tz"};
  bool first = true;
  auto emit = [&](const std::string& s) {
    if (!first) {
      os << ", ";
    }
    first = false;
    os << s;
  };

  for (size_t i = 0; i < 7; ++i) {
    if (mask & (1u << static_cast<uint32_t>(i))) {
      emit(std::string("joint_contact[") + std::to_string(i) + "]");
    }
  }
  for (size_t i = 0; i < 7; ++i) {
    if (mask & (1u << static_cast<uint32_t>(7u + i))) {
      emit(std::string("joint_collision[") + std::to_string(i) + "]");
    }
  }
  for (size_t i = 0; i < 6; ++i) {
    if (mask & (1u << static_cast<uint32_t>(14u + i))) {
      emit(std::string("cart_contact[") + kCartesianAxis[i] + "]");
    }
  }
  for (size_t i = 0; i < 6; ++i) {
    if (mask & (1u << static_cast<uint32_t>(20u + i))) {
      emit(std::string("cart_collision[") + kCartesianAxis[i] + "]");
    }
  }

  if (first) {
    os << "(none)";
  }
}

}  // namespace

void* franka_control_thread_common(const FrankaArmConfig& cfg_ref) {
  const int arm_index = cfg_ref.arm_index;
  const char* arm_label = (cfg_ref.arm_label == nullptr) ? "?" : cfg_ref.arm_label;

  // ── 파일 로그 (shm_print 커서 이동에 의해 가려지는 에러 메시지를 보존) ──
  char log_path[64];
  std::snprintf(log_path, sizeof(log_path), "/tmp/franka_%s.log", arm_label);
  FILE* log_fp = std::fopen(log_path, "w");
  // cerr + 파일 동시 출력 헬퍼
  auto LOG = [&](const std::string& s) {
    std::cerr << s;
    if (log_fp) { std::fputs(s.c_str(), log_fp); std::fflush(log_fp); }
  };

  try {
    ensureShmAttached();

    // ── 최신 FR3 파라미터 (양팔 통일) ────────────────────────────────────
    const double cs = cfg_ref.collision_threshold_scale > 0.0
                          ? cfg_ref.collision_threshold_scale : 1.0;
    std::cerr << "[Franka arm " << arm_label << "] Connecting: " << cfg_ref.robot_ip
              << "  firmware=latest FR3" << std::endl;

    std::cerr << "[Franka arm " << arm_label << "] [1/6] Connecting..." << std::endl;
    franka::Robot robot(cfg_ref.robot_ip);
    std::cerr << "[Franka arm " << arm_label << "] [2/6] Connected. server_version="
              << robot.serverVersion() << std::endl;

    {
      franka::RobotState s = robot.readOnce();
      std::cerr << "[Franka arm " << arm_label << "] robot_mode="
                << static_cast<int>(s.robot_mode) << std::endl;
    }

    std::cerr << "[Franka arm " << arm_label << "] [3/6] setDefaultBehavior..." << std::endl;
    setDefaultBehavior(robot);
    std::cerr << "[Franka arm " << arm_label << "] [4/6] automaticErrorRecovery..." << std::endl;
    robot.automaticErrorRecovery();

    // ── 충돌 감지 임계값 (최신 FR3 표준값 × collision_threshold_scale) ──
    const double jc = 30.0 * cs;   // joint contact
    const double jl = 30.0 * cs;   // joint collision
    const double cc = 40.0 * cs;   // cartesian contact
    const double cl = 40.0 * cs;   // cartesian collision
    robot.setCollisionBehavior(
        {{jc,   jc,   jc-2, jc-2, jc-6, jc-10, jc-12}},
        {{jl,   jl,   jl-2, jl-2, jl-6, jl-10, jl-12}},
        {{jc-5, jc-5, jc-8, jc-8, jc-10,jc-14, jc-16}},
        {{jl-5, jl-5, jl-8, jl-8, jl-10,jl-14, jl-16}},
        {{cc,   cc,   cc,   cl,   cl,   cl}},
        {{cc,   cc,   cc,   cl,   cl,   cl}},
        {{cc-10,cc-10,cc-10,cl-10,cl-10,cl-10}},
        {{cc-10,cc-10,cc-10,cl-10,cl-10,cl-10}});

    std::cerr << "[Franka arm " << arm_label << "] [5/6] loadModel..." << std::endl;
    franka::Model model = robot.loadModel();
    franka::RobotState robot_state = robot.readOnce();
    std::cerr << "[Franka arm " << arm_label << "] [6/6] Entering torque control. "
              << "q=[";
    for (int i = 0; i < 7; ++i)
      std::cerr << robot_state.q[i] << (i<6?",":"");
    std::cerr << "]" << std::endl;
    updateArmStateToShm(arm_index, robot_state);

    // ── 임피던스 게인 (cfg에 지정된 값 우선, 없으면 최신 FR3 기본값) ────
    // 기본값: k={600,600,600,600,250,150,50}  d={50,50,50,50,30,25,15}
    const auto& cfg_k = cfg_ref.k_gains;
    const auto& cfg_d = cfg_ref.d_gains;
    const bool use_default_gains = (cfg_k[0] == 0.0 && cfg_k[1] == 0.0);
    const std::array<double, 7> k_gains =
        use_default_gains
            ? std::array<double, 7>{{600.0, 600.0, 600.0, 600.0, 250.0, 150.0, 50.0}}
            : cfg_k;
    const std::array<double, 7> d_gains =
        use_default_gains
            ? std::array<double, 7>{{50.0, 50.0, 50.0, 50.0, 30.0, 25.0, 15.0}}
            : cfg_d;
    std::cerr << "[Franka arm " << arm_label << "] k[0]=" << k_gains[0]
              << " d[0]=" << d_gains[0] << std::endl;

    {
      std::lock_guard<std::mutex> lock(g_shm_arm_mutex[arm_index]);  // per-arm
      if (g_shm_msgs != nullptr) {
        sync_arm_targets_from_state(g_shm_msgs, arm_index, robot_state.q.data());
        g_shm_msgs->Arm_Speed_Factor[arm_index] = cfg_ref.speed_factor;
        std::cerr << "[Franka arm " << arm_label << "] Arm_q_tar synced to current q." << std::endl;
      }
    }
    auto impedance_control_callback =
        [&model, k_gains, d_gains, arm_index](const franka::RobotState& state, franka::Duration /*period*/)
        -> franka::Torques {
      // RT 콜백 실행 카운터 (진단: collision_event_thread에서 주기적으로 출력)
      g_rt_callback_count[arm_index].fetch_add(1u, std::memory_order_relaxed);

      // Read joint/velocity targets continuously from shared memory.
      const ArmJointTarget target = readArmTargetFromShmRt(arm_index, state.q_d, state.dq_d);

      std::array<double, 7> coriolis = model.coriolis(state);
      std::array<double, 7> tau_d_calculated{};
      for (size_t i = 0; i < 7; ++i) {
        tau_d_calculated[i] =
            k_gains[i] * (target.q[i] - state.q[i]) +
            d_gains[i] * (target.dq[i] - state.dq[i]) + coriolis[i];
      }

      std::array<double, 7> tau_d_rate_limited =
          franka::limitRate(franka::kMaxTorqueRate, tau_d_calculated, state.tau_J_d);

      // Collision/contact event detection (no I/O in RT loop).
      reportCollisionEventsRt(arm_index, state);

      updateArmStateToShmRt(arm_index, state);

      // Ctrl+C → signal_callback_handler sets g_request_shutdown = 1.
      // The only safe way to stop robot.control() from inside the RT callback
      // is to return MotionFinished — never throw or call exit() here.
      if (g_request_shutdown) {
        return franka::MotionFinished(franka::Torques(tau_d_rate_limited));
      }
      return tau_d_rate_limited;
    };

    // Non-RT thread: 충돌/접촉 이벤트 감지 (파일 로그만, stderr 출력 없음)
    std::atomic<bool> stop_event_thread{false};
    std::thread collision_event_thread([&]() {
      uint64_t last_seq = g_collision_event_seq[arm_index].load(std::memory_order_relaxed);
      uint32_t last_mask = g_collision_event_mask[arm_index].load(std::memory_order_relaxed);
      while (!stop_event_thread.load(std::memory_order_relaxed)) {
        const uint64_t seq = g_collision_event_seq[arm_index].load(std::memory_order_relaxed);
        if (seq != last_seq) {
          const uint32_t mask = g_collision_event_mask[arm_index].load(std::memory_order_relaxed);
          const uint32_t rose = (mask & ~last_mask);
          const uint32_t fell = (last_mask & ~mask);

          // 충돌 이벤트는 파일 로그에만 기록 (stderr 출력 시 shm_print 커서 위치 깨짐)
          if (rose && log_fp) {
            std::ostringstream oss;
            oss << "[Franka arm " << arm_label << "] CONTACT/COLLISION START: ";
            printCollisionMask(oss, rose);
            oss << "\n";
            std::fputs(oss.str().c_str(), log_fp);
            std::fflush(log_fp);
          }
          if (fell && log_fp) {
            std::ostringstream oss;
            oss << "[Franka arm " << arm_label << "] CONTACT/COLLISION END: ";
            printCollisionMask(oss, fell);
            oss << "\n";
            std::fputs(oss.str().c_str(), log_fp);
            std::fflush(log_fp);
          }

          last_seq = seq;
          last_mask = mask;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
      }
    });

    struct CollisionEventThreadJoiner {
      std::atomic<bool>* stop{};
      std::thread* th{};
      ~CollisionEventThreadJoiner() {
        if (stop != nullptr) {
          stop->store(true, std::memory_order_relaxed);
        }
        if (th != nullptr && th->joinable()) {
          th->join();
        }
      }
    } joiner{&stop_event_thread, &collision_event_thread};

    // ── 초기화 완료 신호: main()의 shm_print 시작 대기를 해제 ──────────────
    g_arm_control_ready[arm_index].store(true, std::memory_order_release);

    // Control loop with automatic recovery on ControlException (e.g. collision stop).
    // See libfranka docs: automaticErrorRecovery() clears the error so control can be restarted.
    // 모든 "start/returned/error" 메시지는 파일 로그에만 기록 (stderr → 화면 출력 없음)
    auto log_only = [&](const std::string& s) {
      if (log_fp) { std::fputs(s.c_str(), log_fp); std::fflush(log_fp); }
    };
    int recovery_count = 0;
    for (;;) {
      {
        char buf[128];
        std::snprintf(buf, sizeof(buf),
                      "[Franka arm %s] robot.control() start (attempt=%d, shutdown=%d)\n",
                      arm_label, recovery_count, static_cast<int>(g_request_shutdown));
        log_only(buf);
      }
      try {
        robot.control(impedance_control_callback);
        // MotionFinished 반환 또는 shutdown으로 정상 종료
        {
          char buf[128];
          std::snprintf(buf, sizeof(buf),
                        "[Franka arm %s] robot.control() returned normally (cb_total=%llu)\n",
                        arm_label,
                        static_cast<unsigned long long>(
                            g_rt_callback_count[arm_index].load(std::memory_order_relaxed)));
          log_only(buf);
        }
        break;
      } catch (const franka::ControlException& e) {
        // Don't attempt recovery if the user requested shutdown.
        if (g_request_shutdown) {
          break;
        }
        ++recovery_count;
        {
          char buf[512];
          std::snprintf(buf, sizeof(buf),
                        "[Franka arm %s] Control error #%d: %s\n",
                        arm_label, recovery_count, e.what());
          // 충돌 에러는 파일과 stderr 모두 (한 번만 발생하므로 화면 영향 최소)
          LOG(buf);
        }
        LOG(std::string("[Franka arm ") + arm_label + "] Running automatic error recovery...\n");
        robot.automaticErrorRecovery();
        franka::RobotState state = robot.readOnce();
        updateArmStateToShm(arm_index, state);
        {
          std::lock_guard<std::mutex> lock(g_shm_arm_mutex[arm_index]);  // per-arm
          if (g_shm_msgs != nullptr) {
            sync_arm_targets_from_state(g_shm_msgs, arm_index, state.q.data());
          }
        }
        LOG(std::string("[Franka arm ") + arm_label + "] Re-entering torque control.\n");
      }
    }
  } catch (const franka::IncompatibleVersionException& e) {
    char buf[512];
    std::snprintf(buf, sizeof(buf),
                  "[Franka arm %s] *** VERSION MISMATCH ***\n  %s\n"
                  "  server_version=%u  library_version=%u\n"
                  "  -> libfranka 버전을 변경해야 합니다.\n",
                  arm_label, e.what(), e.server_version, e.library_version);
    LOG(buf);
  } catch (const franka::NetworkException& e) {
    LOG(std::string("[Franka arm ") + arm_label + "] *** NETWORK ERROR ***\n  " + e.what() + "\n");
  } catch (const franka::Exception& e) {
    LOG(std::string("[Franka arm ") + arm_label + "] *** FRANKA ERROR ***\n  " + e.what() + "\n");
  } catch (const std::exception& e) {
    LOG(std::string("[Franka arm ") + arm_label + "] *** EXCEPTION ***\n  " + e.what() + "\n");
  }

  LOG(std::string("[Franka arm ") + arm_label + "] Thread exiting.\n");
  if (log_fp) { std::fclose(log_fp); }
  return nullptr;
}

void* franka_control_thread_R(void* ptr) {
  const FrankaArmConfig default_cfg{"172.16.0.1", kDefaultSpeedFactor, 1000, kDefaultPrintIntervalUs, kArmIndexR, "R"};
  FrankaArmConfig cfg = default_cfg;
  if (ptr != nullptr) {
    cfg = *static_cast<const FrankaArmConfig*>(ptr);
  }
  cfg.arm_index = kArmIndexR;
  cfg.arm_label = default_cfg.arm_label;
  return franka_control_thread_common(cfg);
}

void* franka_control_thread_L(void* ptr) {
  const FrankaArmConfig default_cfg{"172.16.0.2", kDefaultSpeedFactor, 1000, kDefaultPrintIntervalUs, kArmIndexL, "L"};
  FrankaArmConfig cfg = default_cfg;
  if (ptr != nullptr) {
    cfg = *static_cast<const FrankaArmConfig*>(ptr);
  }
  cfg.arm_index = kArmIndexL;
  cfg.arm_label = default_cfg.arm_label;
  return franka_control_thread_common(cfg);
}

void* data_print_thread(void* ptr) {
  int interval_us = kDefaultPrintIntervalUs;
  if (ptr != nullptr) {
    interval_us = *static_cast<int*>(ptr);
  }
  if (interval_us <= 0) {
    interval_us = kDefaultPrintIntervalUs;
  }

  ensureShmAttached();

  while (true) {
    if (g_shm_msgs != nullptr) {
      // 표시용 읽기: 뮤텍스 없이 직접 읽어도 디스플레이 목적으로는 충분
      std::cout << "\rRightArm q[0..2]=[" << g_shm_msgs->Arm_q_pos[0][0] << ", "
                << g_shm_msgs->Arm_q_pos[0][1] << ", "
                << g_shm_msgs->Arm_q_pos[0][2] << "] "
                << "LeftArm q[0..2]=[" << g_shm_msgs->Arm_q_pos[1][0] << ", "
                << g_shm_msgs->Arm_q_pos[1][1] << ", "
                << g_shm_msgs->Arm_q_pos[1][2] << "] ";
      std::cout.flush();
    }
    std::this_thread::sleep_for(std::chrono::microseconds(interval_us));
  }

  return nullptr;
}
