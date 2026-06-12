#include <array>
#include <chrono>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <thread>

#include <sys/shm.h>

#include "shm.h"  // shm_msg_key (0x7951), SHMmsgs, Arm_Num, Arm_DOF

namespace {

constexpr int    kDefaultHz          = 1000;
constexpr double kDefaultDurationSec = 5.0;

struct Config {
  std::string csv_path;
  int    hz{kDefaultHz};
  double duration_sec{kDefaultDurationSec};
  int    arm_index{0};  // 0=R, 1=L
};

bool parseArgs(int argc, char **argv, Config &cfg) {
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--csv" && i + 1 < argc) {
      cfg.csv_path = argv[++i];
    } else if (arg == "--hz" && i + 1 < argc) {
      cfg.hz = std::stoi(argv[++i]);
    } else if (arg == "--duration" && i + 1 < argc) {
      cfg.duration_sec = std::stod(argv[++i]);
    } else if (arg == "--arm-index" && i + 1 < argc) {
      cfg.arm_index = std::stoi(argv[++i]);
    } else if (arg == "--help") {
      std::cout <<
        "Usage: shm_arm_target_logger --csv <path> [--hz 1000] [--duration 5.0] [--arm-index 0|1]\n"
        "  --arm-index 0 : R arm (default)\n"
        "  --arm-index 1 : L arm\n";
      return false;
    } else {
      std::cerr << "Unknown/invalid argument: " << arg << "\n";
      return false;
    }
  }
  if (cfg.csv_path.empty()) {
    std::cerr << "Missing required argument: --csv <path>\n";
    return false;
  }
  if (cfg.hz <= 0 || cfg.duration_sec <= 0.0 ||
      cfg.arm_index < 0 || cfg.arm_index >= Arm_Num) {
    std::cerr << "Invalid argument values (hz=" << cfg.hz
              << ", duration=" << cfg.duration_sec
              << ", arm_index=" << cfg.arm_index << ")\n";
    return false;
  }
  return true;
}

}  // namespace

int main(int argc, char **argv) {
  Config cfg;
  if (!parseArgs(argc, argv, cfg)) {
    return 1;
  }

  // shm_msg_key (0x7951) : shm.h 정의
  int shm_id = shmget(shm_msg_key, sizeof(SHMmsgs), IPC_CREAT | 0666);
  if (shm_id == -1) {
    std::cerr << "shmget failed\n";
    return 1;
  }

  auto *shm_msgs = static_cast<SHMmsgs *>(shmat(shm_id, nullptr, 0));
  if (shm_msgs == reinterpret_cast<SHMmsgs *>(-1)) {
    std::cerr << "shmat failed\n";
    return 1;
  }

  std::ofstream ofs(cfg.csv_path);
  if (!ofs.is_open()) {
    std::cerr << "Failed to open CSV file: " << cfg.csv_path << "\n";
    shmdt(shm_msgs);
    return 1;
  }

  // CSV 헤더
  ofs << "sample,arm_index,t_rel_sec,t_abs_ns";
  for (int j = 0; j < Arm_DOF; ++j) ofs << ",q"  << (j + 1);
  for (int j = 0; j < Arm_DOF; ++j) ofs << ",dq" << (j + 1);
  ofs << "\n";

  const auto   period       = std::chrono::duration<double>(1.0 / static_cast<double>(cfg.hz));
  const int64_t total_samples = static_cast<int64_t>(
    cfg.duration_sec * static_cast<double>(cfg.hz));
  auto next_tick = std::chrono::steady_clock::now();
  const auto t0  = next_tick;

  ofs << std::fixed << std::setprecision(9);
  for (int64_t s = 0; s < total_samples; ++s) {
    const auto now_steady = std::chrono::steady_clock::now();
    const auto now_sys    = std::chrono::system_clock::now();
    const double rel = std::chrono::duration<double>(now_steady - t0).count();
    const int64_t abs_ns =
      std::chrono::duration_cast<std::chrono::nanoseconds>(
        now_sys.time_since_epoch()).count();

    std::array<double, Arm_DOF> q{}, dq{};
    for (int j = 0; j < Arm_DOF; ++j) {
      q[j]  = shm_msgs->Arm_q_tar[cfg.arm_index][j];
      dq[j] = shm_msgs->Arm_dq_tar[cfg.arm_index][j];
    }

    ofs << s << "," << cfg.arm_index << "," << rel << "," << abs_ns;
    for (int j = 0; j < Arm_DOF; ++j) ofs << "," << q[j];
    for (int j = 0; j < Arm_DOF; ++j) ofs << "," << dq[j];
    ofs << "\n";

    next_tick += std::chrono::duration_cast<std::chrono::steady_clock::duration>(period);
    std::this_thread::sleep_until(next_tick);
  }

  ofs.close();
  shmdt(shm_msgs);
  std::cout << "Saved " << total_samples << " samples (arm_index=" << cfg.arm_index
            << ") → " << cfg.csv_path << "\n";
  return 0;
}
