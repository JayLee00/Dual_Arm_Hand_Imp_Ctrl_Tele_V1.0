#include "shm.h"

#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <csignal>
#include <thread>

#include <sys/shm.h>

namespace {

constexpr int kDefaultHz = 10;
constexpr int kPrintLines = 21;

volatile std::sig_atomic_t g_running = 1;

void onSignal(int) { g_running = 0; }

const char* kArmLabels[Arm_Num] = {"R", "L"};

int parseHz(int argc, char** argv) {
  if (argc < 2) {
    return kDefaultHz;
  }
  const int hz = std::atoi(argv[1]);
  return hz > 0 ? hz : kDefaultHz;
}

bool attachShm(SHMmsgs*& shm_msgs, int& shm_id) {
  shm_id = shmget(shm_msg_key, sizeof(SHMmsgs), 0666);
  if (shm_id == -1) {
    std::fprintf(stderr, "[arm_state_monitor] shmget(0x%x) failed: %s\n",
                 static_cast<unsigned>(shm_msg_key), std::strerror(errno));
    return false;
  }

  shm_msgs = static_cast<SHMmsgs*>(shmat(shm_id, nullptr, SHM_RDONLY));
  if (shm_msgs == reinterpret_cast<SHMmsgs*>(-1)) {
    std::fprintf(stderr, "[arm_state_monitor] shmat failed: %s\n", std::strerror(errno));
    shm_msgs = nullptr;
    return false;
  }
  return true;
}

void detachShm(SHMmsgs* shm_msgs) {
  if (shm_msgs != nullptr) {
    shmdt(shm_msgs);
  }
}

void printArmBlock(int arm_index, const SHMmsgs* shm, double& max_abs_err) {
  max_abs_err = 0.0;
  std::fprintf(stdout, " [%s]  J   state [rad]    target [rad]     err [rad]\n",
               kArmLabels[arm_index]);
  for (int j = 0; j < Arm_DOF; ++j) {
    const double q = shm->Arm_q_pos[arm_index][j];
    const double tar = shm->Arm_q_tar[arm_index][j];
    const double err = tar - q;
    const double abs_err = std::fabs(err);
    if (abs_err > max_abs_err) {
      max_abs_err = abs_err;
    }
    std::fprintf(stdout, "       %d  %+10.4f   %+10.4f   %+10.4f\n", j + 1, q, tar, err);
  }
}

}  // namespace

int main(int argc, char** argv) {
  const int hz = parseHz(argc, argv);
  const auto period = std::chrono::milliseconds(1000 / hz);

  std::signal(SIGINT, onSignal);
  std::signal(SIGTERM, onSignal);

  SHMmsgs* shm_msgs = nullptr;
  int shm_id = -1;
  if (!attachShm(shm_msgs, shm_id)) {
    std::fprintf(stderr, "[arm_state_monitor] Start C++ main first (SHM owner).\n");
    return 1;
  }

  bool first = true;
  while (g_running) {
    if (!first) {
      std::fprintf(stdout, "\033[%dA\033[J", kPrintLines);
    }
    first = false;

    std::fprintf(stdout, " Franka Arm Monitor  SHM key=0x%x  %d Hz  (Ctrl+C exit)\n",
                 static_cast<unsigned>(shm_msg_key), hz);
    std::fprintf(stdout, " ----------------------------------------------------------------\n");

    double max_err_r = 0.0;
    double max_err_l = 0.0;
    printArmBlock(0, shm_msgs, max_err_r);
    std::fprintf(stdout, "\n");
    printArmBlock(1, shm_msgs, max_err_l);

    std::fprintf(stdout,
                 " ----------------------------------------------------------------\n"
                 " max |err|  R: %.4f rad   L: %.4f rad\n",
                 max_err_r, max_err_l);

    std::fflush(stdout);
    std::this_thread::sleep_for(period);
  }

  std::fprintf(stdout, "\n[arm_state_monitor] stopped.\n");
  detachShm(shm_msgs);
  return 0;
}
