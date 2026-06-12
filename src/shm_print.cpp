#include "shm_print.h"
#include "shm.h"
#include "Ethercat_setting.h"

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <thread>

// Ctrl+P 토글 플래그 정의 (선언은 shm_print.h)
std::atomic<bool> g_print_paused{false};

namespace {

constexpr int kDefaultIntervalMs = 100;

// 화면에 그리는 총 줄 수 (cursor-up 이동량):
//   Arm q + Arm tar × 2 arms          = 4 줄
//   Hand q + Hand tar + info × 2 hands = 6 줄
//   합계 = 10 줄
constexpr int kPrintLines = 10;

static const char* kArmLabels[Arm_Num]   = {"R", "L"};
static const char* kHandLabels[Hand_Num] = {"R", "L"};

}  // namespace

extern "C" void* shm_print_thread(void* ptr) {
  int interval_ms = kDefaultIntervalMs;
  if (ptr != nullptr) {
    interval_ms = *static_cast<int*>(ptr);
  }
  if (interval_ms <= 0) {
    interval_ms = kDefaultIntervalMs;
  }

  int shm_id = -1;
  SHMmsgs* shm_msgs = nullptr;
  init_shm(shm_msg_key, shm_id, &shm_msgs);
  if (shm_msgs == nullptr) {
    std::fprintf(stdout, "[shm_print] init_shm failed\n");
    return nullptr;
  }

  // 출력 루프 시작 전 300ms 대기
  std::this_thread::sleep_for(std::chrono::milliseconds(300));

  bool first = true;   // true이면 cursor-up 없이 새로 출력

  while (!g_request_shutdown) {

    // ── 일시 정지 중 ───────────────────────────────────────────────
    if (g_print_paused.load(std::memory_order_relaxed)) {
      // 재개 시 기존 줄 위로 올라가지 않도록 리셋
      first = true;
      std::this_thread::sleep_for(std::chrono::milliseconds(interval_ms));
      continue;
    }

    // ── in-place 갱신: 커서를 위로 올리고 화면 끝까지 지우기 ─────────
    // \033[NА : 커서 N줄 위로
    // \033[J  : 커서 위치부터 화면 끝까지 지우기 (EtherCAT 등 외부 출력 제거)
    if (!first) {
      std::fprintf(stdout, "\033[%dA\033[J", kPrintLines);
    }
    first = false;

    // ── Arm 상태: R / L ────────────────────────────────────────────
    for (int a = 0; a < Arm_Num; ++a) {
      std::fprintf(stdout, "[SHM][%s] Arm q  =[", kArmLabels[a]);
      for (int i = 0; i < Arm_DOF; ++i) {
        std::fprintf(stdout, "%.4f", shm_msgs->Arm_q_pos[a][i]);
        if (i < Arm_DOF - 1) std::fprintf(stdout, ", ");
      }
      std::fprintf(stdout, "]\n");

      std::fprintf(stdout, "[SHM][%s] Arm tar=[", kArmLabels[a]);
      for (int i = 0; i < Arm_DOF; ++i) {
        std::fprintf(stdout, "%.4f", shm_msgs->Arm_q_tar[a][i]);
        if (i < Arm_DOF - 1) std::fprintf(stdout, ", ");
      }
      std::fprintf(stdout, "]\n");
    }

    // ── Hand 상태: R / L ───────────────────────────────────────────
    for (int h = 0; h < Hand_Num; ++h) {
      std::fprintf(stdout, "[SHM][%s] Hand q  =[", kHandLabels[h]);
      for (int i = 0; i < Hand_DOF; ++i) {
        std::fprintf(stdout, "%.4f", static_cast<double>(shm_msgs->Hand_q_pos[h][i]));
        if (i < Hand_DOF - 1) std::fprintf(stdout, ", ");
      }
      std::fprintf(stdout, "]\n");

      std::fprintf(stdout, "[SHM][%s] Hand tar=[", kHandLabels[h]);
      for (int i = 0; i < Hand_DOF; ++i) {
        std::fprintf(stdout, "%.4f", static_cast<double>(shm_msgs->Hand_q_tar[h][i]));
        if (i < Hand_DOF - 1) std::fprintf(stdout, ", ");
      }
      std::fprintf(stdout, "]\n");

      std::fprintf(stdout, "[SHM][%s] servo_on=%u  hand_mode=%u\n",
                   kHandLabels[h],
                   static_cast<unsigned>(shm_msgs->Hand_servo_on[h]),
                   static_cast<unsigned>(shm_msgs->Hand_mode[h]));
    }

    std::fflush(stdout);
    std::this_thread::sleep_for(std::chrono::milliseconds(interval_ms));
  }

  return nullptr;
}
