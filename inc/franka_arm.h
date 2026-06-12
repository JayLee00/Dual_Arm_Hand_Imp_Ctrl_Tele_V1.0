#pragma once

#include <array>
#include <atomic>
#include <pthread.h>

struct SHMmsgs;

// ── 각 팔이 robot.control() 진입 직전에 true로 설정 ──────────────────────
// main()에서 양팔 준비 완료 확인 후 shm_print_thread 시작에 사용
extern std::atomic<bool> g_arm_control_ready[2];  // [0]=R, [1]=L

struct FrankaArmConfig {
  const char* robot_ip;
  double speed_factor;
  int control_period_us;
  int print_interval_us;
  int arm_index;
  const char* arm_label;

  // ── 임피던스 게인 (팔마다 다르게 설정 가능) ──────────────────────
  // 0으로 남겨두면 franka_arm.cpp의 기본값 사용
  std::array<double, 7> k_gains{};   // 강성 게인
  std::array<double, 7> d_gains{};   // 감쇠 게인

  // ── 충돌 감지 임계값 스케일 (구형 FR3: 1.0 이하로 낮추면 덜 민감) ─
  // 1.0 = 기본값, 0.5 = 절반 민감도 (구형 펌웨어에서 오검출 방지)
  double collision_threshold_scale{1.0};

  // ── 펌웨어 구분 플래그 ─────────────────────────────────────────────
  // true  = 구형 FR3 (firmware < 5.9, 보수적 파라미터 사용)
  // false = 최신 FR3 (기본 파라미터 사용)
  bool legacy_firmware{false};
};

void* franka_control_thread_R(void* ptr);
void* franka_control_thread_L(void* ptr);
void* data_print_thread(void* ptr);
