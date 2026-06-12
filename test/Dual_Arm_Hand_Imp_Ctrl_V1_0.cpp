#include <csignal>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <pthread.h>
#include <termios.h>
#include <thread>
#include <unistd.h>

#include "Ethercat_setting.h"
#include "franka_arm.h"
#include "shm_print.h"

// ── 터미널 raw 모드 관리 ──────────────────────────────────────────────────────
namespace {

struct termios g_saved_termios;
bool g_raw_mode = false;

void restore_terminal() {
    if (g_raw_mode) {
        tcsetattr(STDIN_FILENO, TCSANOW, &g_saved_termios);
        g_raw_mode = false;
    }
}

/**
 * stdin 키 입력 스레드 (raw 모드):
 *   Ctrl+C (0x03) → _Exit(0) 즉시 강제 종료
 *   Ctrl+P (0x10) → SHM 프린트 일시정지 / 재개 토글
 */
void* input_thread_fn(void* /*ptr*/) {
    if (!isatty(STDIN_FILENO)) return nullptr;

    tcgetattr(STDIN_FILENO, &g_saved_termios);

    struct termios raw = g_saved_termios;
    // raw 모드: 한 글자씩 읽기, 에코 없음, ISIG 끔 (Ctrl+C가 SIGINT 대신 문자 0x03으로 전달됨)
    raw.c_lflag &= ~static_cast<tcflag_t>(ICANON | ECHO | ISIG);
    raw.c_cc[VMIN]  = 1;
    raw.c_cc[VTIME] = 0;
    tcsetattr(STDIN_FILENO, TCSANOW, &raw);
    g_raw_mode = true;
    std::atexit(restore_terminal);  // 비정상 종료 시에도 터미널 복원

    while (true) {
        char c = 0;
        if (read(STDIN_FILENO, &c, 1) != 1) break;

        if (c == 0x03) {                            // Ctrl+C → 강제 종료
            restore_terminal();
            std::fprintf(stderr, "\n[입력] Ctrl+C — 강제 종료\n");
            _Exit(0);

        } else if (c == 0x10) {                     // Ctrl+P → 프린트 토글
            bool paused = !g_print_paused.load(std::memory_order_relaxed);
            g_print_paused.store(paused, std::memory_order_relaxed);
            std::fprintf(stderr, "\n[입력] 프린트 %s (Ctrl+P)\n",
                         paused ? "일시 정지" : "재개");
        }
    }
    return nullptr;
}

}  // namespace

// ── main ─────────────────────────────────────────────────────────────────────
int main(int argc, char *argv[])
{
    std::printf("Dual arm and KISTAR hand impedance control\n");
    std::printf("  Ctrl+C : 강제 종료  |  Ctrl+P : 프린트 일시정지/재개\n\n");

    // SIGINT 백업 핸들러 (raw 모드가 아닐 때 / 외부 kill -INT 대응)
    std::signal(SIGINT, signal_callback_handler);

    // 키 입력 스레드 시작 (raw mode stdin)
    pthread_t input_t;
    pthread_create(&input_t, nullptr, &input_thread_fn, nullptr);

    
    const char *hand_if_0 = (argc > 1) ? argv[1] : std::getenv("HAND_ETH0_IF");
    const char *hand_if_1 = (argc > 2) ? argv[2] : std::getenv("HAND_ETH1_IF");
    std::printf("Using hand EtherCAT interfaces: hand0=%s hand1=%s\n",
                (hand_if_0 != nullptr) ? hand_if_0 : "(default)",
                (hand_if_1 != nullptr) ? hand_if_1 : "(default)");

    pthread_t franka_thread_r;
    pthread_t franka_thread_l;
    pthread_t shm_print_t;
    const char* robot_ip_r = std::getenv("FRANKA_ARM_R_IP");
    const char* robot_ip_l = std::getenv("FRANKA_ARM_L_IP");

    // ── 양팔 모두 최신 FR3 펌웨어로 통일 ────────────────────────────────────
    // k_gains / d_gains 를 0으로 두면 franka_arm.cpp 기본값 사용:
    //   k = {600, 600, 600, 600, 250, 150,  50}  [Nm/rad]
    //   d = { 50,  50,  50,  50,  30,  25,  15}  [Nm·s/rad]

    FrankaArmConfig cfg_r;
    cfg_r.robot_ip                = (robot_ip_r != nullptr) ? robot_ip_r : "172.16.0.1";
    cfg_r.speed_factor            = 0.1;
    cfg_r.control_period_us       = 1000;
    cfg_r.print_interval_us       = 100000;
    cfg_r.arm_index               = 0;
    cfg_r.arm_label               = "R";
    cfg_r.legacy_firmware         = false;  // 최신 FR3
    cfg_r.collision_threshold_scale = 1.0;
    // k_gains / d_gains: 0 → 기본값 자동 적용

    FrankaArmConfig cfg_l;
    cfg_l.robot_ip                = (robot_ip_l != nullptr) ? robot_ip_l : "172.17.0.1";
    cfg_l.speed_factor            = 0.1;
    cfg_l.control_period_us       = 1000;
    cfg_l.print_interval_us       = 100000;
    cfg_l.arm_index               = 1;
    cfg_l.arm_label               = "L";
    cfg_l.legacy_firmware         = false;  // 최신 FR3
    cfg_l.collision_threshold_scale = 1.0;
    // k_gains / d_gains: 0 → 기본값 자동 적용
    pthread_create(&franka_thread_r, nullptr, &franka_control_thread_R, &cfg_r);
    pthread_create(&franka_thread_l, nullptr, &franka_control_thread_L, &cfg_l);

    // ── 양팔 초기화 완료 대기 후 shm_print 시작 ──────────────────────────────
    // 각 팔이 robot.control() 진입 직전에 g_arm_control_ready[i] = true로 설정
    std::printf("양팔 초기화 대기 중...\n");
    while (!g_arm_control_ready[0].load(std::memory_order_acquire) ||
           !g_arm_control_ready[1].load(std::memory_order_acquire)) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    std::printf("양팔 초기화 완료. SHM 모니터 시작.\n\n");

    int shm_print_interval_ms = 100;
    pthread_create(&shm_print_t, nullptr, &shm_print_thread, &shm_print_interval_ms);

    ethercat_run(hand_if_0, hand_if_1);

    pthread_join(franka_thread_r, nullptr);
    pthread_join(franka_thread_l, nullptr);
    pthread_join(shm_print_t, nullptr);

    restore_terminal();
    return 0;
}
