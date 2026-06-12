#pragma once

#include <csignal>
#include <cstdint>

// Global shutdown flag: set to 1 by signal_callback_handler (SIGINT/SIGTERM).
// All long-running threads must check this and exit gracefully.
extern volatile std::sig_atomic_t g_request_shutdown;

constexpr int Hand_Data_Read_Byte_Num = 256;
constexpr int Hand_Data_Write_Byte_Num = 64;
constexpr int kEthercatDefaultCycleUs = 1000;
constexpr const char* kDefaultHand0IfName = "enp1s0f0";
constexpr const char* kDefaultHand1IfName = "enp1s0f1";

struct EthercatMasterConfig
{
    const char* if_name;
    int hand_index;
    int cycle_us;
    const char* label;
};

void signal_callback_handler(int signum);
void ethercat_run(const char *hand0_if_name, const char *hand1_if_name);
