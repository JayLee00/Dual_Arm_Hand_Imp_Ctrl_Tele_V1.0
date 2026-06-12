#pragma once

#include <atomic>
#include <cstdint>
#include <sys/ipc.h>

constexpr int Hand_Num = 2;
constexpr int Hand_DOF = 16;
constexpr int Kinesthetic_Sensor_Num = 4;
constexpr int Kinesthetic_Sensor_DOF = 3;
constexpr int Tactile_Sensor_Num = 60;
constexpr int Finger_Num = 4;
constexpr int Cartesian_DOF = 3;
constexpr int Quaternion_DOF = 4;

constexpr int  Arm_Num = 2;
constexpr int  Arm_DOF  = 7;

constexpr int  Glove_Num = 1;
constexpr int  Glove_DOF = 16;
constexpr int  Glove_Tactile_Sensor_Num = 16;

constexpr key_t shm_msg_key = 0x7951;
constexpr key_t shm_rd_key = 10338;

struct SHMmsgs {
    // Hand Information
    uint16_t Hand_mode[Hand_Num];
    uint16_t Hand_servo_on[Hand_Num];

    float Hand_q_pos[Hand_Num][Hand_DOF];
    float Hand_q_tar[Hand_Num][Hand_DOF];

    float Hand_q_cur[Hand_Num][Hand_DOF];
    float Hand_kin[Hand_Num][Kinesthetic_Sensor_Num][Kinesthetic_Sensor_DOF];
    float Hand_tac[Hand_Num][Tactile_Sensor_Num];

    float Hand_c_pos[Hand_Num][Finger_Num][Cartesian_DOF];
    float Hand_c_quat[Hand_Num][Finger_Num][Quaternion_DOF];

    // Franka Arm Information
    double Arm_q_pos[Arm_Num][Arm_DOF];
    double Arm_q_tar[Arm_Num][Arm_DOF];
    double Arm_dq_tar[Arm_Num][Arm_DOF];

    double Arm_q_vel[Arm_Num][Arm_DOF];     // Franka velocity
    double Arm_c_pos[Arm_Num][16];          // Cartesian space pose (End-effector)
    double Arm_q_tq[Arm_Num][Arm_DOF];      // Franka torque

    double Arm_Speed_Factor[Arm_Num];       // Speed factor for motion generator
    
    // Glove Information
    float Glove_q_pos[Glove_Num];
    float Glove_tac[Glove_Num][Glove_Tactile_Sensor_Num];


    std::atomic<int> process_num;
};

void init_shm(int shm_key, int &shm_id, SHMmsgs **shm_ref);
void deleteSharedMemory(int shm_id, SHMmsgs *shm_ref);

// Arm_q_tar / Arm_dq_tar ← current joint state
void sync_arm_targets_from_state(SHMmsgs *shm, int arm_index, const double q[Arm_DOF]);

// Hand_q_tar ← Hand_q_pos (after EtherCAT first feedback)
void sync_hand_targets_from_position(SHMmsgs *shm, int hand_index);
