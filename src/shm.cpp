#include "shm.h"

#include <algorithm>
#include <cstdlib>
#include <cstdio>
#include <cstring>
#include <sys/shm.h>

void init_shm(int shm_key, int &shm_id, SHMmsgs **shm_ref)
{
    if ((shm_id = shmget(shm_key, sizeof(SHMmsgs), IPC_CREAT | 0666)) == -1)
    {
        std::printf("shm mtx failed\n");
        std::exit(0);
    }

    if ((*shm_ref = static_cast<SHMmsgs *>(shmat(shm_id, nullptr, 0))) == reinterpret_cast<SHMmsgs *>(-1))
    {
        std::printf("shmat failed\n");
        std::exit(0);
    }

    if ((*shm_ref)->process_num == 0)
    {
        std::printf("Process num 0 ! Clean Start!\n");
        std::memset(*shm_ref, 0, sizeof(SHMmsgs));
        for (int arm = 0; arm < Arm_Num; ++arm)
        {
            (*shm_ref)->Arm_Speed_Factor[arm] = 0.1;
        }
    }

    (*shm_ref)->process_num++;
}

void sync_arm_targets_from_state(SHMmsgs *shm, int arm_index, const double q[Arm_DOF])
{
    if (shm == nullptr) {
        return;
    }
    arm_index = std::clamp(arm_index, 0, Arm_Num - 1);
    for (int i = 0; i < Arm_DOF; ++i) {
        shm->Arm_q_tar[arm_index][i] = q[i];
        shm->Arm_dq_tar[arm_index][i] = 0.0;
    }
}

void sync_hand_targets_from_position(SHMmsgs *shm, int hand_index)
{
    if (shm == nullptr) {
        return;
    }
    hand_index = std::clamp(hand_index, 0, Hand_Num - 1);
    for (int i = 0; i < Hand_DOF; ++i) {
        shm->Hand_q_tar[hand_index][i] = shm->Hand_q_pos[hand_index][i];
    }
}

void deleteSharedMemory(int shm_id, SHMmsgs *shm_ref)
{
    if (shm_ref == nullptr)
    {
        return;
    }

    shm_ref->process_num--;
    if (shm_ref->process_num == 0)
    {
        std::printf("process num 0. removing shared memory\n");

        if (shmctl(shm_id, IPC_RMID, nullptr) == -1)
        {
            std::printf("shared memory failed to remove.\n");
        }
        else
        {
            std::printf("Shared memory successfully removed\n");
        }
    }
}
