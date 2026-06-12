#include "vive_teleop/shm_bridge.hpp"

#include <algorithm>
#include <cerrno>
#include <cstdio>
#include <cstring>

#include <sys/shm.h>

ShmBridge::ShmBridge(int arm_index)
  : arm_index_(std::clamp(arm_index, 0, Arm_Num - 1)) {}

bool ShmBridge::attach() {
  if (shm_msgs_ != nullptr) {
    return true;
  }

  shm_id_ = shmget(shm_msg_key, sizeof(SHMmsgs), IPC_CREAT | 0666);
  if (shm_id_ == -1) {
    std::fprintf(stderr, "[ShmBridge][arm%d] shmget failed: %s\n",
                 arm_index_, std::strerror(errno));
    return false;
  }

  shm_msgs_ = static_cast<SHMmsgs*>(shmat(shm_id_, nullptr, 0));
  if (shm_msgs_ == reinterpret_cast<SHMmsgs*>(-1)) {
    std::fprintf(stderr, "[ShmBridge][arm%d] shmat failed: %s\n",
                 arm_index_, std::strerror(errno));
    shm_msgs_ = nullptr;
    return false;
  }

  shm_msgs_->process_num++;
  return true;
}

bool ShmBridge::readArmState(std::array<double, Arm_DOF>& q,
                             std::array<double, Arm_DOF>& dq,
                             std::array<double, 16>& o_t_ee) const {
  if (shm_msgs_ == nullptr) {
    return false;
  }

  for (int i = 0; i < Arm_DOF; ++i) {
    q[i] = shm_msgs_->Arm_q_pos[arm_index_][i];
    dq[i] = shm_msgs_->Arm_q_vel[arm_index_][i];
  }
  std::memcpy(o_t_ee.data(), shm_msgs_->Arm_c_pos[arm_index_], 16 * sizeof(double));
  return true;
}

bool ShmBridge::writeArmTargets(const std::array<double, Arm_DOF>& q,
                                const std::array<double, Arm_DOF>& dq) {
  if (shm_msgs_ == nullptr) {
    return false;
  }

  for (int i = 0; i < Arm_DOF; ++i) {
    shm_msgs_->Arm_q_tar[arm_index_][i] = q[i];
    shm_msgs_->Arm_dq_tar[arm_index_][i] = dq[i];
  }
  return true;
}

ShmBridge::~ShmBridge() {
  if (shm_msgs_ == nullptr) {
    return;
  }
  shm_msgs_->process_num--;
  shmdt(shm_msgs_);
  shm_msgs_ = nullptr;
}
