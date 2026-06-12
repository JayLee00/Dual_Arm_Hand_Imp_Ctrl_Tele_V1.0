#include "shm_arm_target_writer.hpp"

#include <algorithm>
#include <cerrno>
#include <cstdio>
#include <cstring>

#include <sys/shm.h>

ShmArmTargetWriter::ShmArmTargetWriter(int arm_index)
  : arm_index_(std::clamp(arm_index, 0, Arm_Num - 1)) {}

bool ShmArmTargetWriter::attach() {
  if (shm_msgs_ != nullptr) {
    return true;
  }

  // shm_msg_key (0x7951) 은 shm.h 에서 정의됨
  shm_id_ = shmget(shm_msg_key, sizeof(SHMmsgs), IPC_CREAT | 0666);
  if (shm_id_ == -1) {
    std::fprintf(stderr, "[ShmArmTargetWriter][arm%d] shmget failed: %s\n",
                 arm_index_, std::strerror(errno));
    return false;
  }

  shm_msgs_ = static_cast<SHMmsgs *>(shmat(shm_id_, nullptr, 0));
  if (shm_msgs_ == reinterpret_cast<SHMmsgs *>(-1)) {
    std::fprintf(stderr, "[ShmArmTargetWriter][arm%d] shmat failed: %s\n",
                 arm_index_, std::strerror(errno));
    shm_msgs_ = nullptr;
    return false;
  }

  if (shm_msgs_->process_num == 0) {
    // SysV SHM 은 최초 생성 시 zero-init. Speed factor 기본값 설정.
    for (int a = 0; a < Arm_Num; ++a) {
      shm_msgs_->Arm_Speed_Factor[a] = 0.1;
    }
  }
  shm_msgs_->process_num++;

  return true;
}

bool ShmArmTargetWriter::writeTargets(const std::array<double, Arm_DOF> &q,
                                      const std::array<double, Arm_DOF> &dq) {
  if (shm_msgs_ == nullptr && !attach()) {
    return false;
  }

  for (int i = 0; i < Arm_DOF; ++i) {
    shm_msgs_->Arm_q_tar[arm_index_][i]  = q[i];
    shm_msgs_->Arm_dq_tar[arm_index_][i] = dq[i];
  }
  return true;
}

ShmArmTargetWriter::~ShmArmTargetWriter() {
  if (shm_msgs_ == nullptr) {
    return;
  }
  shm_msgs_->process_num--;
  shmdt(shm_msgs_);
  shm_msgs_ = nullptr;
}
