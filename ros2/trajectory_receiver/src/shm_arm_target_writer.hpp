#pragma once

#include <array>

#include "shm.h"

// SHM에 arm 목표값(Arm_q_tar / Arm_dq_tar)을 쓰는 헬퍼 클래스.
// arm_index : 0 = R arm, 1 = L arm  (shm.h 의 Arm_Num 범위 내)
class ShmArmTargetWriter {
public:
  explicit ShmArmTargetWriter(int arm_index = 0);

  bool attach();
  bool writeTargets(const std::array<double, Arm_DOF> &q,
                    const std::array<double, Arm_DOF> &dq);
  ~ShmArmTargetWriter();

private:
  int arm_index_{0};
  int shm_id_{-1};
  SHMmsgs *shm_msgs_{nullptr};
};
