#pragma once

#include <array>
#include <cstdint>

#include "shm.h"

// SysV SHM (key=0x7951) read/write helper for Vive teleoperation nodes.
class ShmBridge {
 public:
  explicit ShmBridge(int arm_index = 0);
  ~ShmBridge();

  ShmBridge(const ShmBridge&) = delete;
  ShmBridge& operator=(const ShmBridge&) = delete;

  bool attach();
  bool isAttached() const { return shm_msgs_ != nullptr; }

  bool readArmState(std::array<double, Arm_DOF>& q,
                    std::array<double, Arm_DOF>& dq,
                    std::array<double, 16>& o_t_ee) const;

  bool writeArmTargets(const std::array<double, Arm_DOF>& q,
                       const std::array<double, Arm_DOF>& dq);

 private:
  int arm_index_{0};
  int shm_id_{-1};
  SHMmsgs* shm_msgs_{nullptr};
};
