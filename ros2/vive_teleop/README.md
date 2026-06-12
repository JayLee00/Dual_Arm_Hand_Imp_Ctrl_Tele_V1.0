# vive_teleop

Vive Tracker 6DOF delta → Franka dual-arm teleoperation via SysV SHM.

> **개발 기록·이슈·발산 수정(IK 래치) 상세:** [`../../VIVE_TELEOP_DEV.md`](../../VIVE_TELEOP_DEV.md)  
> **송신측 스펙:** [`../../TELEOP_INTERFACE.md`](../../TELEOP_INTERFACE.md)

## Architecture

```text
[Vive Tracker R/L]
        ↓
[vive_teleop_delta]  (Vive → delta JSON)
        ↓  /teleop/delta/right|left  (std_msgs/String)
[vive_teleop_node R/L]
  read  SHM Arm_c_pos, Arm_q_pos
  write SHM Arm_q_tar, Arm_dq_tar
        ↓
[Dual_Arm_Hand_Imp_Ctrl_V1_0]  franka_arm.cpp (1 kHz joint impedance)
```

## Build

```bash
# 1) Main C++ project (libfranka required for IK)
cd /home/prime/Dual_Arm_Hand_Imp_Ctrl_V1.0
cmake -S . -B build && cmake --build build -j$(nproc)

# 2) ROS 2 package
cd /home/prime/Dual_Arm_Hand_Imp_Ctrl_V1.0/ros2
source /opt/ros/humble/setup.bash
colcon build --packages-select vive_teleop
source install/setup.bash
```

## Run

```bash
# Terminal 1: C++ main (SHM + robot)
sudo ./build/test/Dual_Arm_Hand_Imp_Ctrl_V1_0

# Terminal 2: teleop (do NOT run trajectory_receiver simultaneously)
export ROS_DOMAIN_ID=9
ros2 launch vive_teleop dual_vive_teleop.launch.py
```

## Topics

| Arm | Delta input topic | Type |
|-----|-------------------|------|
| R (index 0) | `/teleop/delta/right` | `std_msgs/String` (JSON) |
| L (index 1) | `/teleop/delta/left` | `std_msgs/String` (JSON) |

JSON fields (from `vive_teleop_delta`):

- `pos[3]` — translation delta [m]
- `rot[3]` — rotation delta [rad]
- `engaged` — clutch (sync EE pose on rising edge)
- `valid` — tracking valid (false → hold)

### 스케일 조절 (Python, 재빌드 불필요)

`ros2/vive_teleop/teleop_settings.py` 만 수정:

```python
TELEOP_SCALE = 0.3    # 현재값 — 필요 시 조절
# TELEOP_SCALE = 0.01  # 1%
# TELEOP_SCALE = 1.0   # 1:1
DELTA_MODE = 'cumulative'   # 필수 (vive_teleop_delta 와 일치)
DELTA_DEADBAND = 1e-6     # 동일 delta 시 IK 재실행 방지
```

저장 후 launch 재시작:

```bash
ros2 launch vive_teleop dual_vive_teleop.launch.py
```

일회성 override: `teleop_scale:=0.05`

저역통과 필터(LPF)는 **delta publish 쪽** (`vive_teleop_delta`)에서 적용 권장.

Parameter `delta_input_type`:

- `json` (default) — `/teleop/delta/*`
- `msg` — `vive_teleop/ViveTrackerDelta`
- `twist` — `geometry_msgs/TwistStamped`

## Arm state monitor

```bash
ros2 launch vive_teleop arm_state_monitor.launch.py
```

## Mock test (no Vive hardware)

```bash
# Requires C++ main running for SHM
ros2 launch vive_teleop mock_teleop_test.launch.py
```

## Next steps

- [x] `/teleop/delta/*` JSON input
- [x] cumulative delta + IK latch (target 발산 방지)
- [x] `arm_state_monitor`
- [ ] `R_align` (트래커↔EE 축 정렬)
- [ ] Workspace limits and E-stop integration
