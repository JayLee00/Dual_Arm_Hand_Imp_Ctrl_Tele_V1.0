# Dual Arm Hand Impedance Control V1.0

Franka FR3 **양팔** + KISTAR Hand **양손** 임피던스 제어 통합 프로젝트입니다.

| 구성 요소 | 내용 |
|----------|------|
| **Franka FR3 R/L arm** | libfranka 기반 관절 토크 임피던스 제어 (1 kHz RT callback) |
| **KISTAR Hand R/L** | SOEM EtherCAT 통신, 16 DOF 손가락 제어 |
| **SHM (SysV)** | 프로세스 간 상태/목표 공유 (`key=0x7951`) |
| **ROS 2 (Humble)** | MoveIt trajectory → SHM 주입, JointState publish |

---

## 1. 디렉터리 구조

```text
Dual_Arm_Hand_Imp_Ctrl_V1.0/
├── src/
│   ├── Ethercat_setting.cpp   # Hand EtherCAT I/O (SOEM), PDO 송수신
│   ├── franka_arm.cpp         # FR3 임피던스 토크 제어 스레드 (R/L)
│   ├── shm.cpp                # SHM attach / init / remove
│   ├── fk_solver.cpp          # Hand tip FK (quat 포함)
│   ├── hdf5_logger.cpp        # SHM → HDF5 로그 유틸
│   └── shm_print.cpp          # 터미널 인-플레이스 상태 출력
├── inc/
│   ├── shm.h                  # SHMmsgs 구조체 정의 (key=0x7951)
│   ├── franka_arm.h           # FrankaArmConfig, g_arm_control_ready[]
│   └── Ethercat_setting.h     # g_request_shutdown, EthercatMasterConfig
├── test/
│   └── Dual_Arm_Hand_Imp_Ctrl_V1_0.cpp   # 통합 실행 엔트리포인트
├── libfranka/                 # 번들 libfranka (FR3 최신 펌웨어 기준)
├── soem_lib/                  # SOEM 정적 링크
└── ros2/
    ├── vive_teleop/           # Vive Tracker delta → SHM Arm_q_tar (양팔 텔레옵)
    ├── trajectory_receiver/   # FollowJointTrajectory → SHM 타깃 (양팔)
    └── trajectory_raw_logger/ # Raw goal 파일 로깅 (진단용)
```

---

## 2. SHM 레이아웃

**SHM key: `0x7951`** (inc/shm.h `shm_msg_key`)

```
SHMmsgs {
  // ── Arm (2팔 × 7 DOF) ──────────────────────────
  Arm_q_pos  [2][7]   현재 관절각  [rad]       ← franka_arm.cpp 가 씀
  Arm_q_tar  [2][7]   목표 관절각  [rad]       ← trajectory_receiver 가 씀
  Arm_dq_tar [2][7]   목표 관절속도[rad/s]     ← trajectory_receiver 가 씀
  Arm_q_vel  [2][7]   현재 관절속도[rad/s]     ← franka_arm.cpp 가 씀
  Arm_q_tq   [2][7]   현재 관절토크[Nm]        ← franka_arm.cpp 가 씀
  Arm_c_pos  [2][16]  End-effector pose        ← franka_arm.cpp 가 씀

  // ── Hand (2손 × 16 DOF) ─────────────────────────
  Hand_q_pos [2][16]  현재 손 관절각            ← Ethercat_setting.cpp 가 씀
  Hand_q_tar [2][16]  목표 손 관절각            ← 외부에서 씀
  Hand_mode / Hand_servo_on / Hand_kin / Hand_tac / ...
}
// 인덱스: 0 = R(Right),  1 = L(Left)
```

---

## 3. 런타임 데이터 흐름

```text
[ROS 2 MoveIt / Action Client]
        │  FollowJointTrajectory Goal
        ▼
┌─────────────────────┐   ┌─────────────────────┐
│ trajectory_receiver │   │ trajectory_receiver │
│   _node_r (arm=0)   │   │   _node_l (arm=1)   │
└────────┬────────────┘   └────────┬────────────┘
         │ quintic 보간              │ quintic 보간
         ▼                         ▼
    SHM Arm_q_tar[0]          SHM Arm_q_tar[1]
    SHM Arm_dq_tar[0]         SHM Arm_dq_tar[1]
         │                         │
         ▼                         ▼
  franka_arm.cpp (R)        franka_arm.cpp (L)
  1 kHz RT torque callback  1 kHz RT torque callback
         │                         │
         ▼                         ▼
  Franka FR3 R arm          Franka FR3 L arm
  (172.16.0.1)              (172.17.0.1)

[EtherCAT Hand Slave R/L]
  <─ PDO ──> Ethercat_setting.cpp <─> SHM Hand_q_pos/tar/tac/kin
```

---

## 4. 스레드 구성

`test/Dual_Arm_Hand_Imp_Ctrl_V1_0.cpp` 기준:

| 스레드 | 역할 |
|--------|------|
| `franka_control_thread_R` | R arm RT 토크 제어 (1 kHz) |
| `franka_control_thread_L` | L arm RT 토크 제어 (1 kHz) |
| `ecatthread` | EtherCAT cyclic I/O (1 kHz, Hand) |
| `ecatcheck` | EtherCAT slave 상태 복구 |
| `shm_print_thread` | 터미널 인-플레이스 상태 출력 |
| `input_thread` | raw-mode 키 입력 처리 |

> **시작 순서**: 양팔 모두 `g_arm_control_ready[0/1]` 가 `true` 가 된 뒤에  
> `shm_print_thread` 시작 → 메시지 겹침 방지

### 키 입력

| 키 | 동작 |
|----|------|
| `Ctrl+C` | 즉시 강제 종료 (`_Exit(0)`) |
| `Ctrl+P` | shm_print 일시 정지 / 재개 토글 |

---

## 5. C++ 제어 파라미터

**Franka arm (FrankaArmConfig)**:

| 파라미터 | R arm | L arm | 설명 |
|---------|-------|-------|------|
| `robot_ip` | `172.16.0.1` | `172.17.0.1` | 환경변수 `FRANKA_ARM_R_IP` / `_L_IP` 로 오버라이드 |
| `speed_factor` | 0.1 | 0.1 | 모션 속도 배율 |
| `legacy_firmware` | `false` | `false` | 최신 FR3 펌웨어 기준 |
| `k_gains` | `{600,600,600,600,250,150,50}` | 동일 | 강성 게인 [Nm/rad] |
| `d_gains` | `{50,50,50,50,30,25,15}` | 동일 | 감쇠 게인 [Nm·s/rad] |

**Hand EtherCAT**:

| 환경변수 | 기본값 | 설명 |
|---------|--------|------|
| `HAND_ETH0_IF` | `enp1s0f0` | R hand EtherCAT 인터페이스 |
| `HAND_ETH1_IF` | `enp1s0f1` | L hand EtherCAT 인터페이스 |

---

## 6. C++ 빌드

```bash
cd /home/prime/Dual_Arm_Hand_Imp_Ctrl_V1.0
cmake -S . -B build
cmake --build build -j$(nproc)
```

산출물: `build/test/Dual_Arm_Hand_Imp_Ctrl_V1_0`

---

## 7. C++ 실행

```bash
# root 권한 필요 (EtherCAT raw socket + RT scheduling)
sudo ./build/test/Dual_Arm_Hand_Imp_Ctrl_V1_0 [eth0_if] [eth1_if]

# 예: 인터페이스 명시
sudo FRANKA_ARM_R_IP=172.16.0.1 FRANKA_ARM_L_IP=172.17.0.1 \
  ./build/test/Dual_Arm_Hand_Imp_Ctrl_V1_0 enp1s0f0 enp1s0f1
```

**에러 로그** (shm_print가 가려도 파일로 남김):
- R arm: `/tmp/franka_R.log`
- L arm: `/tmp/franka_L.log`

---

## 8. ROS 2 연동

### 8.1 빌드

```bash
cd /home/prime/Dual_Arm_Hand_Imp_Ctrl_V1.0/ros2
source /opt/ros/humble/setup.bash
colcon build --packages-select trajectory_receiver trajectory_raw_logger
source install/setup.bash
```

### 8.2 환경 변수 설정

```bash
export ROS_DOMAIN_ID=9
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_LOCALHOST_ONLY=0
```

### 8.3 양팔 동시 실행 (권장)

```bash
ros2 launch trajectory_receiver dual_arm.launch.py
```

| 항목 | R arm | L arm |
|------|-------|-------|
| Action server | `/fr3_r_arm_controller/follow_joint_trajectory` | `/fr3_l_arm_controller/follow_joint_trajectory` |
| JointState topic | `/joint_states_r` | `/joint_states_l` |
| SHM 슬롯 | `Arm_q_tar[0]` | `Arm_q_tar[1]` |
| 노드 이름 | `trajectory_receiver_node_r` | `trajectory_receiver_node_l` |

### 8.4 단일 팔 실행

```bash
# R arm
ros2 launch trajectory_receiver trajectory_receiver.launch.py \
  arm_index:=0

# L arm
ros2 launch trajectory_receiver trajectory_receiver.launch.py \
  arm_index:=1 \
  action_name:=/fr3_l_arm_controller/follow_joint_trajectory \
  joint_state_topic:=/joint_states_l
```

### 8.5 노드/Action 상태 확인

```bash
ros2 node list
# /trajectory_receiver_node_r
# /trajectory_receiver_node_l

ros2 action list
# /fr3_r_arm_controller/follow_joint_trajectory
# /fr3_l_arm_controller/follow_joint_trajectory

ros2 topic echo /joint_states_r
ros2 topic echo /joint_states_l
```

### 8.6 테스트 Goal 전송

```bash
# YAML 파일로 R arm 테스트
ros2 run trajectory_receiver trajectory_file_client.py \
  --file /home/prime/Dual_Arm_Hand_Imp_Ctrl_V1.0/ros2/trajectory_receiver/config/sample_trajectory.yaml

# YAML 파일로 L arm 테스트
ros2 run trajectory_receiver trajectory_file_client.py \
  --file /home/prime/Dual_Arm_Hand_Imp_Ctrl_V1.0/ros2/trajectory_receiver/config/l_arm_sample_trajectory.yaml
```

### 8.7 Raw goal 로깅 (진단)

```bash
ros2 launch trajectory_raw_logger trajectory_raw_logger.launch.py
# R arm → /tmp/trajectory_raw_r.log
# L arm → /tmp/trajectory_raw_l.log
```

### 8.8 Vive 텔레옵 (vive_teleop)

```bash
# trajectory_receiver 와 동시 실행 금지
ros2 launch vive_teleop dual_vive_teleop.launch.py
ros2 launch vive_teleop arm_state_monitor.launch.py   # R/L state vs target
```

- 개발 기록·발산 수정(IK 래치) → [VIVE_TELEOP_DEV.md](VIVE_TELEOP_DEV.md)
- Vive PC 송신 스펙 → [TELEOP_INTERFACE.md](TELEOP_INTERFACE.md)
- 스케일 튜닝 → `ros2/vive_teleop/teleop_settings.py` (`TELEOP_SCALE`)

### 8.9 상세 문서

- ROS 2 파라미터 전체 목록, 플로팅, CSV 로깅 → [ros2/trajectory_receiver/README.md](ros2/trajectory_receiver/README.md)
- Raw logger 옵션 → [ros2/trajectory_raw_logger/README.md](ros2/trajectory_raw_logger/README.md)
- Vive 텔레옵 패키지 요약 → [ros2/vive_teleop/README.md](ros2/vive_teleop/README.md)
