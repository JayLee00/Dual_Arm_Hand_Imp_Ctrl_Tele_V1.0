# trajectory_receiver

`FollowJointTrajectory` 액션 Goal을 받아 **양팔(R/L) Franka FR3** 목표값을 SHM(공유메모리)으로 전달하는 ROS 2 패키지입니다.

---

## 1. 역할 요약

| 항목 | 내용 |
|------|------|
| **입력** | `control_msgs/action/FollowJointTrajectory` |
| **처리** | waypoint → 5차(quintic) 스플라인 보간 @ `loop_hz` Hz |
| **출력①** | SHM `Arm_q_tar[arm_index][7]`, `Arm_dq_tar[arm_index][7]` |
| **출력②** | `sensor_msgs/msg/JointState` (7DOF arm + 16DOF hand) |
| **SHM 키** | `0x7951` (`shm.h` 정의 `shm_msg_key`) |
| **SHM Arm 인덱스** | `0` = R arm, `1` = L arm |

---

## 2. 데이터 흐름

```text
[MoveIt / 외부 클라이언트]
      │
      │  FollowJointTrajectory Goal
      ▼
 ┌─────────────────────────────┐     ┌─────────────────────────────┐
 │ trajectory_receiver_node_r  │     │ trajectory_receiver_node_l  │
 │  arm_index=0 (R arm)        │     │  arm_index=1 (L arm)        │
 │  action: /fr3_r_arm_ctrl/.. │     │  action: /fr3_l_arm_ctrl/.. │
 └────────────┬────────────────┘     └────────────┬────────────────┘
              │  quintic 보간                       │  quintic 보간
              ▼                                    ▼
       SHM key=0x7951
  ┌──────────────────────────────────────────────────────┐
  │  Arm_q_tar[0][7]   Arm_dq_tar[0][7]   ← R arm 목표   │
  │  Arm_q_tar[1][7]   Arm_dq_tar[1][7]   ← L arm 목표   │
  └──────────────────────────────────────────────────────┘
              │                                    │
              ▼                                    ▼
  /joint_states_r (JointState)       /joint_states_l (JointState)
    R arm 7DOF + R hand 16DOF          L arm 7DOF + L hand 16DOF

              ▼
  [RTOS 제어 루프 — Dual_Arm_Hand_Imp_Ctrl_V1_0]
    franka_arm.cpp RT callback → Arm_q_pos / Arm_q_vel / Arm_q_tq 갱신
```

---

## 3. 파라미터

| 파라미터 | 기본값(R) | 기본값(L) | 설명 |
|---------|-----------|-----------|------|
| `arm_index` | `0` | `1` | R=0, L=1 |
| `action_name` | `/fr3_r_arm_controller/follow_joint_trajectory` | `/fr3_l_arm_controller/follow_joint_trajectory` | FollowJT action server 이름 |
| `expected_joint_count` | `7` | `7` | 0이면 개수 검사 비활성 |
| `expected_joint_names` | `fr3_r_joint1..7` | `fr3_l_joint1..7` | joint 이름 / 순서 검사 |
| `write_shm` | `true` | `true` | SHM에 목표값 쓰기 |
| `loop_hz` | `1000.0` | `1000.0` | SHM 갱신 주기 [Hz] |
| `publish_joint_state` | `true` | `true` | JointState publish 여부 |
| `joint_state_topic` | `/joint_states_r` | `/joint_states_l` | JointState 토픽 이름 |
| `joint_state_hz` | `1000.0` | `1000.0` | JointState publish 주기 [Hz] |
| `status_log_hz` | `10.0` | `10.0` | 터미널 상태 로그 주기 (0이면 비활성) |

> **주의**: 양팔 동시 실행(`dual_arm.launch.py`) 시 `status_log_hz`는 `0`으로 설정합니다 (양쪽 노드가 stdout에 동시 덮어쓰면 충돌).

---

## 4. 빌드

```bash
# 작업 디렉터리 기준
cd /home/prime/Dual_Arm_Hand_Imp_Ctrl_V1.0/ros2
colcon build --packages-select trajectory_receiver
source install/setup.bash
```

---

## 5. 실행

### 5-1. 양팔 동시 실행 (권장)

```bash
source /opt/ros/humble/setup.bash
source /home/prime/Dual_Arm_Hand_Imp_Ctrl_V1.0/ros2/install/setup.bash

export ROS_DOMAIN_ID=9
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp

ros2 launch trajectory_receiver dual_arm.launch.py
```

기본 설정:
- R arm: `/fr3_r_arm_controller/follow_joint_trajectory` → SHM `Arm_q_tar[0]` → `/joint_states_r`
- L arm: `/fr3_l_arm_controller/follow_joint_trajectory` → SHM `Arm_q_tar[1]` → `/joint_states_l`

action name 변경 예시:
```bash
ros2 launch trajectory_receiver dual_arm.launch.py \
  r_action_name:=/robot/r_arm/follow_joint_trajectory \
  l_action_name:=/robot/l_arm/follow_joint_trajectory
```

### 5-2. 단일 팔 실행

```bash
# R arm
ros2 launch trajectory_receiver trajectory_receiver.launch.py \
  arm_index:=0 \
  action_name:=/fr3_r_arm_controller/follow_joint_trajectory \
  joint_state_topic:=/joint_states_r

# L arm
ros2 launch trajectory_receiver trajectory_receiver.launch.py \
  arm_index:=1 \
  action_name:=/fr3_l_arm_controller/follow_joint_trajectory \
  joint_state_topic:=/joint_states_l
```

### 5-3. 서버 확인

```bash
ros2 action info /fr3_r_arm_controller/follow_joint_trajectory
ros2 action info /fr3_l_arm_controller/follow_joint_trajectory

# JointState 확인
ros2 topic echo /joint_states_r
ros2 topic echo /joint_states_l
```

---

## 6. 액션 Goal 스펙

`FollowJointTrajectory.Goal.trajectory` 기준:

| 필드 | 필수 | 설명 |
|------|------|------|
| `joint_names` | ✅ | 7개, 순서 고정 (`fr3_r_joint1..7` 또는 `fr3_l_joint1..7`) |
| `points[i].positions` | ✅ | 길이=7, [rad] |
| `points[i].velocities` | 선택 | 없으면 finite-difference로 자동 추정 |
| `points[i].accelerations` | 선택 | 없으면 0으로 처리 |
| `points[i].time_from_start` | ✅ | 음수 불가, strictly increasing |

검증 실패 시 Goal은 `REJECT`됩니다.

**취소(cancel)** 시: 마지막 명령 위치를 hold하고 `dq=0` 명령 유지.

---

## 7. Goal 전송 방법

### 7-1. CLI (R arm 예시)

```bash
ros2 action send_goal /fr3_r_arm_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory \
  "{
    trajectory: {
      joint_names: ['fr3_r_joint1','fr3_r_joint2','fr3_r_joint3',
                    'fr3_r_joint4','fr3_r_joint5','fr3_r_joint6','fr3_r_joint7'],
      points: [
        {positions: [0.0,-0.7,0.0,-2.3,0.0,1.5,0.7],
         velocities: [0,0,0,0,0,0,0],
         time_from_start: {sec: 0, nanosec: 0}},
        {positions: [0.1,-0.6,0.0,-2.2,0.0,1.6,0.8],
         velocities: [0,0,0,0,0,0,0],
         time_from_start: {sec: 2, nanosec: 0}}
      ]
    }
  }"
```

### 7-2. YAML 파일 기반 전송

```bash
# R arm
ros2 run trajectory_receiver trajectory_file_client.py \
  --file /home/prime/Dual_Arm_Hand_Imp_Ctrl_V1.0/ros2/trajectory_receiver/config/sample_trajectory.yaml

# L arm
ros2 run trajectory_receiver trajectory_file_client.py \
  --file /home/prime/Dual_Arm_Hand_Imp_Ctrl_V1.0/ros2/trajectory_receiver/config/l_arm_sample_trajectory.yaml

# R arm 웨이브
ros2 run trajectory_receiver trajectory_file_client.py \
  --file /home/prime/Dual_Arm_Hand_Imp_Ctrl_V1.0/ros2/trajectory_receiver/config/wave_trajectory.yaml

# L arm 웨이브
ros2 run trajectory_receiver trajectory_file_client.py \
  --file /home/prime/Dual_Arm_Hand_Imp_Ctrl_V1.0/ros2/trajectory_receiver/config/l_arm_wave_trajectory.yaml
```

YAML 형식:
```yaml
action_name: /fr3_r_arm_controller/follow_joint_trajectory
joint_names: [fr3_r_joint1, fr3_r_joint2, fr3_r_joint3,
              fr3_r_joint4, fr3_r_joint5, fr3_r_joint6, fr3_r_joint7]
points:
  - time_from_start: 0.0
    positions: [0.00, -0.70, 0.00, -2.30, 0.00, 1.50, 0.70]
    velocities: [0, 0, 0, 0, 0, 0, 0]
    accelerations: [0, 0, 0, 0, 0, 0, 0]  # optional
```

### 7-3. 테스트 클라이언트 노드

```bash
# R arm 테스트
ros2 run trajectory_receiver trajectory_test_client_node \
  --ros-args \
  -p action_name:=/fr3_r_arm_controller/follow_joint_trajectory \
  -p joint_names:="['fr3_r_joint1','fr3_r_joint2','fr3_r_joint3','fr3_r_joint4','fr3_r_joint5','fr3_r_joint6','fr3_r_joint7']" \
  -p target_positions:="[0.1,-0.6,0.0,-2.2,0.0,1.6,0.8]" \
  -p target_duration_sec:=2.0

# L arm 테스트
ros2 run trajectory_receiver trajectory_test_client_node \
  --ros-args \
  -p action_name:=/fr3_l_arm_controller/follow_joint_trajectory \
  -p joint_names:="['fr3_l_joint1','fr3_l_joint2','fr3_l_joint3','fr3_l_joint4','fr3_l_joint5','fr3_l_joint6','fr3_l_joint7']" \
  -p target_positions:="[-0.1,-0.6,0.0,-2.2,0.0,1.6,0.8]" \
  -p target_duration_sec:=2.0
```

---

## 8. SHM 타깃 로깅/플로팅

SHM에 실제로 써진 arm 타깃(`Arm_q_tar`, `Arm_dq_tar`)을 CSV로 저장:

```bash
# R arm (arm-index=0)
ros2 run trajectory_receiver shm_arm_target_logger \
  --csv /tmp/r_arm_target.csv --hz 1000 --duration 10.0 --arm-index 0

# L arm (arm-index=1)
ros2 run trajectory_receiver shm_arm_target_logger \
  --csv /tmp/l_arm_target.csv --hz 1000 --duration 10.0 --arm-index 1
```

CSV 컬럼:
- `sample`, `arm_index`, `t_rel_sec`, `t_abs_ns`
- `q1..q7` (`Arm_q_tar`)
- `dq1..dq7` (`Arm_dq_tar`)

플로팅:
```bash
ros2 run trajectory_receiver plot_arm_target_csv.py \
  --csv /tmp/r_arm_target.csv \
  --joints 1,2,3 \
  --traj-yaml /home/prime/Dual_Arm_Hand_Imp_Ctrl_V1.0/ros2/trajectory_receiver/config/sample_trajectory.yaml \
  --out /tmp/r_arm_plot.png \
  --show
```

---

## 9. SHM 레이아웃 (참고)

`shm.h` 정의 (`key=0x7951`):

```cpp
struct SHMmsgs {
  // Arm (2팔 × 7DOF)
  double Arm_q_pos  [Arm_Num][Arm_DOF];   // 현재 관절각 [rad]
  double Arm_q_tar  [Arm_Num][Arm_DOF];   // 목표 관절각  ← 이 패키지가 씀
  double Arm_dq_tar [Arm_Num][Arm_DOF];   // 목표 관절속도 ← 이 패키지가 씀
  double Arm_q_vel  [Arm_Num][Arm_DOF];   // 현재 관절속도
  double Arm_q_tq   [Arm_Num][Arm_DOF];   // 현재 관절토크
  // Hand (2손 × 16DOF)
  float  Hand_q_pos [Hand_Num][Hand_DOF]; // 현재 손 관절각
  float  Hand_q_tar [Hand_Num][Hand_DOF]; // 목표 손 관절각
  // ...
};
// Arm_Num=2, Arm_DOF=7, Hand_Num=2, Hand_DOF=16
// arm_index: 0=R, 1=L
```

---

## 10. 디렉터리 구조

```
trajectory_receiver/
├── CMakeLists.txt
├── package.xml
├── README.md
├── launch/
│   ├── dual_arm.launch.py          ← 양팔 동시 실행 (권장)
│   └── trajectory_receiver.launch.py  ← 단일 팔 실행
├── config/
│   ├── sample_trajectory.yaml          ← R arm 샘플
│   ├── wave_trajectory.yaml            ← R arm 웨이브
│   ├── l_arm_sample_trajectory.yaml    ← L arm 샘플
│   └── l_arm_wave_trajectory.yaml      ← L arm 웨이브
├── src/
│   ├── trajectory_receiver_node.cpp    ← 메인 노드 (arm_index 파라미터화)
│   ├── shm_arm_target_writer.hpp/.cpp  ← SHM 쓰기 (arm_index 전달)
│   ├── shm_arm_target_logger.cpp       ← SHM 로거 CLI
│   └── trajectory_test_client_node.cpp ← 테스트 클라이언트
└── tools/
    ├── trajectory_file_client.py       ← YAML → Action Goal 전송
    └── plot_arm_target_csv.py          ← CSV 플로팅
```
