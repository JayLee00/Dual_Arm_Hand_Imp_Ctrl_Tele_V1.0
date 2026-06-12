# trajectory_raw_logger

`FollowJointTrajectory` 액션 Goal을 수신해서, **파싱/보간 없이** 들어온 메시지 필드를 그대로 텍스트 파일로 기록하는 ROS 2 진단 패키지입니다.  
**R arm + L arm 두 채널을 동시에 모니터링**합니다.

---

## 1. 역할

- MoveIt 또는 외부 클라이언트가 보낸 Raw Goal 을 그대로 파일에 저장
- 보간/SHM 쓰기 없이 Goal 수신 즉시 `SUCCESSFUL` 반환 → **비파괴 디버깅 목적**
- `trajectory_receiver` 와 독립적으로 동작 (action server 하나로 대체)

---

## 2. 빌드

```bash
cd /home/prime/Dual_Arm_Hand_Imp_Ctrl_V1.0/ros2
colcon build --packages-select trajectory_raw_logger
source install/setup.bash
```

---

## 3. 실행

### 3-1. 양팔 동시 로깅 (권장)

```bash
source /opt/ros/humble/setup.bash
source /home/prime/Dual_Arm_Hand_Imp_Ctrl_V1.0/ros2/install/setup.bash

export ROS_DOMAIN_ID=9
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp

ros2 launch trajectory_raw_logger trajectory_raw_logger.launch.py
```

기본 로그 경로:
- R arm: `/tmp/trajectory_raw_r.log`
- L arm: `/tmp/trajectory_raw_l.log`

커스텀 경로/action name 지정:
```bash
ros2 launch trajectory_raw_logger trajectory_raw_logger.launch.py \
  r_action_name:=/fr3_r_arm_controller/follow_joint_trajectory \
  r_log_path:=/tmp/traj_r_$(date +%Y%m%d).log \
  l_action_name:=/fr3_l_arm_controller/follow_joint_trajectory \
  l_log_path:=/tmp/traj_l_$(date +%Y%m%d).log \
  append:=true
```

### 3-2. 단일 팔 실행

```bash
ros2 run trajectory_raw_logger trajectory_raw_logger_node \
  --ros-args \
  -p action_name:=/fr3_r_arm_controller/follow_joint_trajectory \
  -p log_path:=/tmp/traj_raw_r.log \
  -p append:=true
```

---

## 4. 파라미터

| 파라미터 | 기본값 | 설명 |
|---------|--------|------|
| `action_name` | `/fr3_r_arm_controller/follow_joint_trajectory` | 모니터링할 action 이름 |
| `log_path` | `/tmp/trajectory_raw_r.log` | 로그 파일 경로 |
| `append` | `true` | `true`=이어 쓰기, `false`=매 Goal마다 덮어쓰기 |

---

## 5. 테스트 — Goal 전송

```bash
# trajectory_receiver 패키지의 테스트 클라이언트 사용
ros2 run trajectory_receiver trajectory_test_client_node \
  --ros-args \
  -p action_name:=/fr3_r_arm_controller/follow_joint_trajectory \
  -p joint_names:="['fr3_r_joint1','fr3_r_joint2','fr3_r_joint3','fr3_r_joint4','fr3_r_joint5','fr3_r_joint6','fr3_r_joint7']"

# 또는 YAML 파일로
ros2 run trajectory_receiver trajectory_file_client.py \
  --file /home/prime/Dual_Arm_Hand_Imp_Ctrl_V1.0/ros2/trajectory_receiver/config/sample_trajectory.yaml
```

---

## 6. 로그 확인

```bash
# R arm 최근 로그
tail -n 120 /tmp/trajectory_raw_r.log

# L arm 최근 로그
tail -n 120 /tmp/trajectory_raw_l.log
```

로그 형식 예시:
```
============================================================
received_at_ros_time: 1748234567.123456789
goal_id: 550e8400-e29b-41d4-a716-446655440000
trajectory.header.stamp: 0.000000000
trajectory.header.frame_id: 
trajectory.joint_names: [fr3_r_joint1, fr3_r_joint2, ..., fr3_r_joint7]
trajectory.points.size: 2
point[0].positions: [0.00000000, -0.70000000, 0.00000000, -2.30000000, 0.00000000, 1.50000000, 0.70000000]
point[0].velocities: [0.00000000, ...]
point[0].accelerations: []
point[0].effort: []
point[0].time_from_start: 0.000000000
point[1].positions: [0.10000000, -0.60000000, ...]
point[1].time_from_start: 2.000000000
path_tolerance.size: 0
goal_tolerance.size: 0
goal_time_tolerance: 0.000000000
```

---

## 7. 디렉터리 구조

```
trajectory_raw_logger/
├── CMakeLists.txt
├── package.xml
├── README.md
├── launch/
│   └── trajectory_raw_logger.launch.py   ← R+L 양팔 동시 로깅
└── src/
    └── trajectory_raw_logger_node.cpp
```
