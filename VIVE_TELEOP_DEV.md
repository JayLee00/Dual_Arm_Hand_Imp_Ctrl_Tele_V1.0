# Vive 텔레옵 개발 기록 (vive_teleop)

Franka FR3 양팔 + Vive Tracker 6DOF delta 텔레옵 연동 개발 내역입니다.  
송신측(Vive PC) 스펙은 [`TELEOP_INTERFACE.md`](TELEOP_INTERFACE.md) 참고.

---

## 1. 전체 구조

```text
[Vive Tracker R/L]
        ↓
[vive_teleop_delta]          ← Vive PC (ROS2 publish)
        ↓  /teleop/delta/right|left  (std_msgs/String JSON, ~100Hz)
[vive_teleop_node R/L]       ← 제어 PC (이 패키지)
  read  SHM Arm_q_pos, Arm_c_pos (O_T_EE)
  write SHM Arm_q_tar, Arm_dq_tar
        ↓
[Dual_Arm_Hand_Imp_Ctrl_V1_0]  franka_arm.cpp (1 kHz 관절 임피던스)
```

| SHM 인덱스 | 팔 | delta 토픽 |
|-----------|-----|------------|
| 0 | R (Right) | `/teleop/delta/right` |
| 1 | L (Left) | `/teleop/delta/left` |

**SHM key:** `0x7951` (`inc/shm.h`)

**동시 실행 금지:** `trajectory_receiver`와 `vive_teleop` — 둘 다 `Arm_q_tar`에 씀.

---

## 2. 제어 수학 (수신측)

### 2.1 engage 기준 누적 delta (cumulative)

트래커(`vive_teleop_delta`)와 수신 노드가 **같은 의미**를 씀:

1. `engaged==false` → `pos`/`rot` ≈ 0, 로봇 **hold**
2. engage **상승엣지** → 그 순간 EE pose `T_ee0` 캡처 (SHM `Arm_c_pos` / `O_T_EE`)
3. 매 JSON 메시지:
   ```text
   T_desired = T_ee0 × T( pos×scale, rot×scale )
   ```
4. `abs_pos` / `abs_quat`은 **사용하지 않음** (절대 pose 제어 아님)

`pos`/`rot`은 **engage 이후 누적값** (프레임당 증분 아님). 동일 자세에서 값이 반복됨.

### 2.2 delta_mode

| 모드 | 식 | 용도 |
|------|-----|------|
| **`cumulative`** (기본) | `T_desired = T_ee0 × T(δ)` | `vive_teleop_delta` 송신과 일치 **필수** |
| `incremental` | `T_desired = T_prev × T(δ)` | 프레임별 증분 delta 전용. 누적 송신과 함께 쓰면 **발산** |

확인:
```bash
ros2 param get /vive_teleop_node_r delta_mode   # → cumulative
```

---

## 3. 튜닝 (`teleop_settings.py`)

**경로:** `ros2/vive_teleop/teleop_settings.py`  
**C++ 재빌드 불필요.** 저장 후 launch 재시작.

| 변수 | 설명 | 현재(예시) |
|------|------|-----------|
| `TELEOP_SCALE` | 위치·회전 공통 배율 | `0.3` |
| `POS_SCALE` | 위치 추가 배율 | `1.0` |
| `ROT_SCALE` | 회전 추가 배율 | `1.0` |
| `DELTA_MODE` | `cumulative` 유지 | `cumulative` |
| `DELTA_DEADBAND` | 동일 delta 판정 (스케일 적용 후) | `1e-6` |
| `IK_SOLVE_ITERS` | delta 1회 변경당 IK 내부 반복 | `24` |
| `CONTROL_HZ` | SHM 목표 갱신 주기 | `500` |

```bash
ros2 launch vive_teleop dual_vive_teleop.launch.py
# 로그: teleop_scale=0.3 delta_mode=cumulative ...
```

일회성 override: `ros2 launch vive_teleop dual_vive_teleop.launch.py teleop_scale:=0.05`

---

## 4. 실행 순서

```bash
# 1) C++ 메인 (SHM + Franka + Hand)
sudo ./build/test/Dual_Arm_Hand_Imp_Ctrl_V1_0

# 2) Vive PC: vive_teleop_delta

# 3) 제어 PC: 텔레옵 노드
export ROS_DOMAIN_ID=9
source ros2/install/setup.bash
ros2 launch vive_teleop dual_vive_teleop.launch.py

# (선택) R/L state vs target 모니터
ros2 launch vive_teleop arm_state_monitor.launch.py
```

---

## 5. 패키지 / 주요 파일

```text
ros2/vive_teleop/
├── teleop_settings.py          # 튜닝 (스케일, delta_mode, deadband …)
├── launch/
│   ├── dual_vive_teleop.launch.py
│   └── arm_state_monitor.launch.py
├── src/
│   ├── vive_teleop_node.cpp    # delta → IK → SHM Arm_q_tar
│   ├── shm_bridge.cpp
│   └── arm_state_monitor.cpp   # 터미널 R/L q / q_tar 모니터
└── include/vive_teleop/
    ├── delta_json_parser.hpp
    └── pose_utils.hpp            # SE(3) 유틸, poseErrorBody

inc/shm.h, src/shm.cpp            # sync_arm_targets_from_state, sync_hand_targets_from_position
src/franka_arm.cpp                # 토크 제어 진입 시 Arm_q_tar ← current q
```

---

## 6. 해결한 이슈들

### 6.1 libfranka / Pinocchio 로드 실패
- 원인: `/usr/local/libfranka` vs 번들 `build/libfranka` 충돌
- 조치: RPATH + `env-hooks/vive_teleop_library_path.sh.in`

### 6.2 URDF 로드 실패
- `RobotModel`은 파일 경로가 아닌 **XML 문자열** 필요 → `loadUrdfXml()` 추가
- `VIVE_TELEOP_PROJECT_ROOT` 매크로로 URDF 경로 고정

### 6.3 JSON 파싱 실패
- `"engaged": true` 콜론 뒤 공백 미처리 → `delta_json_parser.hpp` 수정

### 6.4 cumulative delta + incremental 수신 → 발산
- 원인: 누적 delta를 매 메시지 `desired *= T(δ)` 로 재적분
- 조치: `delta_mode=cumulative` → `desired = T_ee0 × T(δ)` 매번 재설정

### 6.5 SHM target 점프
- **Arm:** `franka_arm.cpp` 토크 제어 진입 전 `Arm_q_tar ← current q` (기존)
- **Hand:** `sync_hand_targets_from_position()` 추가 (EtherCAT 첫 피드백 후)

---

## 7. ★ target 발산 수정 (IK 래치) — 핵심

### 증상
- 트래커·ROS delta **고정**인데 `Arm_q_tar`만 **계속 drift**
- 트래커를 살짝 움직인 뒤 멈추면 target이 점점 발산

### 원인
1. **500Hz마다 IK 재실행** — Cartesian `T_desired`는 고정인데 `q_tar = q + IK_step`을 매 틱 반복 → 관절 target만 계속 밀림
2. **오차·Jacobian 프레임 불일치** — 위치 오차(base) vs `zeroJacobian` / 회전(EE) 혼용 → 오차가 0으로 안 줄어듦
3. **실제 `O_T_EE` vs URDF 모델** — 오차는 실기 FK, Jacobian은 모델 FK

### 수정 (2025-06)
| 조치 | 내용 |
|------|------|
| **delta latch** | 스케일된 delta가 `DELTA_DEADBAND` 이내면 **동일**로 간주 → IK **재실행 안 함** |
| **IK 트리거** | **delta가 바뀔 때만** IK (engage 상승엣지 포함) |
| **latched `q_tar`** | delta 고정 시 마지막 `Arm_q_tar` **유지** (`dq_tar=0`) |
| **body Jacobian** | `bodyJacobian` + `poseErrorBody` (EE 프레임 6D 오차) |
| **모델 FK** | IK 내부는 `franka::Model::pose()` 기준으로 일관 |
| **내부 반복** | delta 1회 변경당 `IK_SOLVE_ITERS`회 수렴 시도 후 latch |

```text
[이전] 500Hz: 매 틱 IK → q_tar 계속 갱신 → 발산
[이후] delta 변경 시에만 IK → q_tar latch → delta 고정이면 target 고정
```

**이 수정이 “트래커 멈췄는데 target만 도는” 현상을 막은 핵심입니다.**

---

## 8. 모니터링

```bash
ros2 launch vive_teleop arm_state_monitor.launch.py
# 또는
ros2 run vive_teleop arm_state_monitor 10
```

- `Arm_q_pos` = state, `Arm_q_tar` = target (R/L, J1–J7)
- 발산 디버그: delta 고정 시 **target 열이 멈추는지** 확인

---

## 9. 미구현 / 후속

| 항목 | 설명 |
|------|------|
| **`R_align`** | 트래커 로컬 축 ↔ EE 축 정렬 (`TELEOP_INTERFACE.md` §5). 미구현 시 방향 어긋남 |
| Vive↔Franka 베이스 ±45° | 각 팔 `O` 프레임에 이미 포함. `R_align`과 별개 |
| LPF | 송신측(`vive_teleop_delta`) 권장 |
| `fastdds_lan_only.xml` | LAN 화이트리스트, 워크스페이스 외부 설정 |
| 디버그 토픽 | `T_desired`, pose err publish (선택) |

---

## 10. 빌드

```bash
# 메인 (libfranka)
cmake -S . -B build && cmake --build build -j$(nproc)

# ROS2
cd ros2 && source /opt/ros/humble/setup.bash
colcon build --packages-select vive_teleop
source install/setup.bash
```

IK 수정 반영 후에는 **반드시** `colcon build` + launch 재시작.

---

## 11. 관련 문서

| 파일 | 내용 |
|------|------|
| [`TELEOP_INTERFACE.md`](TELEOP_INTERFACE.md) | Vive PC → 제어 PC 송신 스펙 |
| [`ros2/vive_teleop/README.md`](ros2/vive_teleop/README.md) | 패키지 요약·빌드 |
| [`README.md`](README.md) | Dual Arm Hand 통합 프로젝트 |
