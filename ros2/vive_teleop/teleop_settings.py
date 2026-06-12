"""
텔레옵 튜닝 — 이 파일만 수정하면 됩니다 (C++ 재빌드 불필요).

저역통과 필터(LPF)는 delta를 publish하는 쪽(vive_teleop_delta)에서 적용하는 것을 권장합니다.
"""

# 트래커 대비 로봇 이동 비율 (0.01 = 1%, 0.2 = 20%, 1.0 = 1:1)
TELEOP_SCALE = 0.3

# vive_teleop_delta 의 pos/rot 는 engage 이후 누적값 → "cumulative" 유지
DELTA_MODE = 'cumulative'

# 동일 delta 반복 시 IK 재실행 방지 [m / rad] (스케일 적용 후 값 기준)
DELTA_DEADBAND = 1e-6

# delta 1회 변경당 IK 내부 반복 횟수
IK_SOLVE_ITERS = 24

# 위치/회전 추가 배율 (보통 1.0 유지)
POS_SCALE = 1.0
ROT_SCALE = 1.0

# SHM 목표 갱신 주기 [Hz]
CONTROL_HZ = 500.0

# 토픽 (변경 불필요 시 그대로)
R_DELTA_TOPIC = '/teleop/delta/right'
L_DELTA_TOPIC = '/teleop/delta/left'
