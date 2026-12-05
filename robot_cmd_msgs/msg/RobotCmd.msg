# 명령 생성 노드 -> (안전 감시 노드) -> 로봇 제어 인터페이스 (/robot/cmd_raw)
# IDLE/HOLD 상태에서도 hold=true 로 30Hz 계속 발행한다 (로봇 워치독용 "현재 위치 유지").
# header.stamp 는 입력 /hand/state 의 stamp(카메라 프레임 획득 시각)를 그대로 전달한다 (종단 지연 측정).
std_msgs/Header header

bool hold                       # true: 움직이지 말고 현재 자세 유지 (IDLE/HOLD/통신 끊김 등)
geometry_msgs/Point target_xyz  # 목표 말단 위치 [m], 로봇 베이스 좌표계 (안전 노드의 작업 공간 검사용)
float64[] joint_positions       # 관절 목표 [rad], 길이 5 (joint1..joint5). hold=true 이면 비어 있을 수 있음
float32 gripper_cmd             # 0.0 = 열림, 1.0 = 닫힘
