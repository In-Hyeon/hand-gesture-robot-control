# hand_to_robot — 명령 생성 노드

`/hand/state`(`hand_teleop_msgs/HandState`) → `/robot/cmd_raw`(`robot_cmd_msgs/RobotCmd`) → `bridge_node`(SafetyGate) → `JointTrajectory`.
명령 노드는 클러치 기준 상대 매핑과 위치 전용 해석 IK를 담당한다.

> 로봇 모델(링크 길이·관절 부호·오프셋·한계)과 컨트롤러 토픽은 **임시값**이다. 시뮬레이션 연동하면서 교체한다.

## 팀 규칙 반영 (hand_teleop_msgs/README.md v0.1.2)
| 규칙 | 구현 |
|---|---|
| 입력 끊김 0.2초 = 인식부 고장 | `timeout_s: 0.2`. 끊기면 `TIMEOUT`(hold), 복구되면 MOVE 진입 때 기준점 재설정 |
| `confidence`는 정지 판단에 쓰지 않는다 | 필드를 읽지 않음 (`HandInput` 에 없음) |
| IDLE/HOLD → MOVE/HEIGHT, MOVE ↔ HEIGHT 에서 (손 x,y, 로봇 위치)를 새 기준점으로 | `generator.py` 의 latch. 짧은 끊김 유예(`hand_detected=false` + HOLD) 뒤 MOVE 복귀도 같은 경로 |
| `hand_detected=false` 의 x,y 는 쓰지 않는다 | MOVE/HEIGHT 여도 `hand_detected=false` 면 HOLD 로 처리 |
| IDLE/HOLD 에서도 현재 위치 유지 명령을 30Hz 로 계속 발행 | `RobotCmd.hold=true` 로 매 틱 발행 |
| HEIGHT: y 변화량만, x 무시 | 구현 + 테스트 |
| 그리퍼는 목표 상태를 모드와 상관없이 따름 (HOLD 중 값은 인식부가 고정) | 그대로 사용. 전환 직후 `gripper_lock_s`(0.6) 동안 위치 고정, 해제 후 기준점 재설정 |
| x,y 는 좌우 반전하지 않은 원본, 두 축 모두 영상 너비로 정규화 | `mirror_x: true` 로 사용자 시점으로 뒤집어 사용. `gain_xy` 단위 = m / 영상 너비 |
| `header.stamp` = 카메라 프레임 획득 시각 | 출력 `RobotCmd.header.stamp` 에 그대로 전달 (종단 지연 = 로봇 반응 시각 - stamp) |
| QoS Reliable, KeepLast(1) | 구독 QoS 동일 |

## 빌드와 실행
```bash
# ~/ros2_ws/src 에 세 패키지를 연결 (hand_teleop_msgs 는 기존 그대로)
cd ~/ros2_ws/src
ln -s <저장소 경로>/hand_teleop_msgs <저장소 경로>/robot_cmd_msgs <저장소 경로>/hand_to_robot .
cd ~/ros2_ws && colcon build --packages-select hand_teleop_msgs robot_cmd_msgs hand_to_robot
source install/setup.bash

# (A) 인식 노드 없이: 가짜 /hand/state 로 시험 (로봇 없음)
ros2 launch hand_to_robot hand_to_robot.launch.py
ros2 topic echo /hand_to_robot/state
ros2 topic echo /robot/cmd_raw --field target_xyz

# (B) 실제 인식 노드와 연동
.venv-ros/bin/python -m hand_teleop.ros_node --ros-args -p mode_when_tracking:=move
ros2 launch hand_to_robot hand_to_robot.launch.py fake:=false

# (C) 시뮬레이션 로봇과 연결 (/joint_states, /robot_description, 팔 제어기 필요)
ros2 launch hand_to_robot hand_to_robot.launch.py fake:=false robot:=true
```
가짜 인식 노드와 실제 인식 노드를 같이 켜면 둘 다 `/hand/state` 로 발행해서 섞인다. (B)에서는 `fake:=false`.

ROS 없이 확인: `cd hand_to_robot && python3 -m unittest discover -s test -v`, `python3 tools/offline_sim.py`

브리지 정지·재시작과 안전 패널 사용법은 [안전 제어 문서](../docs/safety.md#팀-브리지에서-안전-제어)를 참조한다.

## 상태 (`/hand_to_robot/state`)
`WAIT_JOINT_STATE`(로봇 현재 자세 모름) / `TIMEOUT`(0.2초 끊김) / `IDLE` / `HOLD` / `GRIPPER_LOCK` / `TRACKING`

## 가정 사항 (연동하면서 교체)
| 항목 | 임시값 | 바꿀 곳 | 확인 방법 |
|---|---|---|---|
| 링크 길이, 베이스 높이 | 0.130 / 0.124 / 0.126 / 0.077 m | `params.yaml: arm.*` | URDF |
| 관절 부호·오프셋, 한계 | +1 / 0 / ±3.14 | `arm.sign`, `arm.offset`, `kinematics.py: ArmModel.limits` | RViz 에서 관절 방향·영점 비교 |
| 관절 이름, 베이스 프레임 | joint1~5, base_link | `joint_names`, `frame_id` | `ros2 topic echo /joint_states` |
| 컨트롤러 토픽 | `/arm_controller/joint_trajectory` | bridge 파라미터 | 컨트롤러 설정 |
| 사용자 축 → 로봇 축 | 사용자 오른쪽 = 로봇 -y, 위 = +x | `rotation` | 로봇 배치. 방향이 반대면 부호를 바꾼다 |
| 배율 | xy 0.5 m, z 0.4 m (영상 너비 1.0 당) | `gain_xy`, `gain_z` | 연동하며 조정 |
| 작업 공간 | x 0.10~0.30, y ±0.20, z 0.03~0.30 m | `ws_min`, `ws_max` | 로봇 도달 범위, 안전 노드와 합의 |
| 말단 기울기 | 수평 0 rad | `arm.tool_pitch` | 시연 시나리오 |
| 그리퍼 잠금 | 0.6 s | `gripper_lock_s` | 시뮬레이션에서 답답하면 줄인다 |

## 검증 상태
- 단위 테스트 24개 (ROS 없이): 팀 규칙(0.2초, confidence 미사용, HOLD→MOVE 기준점 재설정, 모드 전환, 그리퍼 잠금, 속도·작업 공간 제한)
- 가짜 시나리오 24초 연속 시험: 작업 공간·속도 제한 위반 없음 (`tools/offline_sim.png`)
- ROS 2 Jazzy에서 세 패키지를 빌드하고 `command_node → bridge_node → joint_trajectory_controller`를 5축 모의 하드웨어(`mock_components/GenericSystem`)에 연결했다. 합성 손 입력으로 관절 이동, HOLD, 수동 정지, RESET 후 새 활성화까지 확인했다. 브리지의 ROS 회귀 테스트는 빌드 환경을 불러온 뒤 저장소 루트에서 `python3 -m unittest discover -s tests -p test_bridge_integration.py -v`로 실행한다.
- 후속 작업: 브리지의 그리퍼 구동, 팀 모델의 실제 로봇/Gazebo 연동

## 알려진 한계
- 6자유도 자세 제어 없음(위치만, 말단 기울기 고정)
- 임시 링크 길이에서는 홈 자세의 팔꿈치가 크게 접힌다 → 실제 모델 반영 후 홈/기울기 재선정
- 작업 공간 클램프로 목표가 가려진 뒤 손을 되돌리면, 기준점 대비 오프셋이 남아 반응이 늦게 느껴질 수 있다
