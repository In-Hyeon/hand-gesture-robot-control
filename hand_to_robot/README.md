# hand_to_robot — 명령 생성 노드

`/hand/state`(`hand_teleop_msgs/HandState`) → `/robot/cmd_raw`(`robot_cmd_msgs/RobotCmd`) → `bridge_node`(SafetyGate) → `JointTrajectory`.
명령 노드는 클러치 기준 상대 매핑과 위치 전용 해석 IK를 담당한다.

> 로봇 모델은 omx_f URDF 기준값이다(Gazebo/실물 `/joint_states` 대조 전). 컨트롤러 토픽·그리퍼는 로봇 구성 확정 후 반영한다.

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
| (추가) 가장자리 이동(조이스틱식, 시험 중) | 화면을 좌우 절반으로 나눠 조작 손은 활성화한 쪽 절반을 쓴다. 손이 그 절반의 가장자리(화면 끝·가운데 경계선·위·아래) `edge_band`(0.10) 띠 안에 있으면 들어간 깊이에 비례해 그 방향으로 계속 이동(최고 `edge_speed` 0.15 m/s = `max_speed`). 목표가 작업 공간 끝에 닿으면 그 축은 멈춤. `edge_speed: 0` 이면 끔 |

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

# (C) 시뮬레이션 로봇과 연결 (/joint_states, /robot_description, 팔 제어기 필요, 브리지 실행). 기본 구성은 OMX-AI
ros2 launch hand_to_robot hand_to_robot.launch.py fake:=false robot:=true
ros2 launch hand_to_robot hand_to_robot.launch.py fake:=false robot:=true variant:=omx_f   # 비 AI 구성
```
가짜 인식 노드와 실제 인식 노드를 같이 켜면 둘 다 `/hand/state` 로 발행해서 섞인다. (B)에서는 `fake:=false`.

ROS 없이 확인: `cd hand_to_robot && python3 -m unittest discover -s test -v`, `python3 tools/offline_sim.py`

브리지 정지·재시작과 안전 패널 사용법은 [안전 제어 문서](../docs/safety.md#팀-브리지에서-안전-제어)를 참조한다.

## 상태 (`/hand_to_robot/state`)
`WAIT_JOINT_STATE`(로봇 현재 자세 모름) / `TIMEOUT`(0.2초 끊김) / `IDLE` / `HOLD` / `GRIPPER_LOCK` / `TRACKING`

## 로봇 모델 (omx_f URDF 기준)
`core/kinematics.py` 의 기본값은 `open_manipulator_description` 의 omx_f URDF 에서 가져왔다.
| 항목 | 값 | 출처 |
|---|---|---|
| joint1(yaw) 축 위치 | x = -0.01125 m | `omx_f_arm.urdf.xacro` |
| 어깨(joint2) 높이 | 0.034 + 0.0635 = 0.0975 m | 〃 |
| 어깨 → 팔꿈치 | 길이 0.12052 m, 영점에서 수평 위 69.86° | joint3 origin (0.0415, 0, 0.11315) |
| 팔꿈치 → 손목 | 0.162 m (영점에서 수평) | joint4 origin |
| 손목 → end_effector_link | 0.0287 + 0.09193 = 0.12063 m (y 1.6mm 는 무시) | joint5, end_effector_joint |
| 합계 도달 거리 | 0.403 m | 제품 사양(약 400mm)과 일치 |
| 부호/오프셋 | y축 +회전은 링크를 숙인다 → sign -1, offset (+69.86°, -69.86°, 0) | URDF 체인으로 검증 (`UrdfModelTest`) |
| 말단 기울기 | 수직 하향 (-π/2). 팀 규칙 | |
| 관절 한계 | joint2 [-1.868, 1.658], joint3 [-1.571, 1.675] rad | 서보 위치 한계(틱)에서 **추정** (ID 11~15 → joint1~5, 2048틱 = 0 rad 가정) |

검증: 무작위 자세 FK 가 URDF 체인과 최대 1.6mm(무시한 y 오프셋) 이내로 일치하고, IK 결과를 URDF 체인으로 다시 계산하면 말단이 목표에 닿고 정확히 수직 하향이다. **Gazebo/실물의 `/joint_states` 로는 아직 대조하지 않았다.**

## 작업 공간 (수직 하향 기준)
`ws_min = (0.10, -0.10, 0.02)`, `ws_max = (0.20, 0.10, 0.12)`, `home = (0.16, 0, 0.10)` — 이 영역 전체(24×24×24 격자)가 도달 가능하다.
수직 하향이면 높이가 올라갈수록 도달 가능한 x 범위가 줄어든다(y=0 기준 x 최대: z=0.02 → 0.266 m, z=0.10 → 0.241 m, z=0.20 → 0.160 m, z=0.30 → 도달 불가). 물체는 이 영역 안에 놓아야 한다.

## 아직 확인해야 할 임시값
| 항목 | 현재값 | 확인 방법 |
|---|---|---|
| 로봇 구성 | **OMX-AI = omx_f_follower_ai** (팀 확인). 6관절 arm_controller(`gripper_joint_1` 포함), 입력 토픽 `/leader/joint_trajectory` (launch 파일 분석 기준, 이 구성의 시뮬레이션은 아직 실행 전). omx_f(비 AI)는 5관절 `/arm_controller/joint_trajectory` + 별도 `gripper_controller` 액션 | `omx_f_follower_ai_gazebo.launch.py` 로 `ros2 control list_controllers`, `ros2 topic list` 확인 |
| 그리퍼 열림/닫힘 값 | `gripper_open`/`gripper_close` = 1.0/0.0 (ROBOTIS `omx_f.srdf` open=1·close=0, Gazebo 손 조작으로 확인 12/9) | 실물에서 열림·닫힘 방향과 쥐는 힘 확인 (물체 없이 먼저) |
| 사용자 축 → 로봇 축 | 사용자 오른쪽 = 로봇 -y, 위 = +x | 실제 배치. 반대면 `rotation` 부호 변경 |
| 배율 | xy 0.5 m, z 0.4 m (영상 너비 1.0 당) | 연동하며 조정 (요청: gain_xy 는 크게 낮추지 않기) |
| 그리퍼 잠금 | 0.6 s | 시뮬레이션에서 답답하면 줄인다 |

## 검증 상태
- 단위 테스트 36개 (ROS 없이, URDF 체인 FK 대조·브리지 궤적 생성 포함): 팀 규칙(0.2초, confidence 미사용, HOLD→MOVE 기준점 재설정, 모드 전환, 그리퍼 잠금, 속도·작업 공간 제한)
- 가짜 시나리오 24초 연속 시험: 작업 공간·속도 제한 위반 없음 (`tools/offline_sim.png`)
- ROS 2 Jazzy에서 세 패키지를 빌드하고 `command_node → bridge_node → joint_trajectory_controller`를 5축 모의 하드웨어(`mock_components/GenericSystem`)에 연결했다. 합성 손 입력으로 관절 이동, HOLD, 수동 정지, RESET 후 새 활성화까지 확인했다. 브리지의 ROS 회귀 테스트는 빌드 환경을 불러온 뒤 저장소 루트에서 `python3 -m unittest discover -s tests -p test_bridge_integration.py -v`로 실행한다.
- 그리퍼: OMX-AI 는 궤적에 포함되므로 브리지가 6번째 값으로 보낸다(그리퍼 전환 중 HOLD 여도 전송). 열림/닫힘 값은 미설정. omx_f 의 그리퍼 액션은 미구현
- 후속 작업: 팀 모델의 실제 로봇/Gazebo 연동

## 알려진 한계
- 6자유도 자세 제어 없음(위치만, 말단 기울기 고정). joint5(roll)는 0 고정
- 작업 공간 클램프로 목표가 가려진 뒤 손을 되돌리면, 기준점 대비 오프셋이 남아 반응이 늦게 느껴질 수 있다
