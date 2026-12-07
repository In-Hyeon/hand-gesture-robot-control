# 팔 안전 제어

안전 모듈은 최종 `JointTrajectory`를 발행하는 팀 `bridge_node` 안에서 실행된다. 성수 님의 명령 노드가 IK, HOLD → MOVE 기준점 재설정과 기존 0.2초 입력 감시를 담당한다. `hand_teleop.safety`는 ROS 없이 실행된다.

| 상태 | 의미 | 다음 전이 |
| --- | --- | --- |
| `READY` | 조작 대기, 움직임 발행 차단 | 최신 관절 피드백과 새 활성화 요청 → `RUNNING` |
| `RUNNING` | 확인을 통과한 이동 명령만 발행 | 정상 조작 해제(IDLE) → `READY`. 수동 정지 또는 안전 조건 위반 → `STOPPED` |
| `STOPPED` | 정지 잠금, 첫 정지 사유 기록 | 유효한 입력·최신 관절 피드백·제어기 정지 확인 및 명시적인 RESET → `READY` |

`STOPPED`는 **추가 이동 발행이 차단된 소프트웨어 상태**다. RESET은 새 활성화 권한을 부여하지 않는다. 기존 제어기의 정지 확인이 오지 않거나 정지 발행이 실패하면 RESET을 거부한다. 발행 실패는 상태에 표시하며 STOP을 다시 요청할 수 있다.

## 설정과 판단 기준

- 브리지는 `robot_description` 파라미터 또는 로봇 상태 발행기의 `/robot_description` 토픽에서 전개된 URDF를 읽는다. 실제 관절 이름, 피드백 토픽, 제어기 토픽을 `hand_to_robot/config/params.yaml`에 맞춘다. 관절 위치·속도 한계는 URDF가 기준이다. 샘플 모델과 `config/safety_mock.json`의 값은 모의 제어기 전용이다.
- 완전한 관절 피드백의 최신성과 실제 관절 위치 범위를 확인한다. 같은 관절의 연속 피드백에서 `|Δ각도| > 최대 속도 × Δ시간 + 허용 오차`이면 `JOINT_JUMP`로 정지한다. `continuous` 관절은 ±π 래핑을 보정한다. 중복·역순 메시지는 피드백 만료 시간을 갱신하지 않는다. 샘플 기본 만료 시간은 0.5초다.
- IK에서 사용할 좌표와 발행할 관절 위치·속도의 유한값을 확인한다. 여러 점이 들어 있는 궤적은 모든 점을 검사한다. 실제 발행 직전에도 입력과 관절 피드백의 최신성 및 동작 상태를 재확인한다. 비정상 입력으로 정지했다면 유효한 새 입력 표본이 들어온 뒤 RESET할 수 있다.
- ROS 상태 토픽은 `/robot_safety/status`(`std_msgs/msg/String`의 JSON)이다. 상태, 최초 정지 사유·관련 관절, 단조 시계 기준 감지 시각, 관절 피드백 유효 여부와 정지 발행 결과를 제공한다. ROS 로그에도 최초 정지 사유가 남는다.

## 팀 브리지에서 안전 제어

브리지를 시작하면 로봇 모델 로딩 중에도 정지 서비스를 호출할 수 있다. 이때 서비스는 즉시 움직임을 잠그고 정지 명령 전송이 보류됐다고 응답한다. 관절 피드백이 준비되면 자세 유지 명령을 보내며, 이후 정지 해제와 새 활성화가 필요하다.

- `bridge_node`는 `/robot/cmd_raw`의 관절 목표를 안전 모듈로 확인한 다음 `JointTrajectory`를 발행한다. 관절 피드백, 이동 발행과 안전 서비스는 한 스레드에서 처리한다.
- `/hand/state`와 `/robot/cmd_raw`는 각각 원본 카메라 프레임 시각을 기준으로 0.2초 동안 감시한다. 새 프레임의 HOLD가 이어지면 대기한다. 손 상태가 끊기면 `HAND_INPUT_TIMEOUT`, 손 상태는 계속 오는데 명령이 끊기거나 같은 프레임만 반복되면 `COMMAND_INPUT_TIMEOUT`으로 정지한다.
- MOVE/HEIGHT 명령은 같은 시각의 손 프레임을 확인한 뒤에만 보낸다. 명령이 손 프레임보다 먼저 도착하면 최신 명령 하나만 보관한다. IDLE보다 앞선 활성화 요청이 뒤늦게 도착해도 조종은 재개되지 않는다.
- 한 점으로 보내는 관절 위치 궤적은 현재 측정 각도에서 목표까지의 각도 차가 `URDF 최대 속도 × time_from_start_s`를 넘으면 발행 전에 정지한다. 이 검사는 목표에 필요한 평균 속도를 확인한다. 실제 순간 속도와 제동 거리는 제어기 및 실물 시험에서 측정한다.
- 이동 중 HOLD 또는 STOP이 들어오면 최신 관절 위치를 0속도 끝점으로 보낸다. 정상 HOLD는 한 번만 궤적을 교체하며, STOP은 새 이동을 잠근다. 관절 피드백이 유실되면 이동을 차단하고 정지 명령 실패를 상태에 남긴다. 유효한 관절 위치가 들어오면 자세 유지 명령을 다시 시도한다. 이미 제어기에 전달된 궤적의 반응과 정지 시간은 실제 제어기에서 확인해야 한다.
- 정지 해제에는 유효한 양쪽 입력과 자세 유지 명령 뒤 연속된 관절 피드백이 필요하다. 피드백 유효 시간이 지나면 정지 관찰을 다시 시작한다. 시뮬레이터 시계가 역행하면 새 시각의 관절 피드백으로 자세 유지를 다시 요청한다. 샤카, 조종 시작 버튼(`/hand/activate`), 미리보기 `a` 키로 손 인식 활성화에 성공하면 인식 노드가 `/hand/activated`를 보낸다. 안전 상태가 조종 대기일 때 이 이벤트로 조종을 시작한다.

```bash
# Jazzy 환경 및 colcon 빌드 후, 로봇 모델과 관절 피드백이 있는 시뮬레이션
ros2 launch hand_to_robot hand_to_robot.launch.py fake:=false robot:=true
# 별도 터미널, 같은 ROS 도메인
python3 -m hand_teleop.safety_panel --ros-args -p hand_start:=true
```

안전 패널의 정지는 `/robot_safety/stop`, 정지 해제는 `/robot_safety/reset`을 호출한다. 시뮬레이션에서 활성화 전 `/robot_description`과 최신 `/joint_states`가 들어오고, 팔 컨트롤러가 지정한 궤적 토픽을 구독하는지 확인한다.

## 안전 제어 패널과 모의 실행

ROS 2 Jazzy 환경을 불러온 뒤 별도 터미널에서 실행한다. 모의 제어기는 실물 컨트롤러에 연결되지 않는 `/safety_mock/output`에만 이동·정지 명령을 낸다.

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=176 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
python3 -m tools.mock_safety_controller
```

```bash
# 별도 터미널. GUI에는 Tk(우분투의 python3-tk)와 디스플레이가 필요하다.
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=176 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
python3 -m hand_teleop.safety_panel
```

```bash
# 동일한 ROS 도메인의 별도 터미널에서 GUI 없이도 정지·리셋할 수 있다.
ros2 service call /safety_mock/activate std_srvs/srv/Trigger '{}'
ros2 topic pub --once /safety_mock/command sensor_msgs/msg/JointState \
  '{header: auto, name: [joint1, joint2], velocity: [0.1, 0.1]}'
ros2 service call /robot_safety/stop std_srvs/srv/Trigger '{}'
ros2 service call /robot_safety/reset std_srvs/srv/Trigger '{}'
```

관절 속도를 직접 보내는 모의 모드에서는 마지막 0이 아닌 명령 이후 0.2초 동안 새 명령이 없으면 0속도를 보내고 잠근다. 이 경우 먼저 새 시각이 붙은 유효한 명령(예를 들어 두 관절 모두 0속도)을 보내고 RESET한 뒤 다시 활성화한다.

팀 통합 화면에서 **스페이스바는 정지 전용**이다. 정지 해제 뒤에는 **클러치 제스처** 또는 **조종 시작** 버튼으로 다시 조종을 시작한다. 미리보기의 `a`는 조종 시작과 같은 활성화이고, Space와 `x`는 손 인식을 해제하고 안전 정지를 요청한다. 패널에 포커스가 있을 때는 빨간 **정지** 버튼과 스페이스바가 같은 ROS 서비스를 호출한다. ROS 서비스를 통한 정지는 손 검출 여부와 관계없이 동작한다.

### 카메라 손 상태를 모의 제어기에 연결

팀 브리지와 별도로 같은 `ROS_DOMAIN_ID`의 `/hand/state`를 모의 제어기에 직접 연결할 수 있다. 기본 모의 실행 대신 메시지 패키지를 빌드하고 아래 옵션으로 실행한다.

```bash
# 저장소 루트, Ubuntu 24.04 / ROS 2 Jazzy
source /opt/ros/jazzy/setup.bash
colcon build --base-paths hand_teleop_msgs --packages-select hand_teleop_msgs
source install/setup.bash
export ROS_DOMAIN_ID=176 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
python3 -m tools.mock_safety_controller --ros-args -p input_source:=hand_state
```

카메라가 열리고 인식용 `.venv-ros`와 모델이 준비되어 있다면, 다른 터미널에서 같은 ROS 환경을 불러오고 `.venv-ros/bin/python -m hand_teleop.ros_node --ros-args -p mode_when_tracking:=move`로 실행한다. 인식 상태 메시지가 들어오면 `/safety_mock/activate`를 호출하고, 손을 보여준 뒤 `/hand/activate`를 호출한다. 두 서비스 모두 `std_srvs/srv/Trigger`를 사용한다. `ros2 topic echo /safety_mock/output`에서 손 이동 시 `MOVE`, 정상 `HOLD` 또는 `IDLE` 전환 시 0속도 `HOLD`, 수동 STOP이나 0.2초 메시지 단절 시 0속도 `HALT`를 확인할 수 있다.

모의 제어기는 `HOLD → MOVE/HEIGHT`에서 손 기준점을 새로 잡는다. 손 좌표를 두 모의 관절의 작은 속도 변화로 표시하므로 실제 IK나 로봇 컨트롤러에는 연결되지 않는다. RESET 이후에도 모의 활성화 서비스를 다시 호출하기 전까지 이동은 차단된다. 단절 시험 뒤에는 손 상태 스트림을 먼저 복구해야 RESET이 성공한다.

### Windows 웹캠으로 Gazebo 팔 조작

`tools/windows_camera_relay.py`와 `tools/stdin_hand_camera.py`의 사용 범위는 Windows·WSL 개인 개발 및 시연으로 한정한다. 팀 실험에서는 기본 인식 노드를 팀 설정(2프레임·0.1초)으로 직접 실행한다. 중계 도구는 손 인식 유예를 6프레임·0.3초로 실행하고, 인식부 내부의 `ros_node.open_camera`와 `tracker.MODEL`을 실행 중 교체하므로 인식부 구현이 바뀌면 동작하지 않을 수 있다.

Ubuntu 24.04에서 Jazzy용 Gazebo Harmonic과 ROS 브리지를 준비한다. 처음 실행할 때는 위의 `colcon build`로 `hand_teleop_msgs`도 빌드한다. 아래 명령은 모두 팀 저장소 루트에서 실행한다.

```bash
sudo apt-get install ros-jazzy-ros-gz-sim ros-jazzy-ros-gz-bridge
bash tools/run_gazebo_safety_demo.sh
```

PowerShell에서 Windows Python으로 다음 명령을 실행한다. Windows Python은 `cv2`를 사용하며, WSL은 Jazzy용 `.venv-ros`와 `models/hand_landmarker.task`를 사용한다. 인식 환경이 다른 폴더에 있으면 `--vision-root <폴더>`를 지정한다. 영상은 Windows와 WSL 사이의 로컬 파이프로 전달한다.

```powershell
python -m tools.windows_camera_relay
```

웹캠 창에 영상이 안정적으로 들어오면 아래 안전 패널을 연다. 카메라에 한 손을 보여준 상태로 초록색 **조종 시작**을 클릭하고 손을 옆으로 움직인다. 이 버튼은 같은 클릭으로 손 인식과 모의 제어기를 순서대로 활성화한다. 빨간색 **정지** 버튼 또는 패널에 포커스가 있을 때의 스페이스바로 정지할 수 있다. Ubuntu에서 한글 글꼴이 없다면 `sudo apt-get install fonts-nanum`으로 설치할 수 있다.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=188 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
python3 -m hand_teleop.safety_panel --ros-args -p gazebo_demo:=true
```

정지 뒤에는 연결을 복구하고 **정지 해제**를 누른 다음 손을 보여주고 **조종 시작**을 클릭한다. Gazebo가 측정한 관절 속도가 정지 기준 이내이고 관절 피드백과 손 상태 메시지가 최신일 때 정지 해제를 허용한다. 손이 시야에서 사라져 인식만 해제되면 손을 다시 보여주고 **조종 시작**을 클릭한다. Gazebo 브리지는 시계와 관절 피드백을 ROS로, 안전 검사를 마친 두 관절의 속도를 Gazebo로 전송한다. 이 2축 모델의 측정값은 데모 결과로 기록하고, 팀 로봇 모델은 별도로 검증한다.

Windows 중계는 초당 최대 24프레임을 전달한다. 인식이 잠깐 끊기면 최대 6프레임 및 0.3초 이내에서 HOLD가 유지된다. 같은 손이 직전 위치 근처에 다시 잡히면 새 기준점으로 이동을 이어간다. 손이 오래 사라지거나 조작 손의 좌우 라벨을 다시 확인할 수 없으면 **조종 시작**이 다시 필요하다. `/hand/state` 메시지 자체가 끊겼을 때는 0.2초 통신 타임아웃이 적용된다.

웹캠 없이 검증하려면 새 시뮬레이션을 `bash tools/run_gazebo_safety_demo.sh --headless`로 시작하고 같은 ROS 환경에서 아래 명령을 실행한다. 테스트는 관절 이동, HOLD, STOP 후 이동 차단, RESET과 재활성화, `/hand/state` 단절을 Gazebo 관절 피드백으로 확인한다.

```bash
python3 -B -m tools.check_gazebo_safety
```

## 테스트와 출처

`python3 -B -m unittest discover -s tests -v`로 단위 테스트를 실행한다. Jazzy 환경을 불러오고 위와 같이 ROS 도메인을 분리한 상태에서 같은 명령을 실행하면 ROS 모의 통합 테스트를 포함한다. 정지 지연은 동일 호스트에서 STOP 서비스 요청 직전부터 모의 제어기의 0속도 발행 직전까지 단조 시계로 재고, 20회 중앙값·95백분위·최댓값을 출력한다. 이 값은 실제 팔의 정지 시간이나 거리가 아니다. 실제 하드웨어는 검증 대상에 포함되지 않았다. 소프트웨어 STOP과 물리적 비상정지는 별도의 안전 수단이다.

ROS 테스트는 `/clock`을 제어해 시계 역행 시 정지, 복구 전 RESET 거부, 이전 시각의 명령 차단을 검증한다. 정지 지연과 관절 피드백 만료는 이 테스트에서도 단조 시계로 측정한다. 위의 `hand_teleop_msgs` 설치 환경을 불러오면 `/hand/state` 연결 테스트도 실행된다.

`p_silmu` 커밋 `c82375b`의 입력 유효성·타임아웃·정지 잠금과 차동 IK의 유한값·관절 경계 검사, 액션 취소 테스트를 참고했다. 본 모듈에서 ROS 연동 경계와 상태 전이는 팀 인터페이스에 맞춰 구성했다. [원본 코드 및 테스트](https://github.com/j0300526-cmyk/p_silmu/tree/c82375b15f62c4354bb4b29a125eb8e985dd4e0b)
