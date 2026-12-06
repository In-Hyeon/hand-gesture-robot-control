# 팔 안전 제어

안전 모듈은 기존 IK 노드 안에서 실행된다. `/hand/state`의 0.2초 통신 감시, HOLD 처리와 기준점 재설정은 기존 제어부가 담당한다. `hand_teleop.safety`는 ROS 없이 실행되며 로봇별 STOP 동작은 제어기가 전달한다.

| 상태 | 의미 | 다음 전이 |
| --- | --- | --- |
| `READY` | 조작 대기, 움직임 발행 차단 | 최신 관절 피드백과 새 활성화 요청 → `RUNNING` |
| `RUNNING` | 확인을 통과한 이동 명령만 발행 | 수동 정지 또는 안전 조건 위반 → `STOPPED` |
| `STOPPED` | 정지 잠금, 첫 정지 사유 기록 | 유효한 입력·최신 관절 피드백·제어기 정지 확인 및 명시적인 RESET → `READY` |

`STOPPED`는 **추가 이동 발행이 차단된 소프트웨어 상태**다. RESET은 새 활성화 권한을 부여하지 않는다. 기존 제어기의 정지 확인이 오지 않거나 정지 발행이 실패하면 RESET을 거부한다. 발행 실패는 상태에 표시하며 STOP을 다시 요청할 수 있다.

## 설정과 판단 기준

- 실제 로봇은 팀 IK에 이미 전달된 전개된 `robot_description`(URDF)을 `SafetyConfig.from_file()`에 넘긴다. 설정 파일은 제어할 관절 이름, 피드백 만료 시간, 급변 판정 허용 오차와 선택적인 속도 상한을 지정한다. 대상 관절의 위치·속도 한계는 URDF가 기준이며 설정값은 속도 상한을 낮출 수 있다. 샘플 모델과 `config/safety_mock.json`의 값은 모의 제어기 전용이다.
- 완전한 관절 피드백의 최신성과 실제 관절 위치 범위를 확인한다. 같은 관절의 연속 피드백에서 `|Δ각도| > 최대 속도 × Δ시간 + 허용 오차`이면 `JOINT_JUMP`로 정지한다. `continuous` 관절은 ±π 래핑을 보정한다. 중복·역순 메시지는 피드백 만료 시간을 갱신하지 않는다. 샘플 기본 만료 시간은 0.5초다.
- IK에서 사용할 좌표와 발행할 관절 위치·속도의 유한값을 확인한다. 여러 점이 들어 있는 궤적은 모든 점을 검사한다. 실제 발행 직전에도 입력과 관절 피드백의 최신성 및 동작 상태를 재확인한다. 비정상 입력으로 정지했다면 유효한 새 입력 표본이 들어온 뒤 RESET할 수 있다.
- ROS 상태 토픽은 `/robot_safety/status`(`std_msgs/msg/String`의 JSON)이다. 상태, 최초 정지 사유·관련 관절, 단조 시계 기준 감지 시각, 관절 피드백 유효 여부와 정지 발행 결과를 제공한다. ROS 로그에도 최초 정지 사유가 남는다.

## 기존 IK 노드 연결 예제

기존 IK 노드에 아래 컴포넌트를 붙인다. `request_backend_halt`, `backend_halt_confirmed`, `hand_watchdog_is_fresh`, `send_checked_points`는 팀 제어기에 맞추는 연결 메서드다. 아래 코드는 연결 위치의 예시다.

```python
from hand_teleop.safety import JointCommand, SafetyConfig, SafetyGate
from hand_teleop.safety_ros import SafetyROS

# 기존 IK 노드의 초기화
limits = SafetyConfig.from_file(robot_description, safety_config_path)
self.safety_gate = SafetyGate(
    limits, self.request_backend_halt, self.backend_halt_confirmed,
    hand_input_ready=self.hand_watchdog_is_fresh,
)
self.safety_ros = SafetyROS(self, self.safety_gate)

# 기존 /joint_states 구독 콜백 안에서 관절 피드백 전달
self.safety_ros.observe_joint_state(joint_state_msg)

# 기존 0.2초 손 입력 타임아웃이 만료될 때 호출
self.safety_gate.stop("HAND_INPUT_TIMEOUT")

# RESET 이후의 새 작업자 활성화 이벤트가 들어왔을 때만 호출
accepted = self.safety_gate.activate()

# 손이 검출된 새 표본이라면 STOPPED에서도 좌표가 회복됐는지 확인한다.
valid_to_move = hand_detected and self.safety_gate.check_input((hand_x, hand_y))
# IDLE/HOLD 처리와 기준점 갱신은 기존 IK가 담당한다.
if valid_to_move and mode in (HandState.MODE_MOVE, HandState.MODE_HEIGHT):
    # 기존 IK와 경로 계산을 사용한다. 발행 위치를 submit으로 감싼다.
    points = [JointCommand(positions=point) for point in joint_positions_by_name]
    self.safety_gate.submit(points, self.send_checked_points)
```

- 모든 안전 서비스·피드백·이동 발행 콜백을 같은 직렬 실행 경로에 둔다. ROS에서는 단일 스레드 executor 또는 동일한 `MutuallyExclusiveCallbackGroup`을 사용한다. `submit()`의 콜백은 전달받은 검증 값으로 실제 명령을 구성하고, 다른 경로에서 이동을 발행하지 않는다. STOP 콜백은 실행 중인 긴 IK 콜백을 선점할 수 없으므로 실제 IK 연결 뒤 부하를 걸어 정지 요청 지연을 다시 측정한다.
- 속도 스트리밍은 해당 제어기가 정의한 0속도·정지 명령을 발행한다. 궤적 액션은 진행 중인 goal을 취소하고, STOP 전에 전송되어 뒤늦게 승인된 goal도 취소한다. 취소 응답만으로 RESET을 허용하기 전에 종료·유지 상태를 확인한다. 원본의 [`ActionSlot`](https://github.com/j0300526-cmyk/p_silmu/blob/c82375b15f62c4354bb4b29a125eb8e985dd4e0b/src/omx_project/omx_teleop/omx_teleop/action_slot.py)은 이 비동기 순서의 참고 구현이다.
- RESET 전에 남아 있던 `MOVE`를 활성화 이벤트로 사용하지 않는다. 명시적 활성화가 성공한 이후의 입력만 이동 계산에 사용한다. 입력이 끊겼던 경우에도 기존 조작부의 새 활성화 조건과 기준점 설정을 적용한다. 안전 모듈은 정상 HOLD를 고장으로 취급하지 않는다.
- `hand_watchdog_is_fresh`에는 기존 0.2초 통신 감시의 현재 결과를 연결한다. 제어기가 정지해 있어도 최근에 유효한 손 메시지가 도착했는지 조회할 수 있어야 한다. HOLD/IDLE이라도 메시지 스트림이 정상이라면 통신은 유효하다. 콜백을 연결하지 않은 상태에서 `HAND_INPUT_TIMEOUT`으로 정지하면 RESET은 거부된다.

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

팀 통합 화면에서 **스페이스바는 정지 전용**이다. 정지 해제 뒤에는 **클러치 제스처** 또는 **조종 시작** 버튼으로만 조종을 다시 시작한다. 패널에 포커스가 있을 때 빨간 **정지** 버튼과 스페이스바는 같은 ROS 서비스에 연결된다. **정지 해제** 버튼에 포커스가 있어도 스페이스바는 정지를 요청한다. 기존 손 인식 미리보기의 스페이스바 활성화 키는 인식부에서 별도로 변경한다. ROS 서비스를 통한 정지는 손 검출 여부와 관계없이 동작한다.

### 카메라 손 상태를 모의 제어기에 연결

팀 IK가 준비되기 전, 같은 `ROS_DOMAIN_ID`의 `/hand/state`를 모의 제어기에 직접 연결할 수 있다. 기본 모의 실행 대신 메시지 패키지를 빌드하고 아래 옵션으로 실행한다.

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

정지 뒤에는 연결을 복구하고 **정지 해제**를 누른 다음 손을 보여주고 **조종 시작**을 클릭한다. Gazebo가 측정한 관절 속도가 정지 기준 이내이고 관절 피드백과 손 상태 메시지가 최신일 때 정지 해제를 허용한다. 손이 시야에서 사라져 인식만 해제되면 손을 다시 보여주고 **조종 시작**을 클릭한다. 브리지는 Gazebo 시계와 관절 피드백을 ROS로, 안전 검사를 마친 두 관절의 속도를 Gazebo로 전송한다. 이 모델의 관절은 데모용이며 팀 IK 통합과 실물 검증은 별도로 진행한다.

Windows 중계는 초당 최대 24프레임을 전달한다. 인식이 잠깐 끊기면 최대 6프레임 및 0.3초 이내에서 HOLD가 유지된다. 같은 손이 직전 위치 근처에 다시 잡히면 새 기준점으로 이동을 이어간다. 손이 오래 사라지거나 조작 손의 좌우 라벨을 다시 확인할 수 없으면 **조종 시작**이 다시 필요하다. `/hand/state` 메시지 자체가 끊겼을 때는 0.2초 통신 타임아웃이 적용된다.

웹캠 없이 검증하려면 새 시뮬레이션을 `bash tools/run_gazebo_safety_demo.sh --headless`로 시작하고 같은 ROS 환경에서 아래 명령을 실행한다. 테스트는 관절 이동, HOLD, STOP 후 이동 차단, RESET과 재활성화, `/hand/state` 단절을 Gazebo 관절 피드백으로 확인한다.

```bash
python3 -B -m tools.check_gazebo_safety
```

## 테스트와 출처

`python3 -B -m unittest discover -s tests -v`로 단위 테스트를 실행한다. Jazzy 환경을 불러오고 위와 같이 ROS 도메인을 분리한 상태에서 같은 명령을 실행하면 ROS 모의 통합 테스트를 포함한다. 정지 지연은 동일 호스트에서 STOP 서비스 요청 직전부터 모의 제어기의 0속도 발행 직전까지 단조 시계로 재고, 20회 중앙값·95백분위·최댓값을 출력한다. 이 값은 실제 팔의 정지 시간이나 거리가 아니다. 실제 하드웨어는 검증 대상에 포함되지 않았다. 소프트웨어 STOP과 물리적 비상정지는 별도의 안전 수단이다.

ROS 테스트는 `/clock`을 제어해 시계 역행 시 정지, 복구 전 RESET 거부, 이전 시각의 명령 차단을 검증한다. 정지 지연과 관절 피드백 만료는 이 테스트에서도 단조 시계로 측정한다. 위의 `hand_teleop_msgs` 설치 환경을 불러오면 `/hand/state` 연결 테스트도 실행된다.

`p_silmu` 커밋 `c82375b`의 입력 유효성·타임아웃·정지 잠금과 차동 IK의 유한값·관절 경계 검사, 액션 취소 테스트를 참고했다. 본 모듈에서 ROS 연동 경계와 상태 전이는 팀 인터페이스에 맞춰 구성했다. [원본 코드 및 테스트](https://github.com/j0300526-cmyk/p_silmu/tree/c82375b15f62c4354bb4b29a125eb8e985dd4e0b)
