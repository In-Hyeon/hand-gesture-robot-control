# hand-gesture-robot-control
손동작 인식 기반 로봇 매니퓰레이터 제어 시스템 (KETI 멘토링 AI P-실무프로젝트)
Robot manipulator control system driven by real-time hand gesture recognition (KETI-mentored AI P-Project)

웹캠 하나로 손 위치와 손가락 동작을 인식해 소형 로봇팔(ROBOTIS OMX-AI, 5자유도 + 그리퍼)의 끝단 이동과 집게를 제어한다.
목표는 저가 웹캠으로도 안정적으로 조작할 수 있게 만드는 것이다.

## 시스템 구조
```
웹캠 → 손 추적(MediaPipe 랜드마크 21개) → 떨림 필터 → /hand/state ─┬→ 명령 생성(IK) → 로봇 제어 인터페이스 → OMX-AI
        └──────────── 인식부 (ROS 2 노드) ────────────┘          └─ 안전 감시          (시뮬레이션: Gazebo)
```
- 인식부와 제어부는 **`/hand/state` 메시지 하나로만 연결한다.** 이 형식만 맞추면 두 파트를 따로 개발하고 테스트할 수 있다.
- 조작은 클러치 방식이다. 활성화 제스처를 취한 순간의 손 위치를 기준으로, 손을 움직인 만큼 로봇이 움직인다(상대 매핑).
- 단일 웹캠은 깊이를 알 수 없으므로 화면 좌우·상하는 로봇 평면 이동, 높이는 높이 모드에서만 조절한다.
- 판단이 애매하면 정지한다. 손을 놓치거나 신뢰도가 떨어지면 일시정지하고, 다시 움직이려면 클러치 제스처나 버튼이 필요하다. 조작 중 1~2프레임 짧게 놓친 것은 위치를 고정(HOLD)하고 같은 손이 다시 잡히면 이어서 움직인다.

## 저장소 구성
```
hand_teleop_msgs/        /hand/state 메시지 정의 (ROS 2 패키지)
  msg/HandState.msg        필드 정의
  README.md                인식부·제어부 역할 분담, 좌표 규칙, 모드 전이
hand_teleop/             인식부 Python 코드
  tracker.py               손 좌표 모듈 (ROS 없는 순수 Python)
  filters.py               떨림 필터: 이동평균, 데드존, One Euro, 상태 인지형 (같은 입력에 바꿔 끼우는 구조)
  camera.py                웹캠 열기 (노드와 도구가 같은 설정 사용)
  clutch.py                재개 보호: 손 소실·튐 뒤에는 활성화 전까지 조작 모드를 내지 않음, 짧은 끊김 유예
  ros_node.py              인식 노드: 웹캠 → tracker → 필터 → /hand/state 발행
  preview_ui.py            미리보기 창 화면 구성 (카메라 1.5배 + 상태 패널: mode, 그리퍼·pinch, 명령 손 제스처, 손 속도)
  control_app.py           통합 조작 창: 로봇 연결(또는 Gazebo) → 준비 자세 → 제어 켜기 + 카메라·상태·팔 자세·STOP/RESET/START (./run_control.sh)
  control_settings.py      조작 창 설정(웹캠, 속도·배율, 모터 게인): 기본값은 params.yaml·launch, 저장은 data/control_settings.json
  arm_view.py, icons.py    조작 창의 팔 자세 그림(/joint_states), 아이콘
  gesture/                 제스처 판별 (양손 방식: 명령 손 제스처 → mode·활성화·정지, 조작 손 pinch → gripper)
tests/                     제스처 판별 테스트 (ROS·웹캠 불필요, python -m pytest -q tests)
tools/
  check_env.py             웹캠 + MediaPipe 동작과 FPS 점검
  capture.py               필터 비교 화면, 원본 좌표 CSV 녹화 (ROS 없이)
  gesture_preview.py       제스처 + 재개 보호 미리보기 (ROS 없이, 노드와 같은 순서). Windows에서도 동작
  evaluate_trials.py       평가 시행 결과(*_trials.csv) → 활성화·정지 실패율, 그리퍼·높이 성공률, 오작동률 (참여자 평균 ± 95% CI), 처리 속도(FPS·손 인식·제스처 판별 ms)
  compare_filters.py       녹화 CSV로 필터·파라미터 오프라인 비교 (빠른 떨림 감소율, 지연, 5mm 반영률, 추종 오차)
  pinch_check.py           그리퍼 pinch 진단: 자세별(정면·손목 꺾음·옆으로 돌림·이동) 단계 안내에 따라 랜드마크 좌표를 녹화(영상 저장 안 함)
  mp_smoothing_check.py    MediaPipe VIDEO 모드와 IMAGE 모드의 정지 떨림 비교 (내부 보정 여부 확인)
  setup_ros_jazzy.sh       ROS 2 Jazzy, rosbag2, .venv-ros, MediaPipe 모델 설치
models/                  MediaPipe 모델 (설치 스크립트가 받음, git 제외)
```

| 구분 | 사용 |
|---|---|
| 언어 | Python 3 (인식부), ROS 2 IDL (`.msg`), Bash (설치) |
| 라이브러리 | MediaPipe 1.2 (Tasks API `HandLandmarker`), OpenCV 4.11, NumPy 1.26, rclpy |
| 환경 | Ubuntu 24.04, ROS 2 Jazzy |

## 핵심 설계
**`/hand/state` (`hand_teleop_msgs/msg/HandState`, v0.1.2)**
| 필드 | 뜻 |
|---|---|
| `header.stamp` | 카메라 프레임을 얻은 시각 (종단 지연 측정 기준) |
| `hand_detected`, `handedness`, `confidence` | 손 유무, 왼손/오른손, MediaPipe 신뢰도 |
| `x`, `y` | 떨림 필터를 거친 손 기준점. **두 축 모두 영상 너비로 정규화** |
| `mode` | IDLE / MOVE / HEIGHT / HOLD (클러치 상태, 인식부가 결정) |
| `gripper` | OPEN / CLOSE (목표 상태) |

손이 없어도 프레임마다 발행한다. 그래서 메시지가 0.2초 끊기면 "손 없음"이 아니라 "인식부 이상"으로 판단할 수 있다.
자세한 내용은 [`hand_teleop_msgs/README.md`](hand_teleop_msgs/README.md).

**손 좌표 모듈 (`hand_teleop/tracker.py`)**
- 위치 기준점은 손목, 검지 MCP, 새끼 MCP 세 점의 평균이다. 손가락을 움직여도 위치가 덜 흔들린다.
- 손이 여러 개 보이면 추적하던 손과 좌우가 같고 가장 가까운 손을 고른다. 처음에는 신뢰도가 가장 높은 손을 고른다.
- 좌우 라벨은 MediaPipe 값을 그대로 쓴다. 반전하지 않은 영상을 넣으면 실제 손과 맞는다(실측 확인).
- 손 좌표와 필터 코어는 ROS 없이 동작하고, `rclpy`는 노드 파일에서만 import한다. ROS 없이도 테스트할 수 있게 하려는 것이다.

**떨림 필터 (`hand_teleop/filters.py`)**
- 모든 필터가 `update(t, x, y) -> (x, y)`, `reset()` 형태라서 같은 녹화 입력에 바꿔 끼워 비교할 수 있다.
- `ma`(이동평균): 최근 N프레임 평균. `deadzone`: 반경 안의 움직임은 무시하고, 벗어나면 경계까지만 따라간다(출력이 튀지 않음). `oneeuro`: 느릴 때 강하게, 빠를 때 약하게 거른다(x, y에 같은 차단 주파수를 써서 궤적 모양 유지). `stateaware`(상태 인지형): One Euro를 기본으로, 손이 멈춰 있으면(속도 < `speed_th`가 `hold_s` 동안) 정지용 beta로 강하게, 움직이면 바로 이동용 beta로 빠르게 거른다. 두 상태가 같은 내부 상태를 이어 써서 전환 때 출력이 튀지 않는다.
- 손을 놓치면 필터를 초기화한다. 한 프레임에 `max_jump`보다 멀리 튀면 다른 손으로 넘어간 것으로 보고 그 프레임을 `IDLE`로 낸다(제어부가 기준점을 새로 잡아 로봇이 튀지 않음).
- 노드 기본값(`stateaware`, `oneeuro`)은 `tools/compare_filters.py` 비교 결과로 정했다(녹화 1회, 노트북 웹캠). 다른 조명·참여자 녹화로 다시 확인한다.

**재개 보호 (`hand_teleop/clutch.py`)**
- 노드는 시작할 때, 그리고 손을 유예보다 길게 놓치거나 위치가 튀면 "해제" 상태가 된다. 해제 상태에서는 손이 다시 보여도 `IDLE`이다(안전 규칙 "재개는 클러치 또는 버튼으로만").
- 짧은 끊김 유예: 조작 중 손을 2프레임·0.1초 이하로 놓치면 `hand_detected=false` + `HOLD`로 기다리고, 활성화한 손이 놓친 위치 근처에서 다시 잡히면 그대로 재개한다.
- 조작 중에는 활성화한 손만 추적한다. 직전 위치 근처의 손을 이어서 추적한다(좌우 라벨은 두 손이 같이 보이면 흔들려서 위치를 먼저 봄). 근처에 손이 없으면 먼 손은 받지 않고 손 소실(유예)로 본다. 반대 손만 보여도 손 소실이다.
- 손이 보일 때 활성화해야 다시 조작 모드가 나간다. 활성화 제스처가 붙기 전까지는 `/hand/activate` 서비스(`std_srvs/srv/Trigger`)를 쓴다.

**양손 방식 (클러치)**
- 한 손(명령 손)으로 활성화 제스처를 0.5초 유지하면 **다른 손(조작 손)**을 고정하고 조작을 시작한다. 활성화 뒤 명령 손은 내려도 되고, 정지도 명령 손 제스처로 한다. 조작 손은 위치만 맡는다.
  - 활성화 순간 조작 손의 손모양이 바뀌지 않아 기준점이 흔들리지 않고, 조작 손이 우연히 활성화 제스처처럼 보여도 클러치가 걸리지 않는다.
- 조작 손과 명령 손은 좌우 라벨이 아니라 **위치**로 구분한다. 두 손이 보이면 같은 라벨을 받는 프레임이 있기 때문이다(실측 약 6%).
- **두 손이 겹치거나 교차하면 정지한다.** 이번 프레임의 손이 조작 손 직전 위치와 명령 손 직전 위치 중 어느 쪽에 더 가까운지 0.03(약 19px) 이상 차이 나지 않으면 구분할 수 없다고 보고 **HOLD로 최대 3초 기다리며 좌우 라벨로 조작 손을 다시 확인**한다. 위치로는 재개하지 않는다(짧은 끊김 유예 사이 두 손이 서로를 지나가면 명령 손으로 재개되므로). 조작 손 좌우 라벨을 가진 손이 하나뿐이고, 다른 손과 떨어져 있고, 겹치기 전 명령 손 자리보다 조작 손 자리에 더 가까운 상태가 5프레임 연속이면 재개(HOLD → MOVE), 3초 안에 확인되지 않으면 IDLE(다시 활성화). 조작 손만 사라지고 명령 손이 보일 때는 같은 겹침 대기로 기다린다(가려짐이나 빠른 움직임 중 순간 손실도 같은 방식으로 같은 손을 확인해 재개, 단 이 경우 대기는 `lost_wait_s` 1.2초). 단 직전 위치가 화면 가장자리(0.08) 안이면 화면 밖으로 나간 것으로 보고 일반 손 소실로 처리한다(다시 들어와도 자동 재개 안 됨). 활성화 때 조작 손 좌우는 최근 10프레임 라벨 다수결로 정하고, 두 손이 같은 좌우로 잡히면 활성화하지 않는다. 교차했다 원래 자리로 돌아오면 재개되고, 교차한 채 멈추면 해제된다. 두 손이 떨어져 있을 때 MediaPipe 좌우 라벨은 거의 맞다(두 손 녹화 1622프레임에서 둘 다 뒤바뀐 프레임 0). 두 손이 가까워도 각자 제자리면 정지하지 않는다.
- 해제 상태에서는 조작 손이 정해지지 않는다(활성화할 때 정해진다).
- 버튼: 활성화 뒤 명령 손은 자유로우므로 Space(정지)는 명령 손으로 누른다. 실물 시험에서는 진행자가 로봇 전원 옆에서 대기한다.
- 제스처 판별 쪽에서 쓰는 것 (`ros_node.HandStateNode`):
  - `self.tracker.hands`: 이번 프레임에 잡힌 손 전체(원본 랜드마크 포함). `self.tracker.others`: 그중 조작 손이 아닌 손
  - `self.activate(hand)`: `hand`를 조작 손으로 고정하고 무장한다. 명령 손이 활성화 제스처를 하면 다른 손을 넘긴다. `step()` 사이(발행 뒤)에 부른다
  - `self.guard.disarm("stop gesture")`: 정지 제스처
  - 손 소실·튐·겹침 처리는 `ResumeGuard`와 `tracker` 한 곳에만 있다. 제스처 쪽에 따로 두지 않는다

**제스처 판별 (`hand_teleop/gesture/`)**
- 명령 손(조작 손이 아닌 손)은 활성화·정지·높이, 조작 손은 위치와 그리퍼(엄지·검지 pinch)를 맡는다. 조작 손의 다른 손모양(주먹·손바닥 등)은 아무 일 없다.

| 제스처 | 대기(IDLE) | 조작 중 |
|---|---|---|
| 샤카 0.5초 (엄지·새끼만 펴기) | 두 손이 보일 때 **샤카가 아닌 손을 조작 손으로 활성화** | **정지** (`guard.disarm`). 0.5초 확정 전에도 `HOLD` |
| V자 | - | 하는 동안 `HEIGHT`, 5프레임 연속 V자가 아니면(내려도) `MOVE` |
| **조작 손** 엄지·검지 모으기 / 벌리기 (pinch) | - | 그리퍼 `CLOSE` / `OPEN` (닫기 5프레임, 열기 12프레임 연속일 때만). 바뀌는 중에는 `HOLD`(위치 고정). 짧게 톡 붙이면(5프레임 미만) 안 잡히니 잡는 동안 붙인 채로 유지 |

- 샤카로 전환한 뒤에는 손을 풀었다가 다시 해야 다음 전환이 된다(활성화 직후 샤카를 계속 쥐고 있으면 `HOLD`, 풀면 `MOVE`).
- `ResumeGuard`가 `HOLD`·`IDLE`이면 제스처와 상관없이 그 값이고, 그동안 `gripper`는 직전 값으로 고정된다.
- 판별은 규칙 기반(손가락 관절 각도)이고, 랜드마크 x만 뒤집어 판별한다(규칙을 거울 영상으로 만들었기 때문). `/hand/state`의 x·y는 그대로다.
- 그리퍼 pinch는 원준 님 저장소(p_silmu)의 `hand_features`·`DwellHysteresis`와 같은 식이다: 엄지끝~검지끝 거리 / 손목~중지 뿌리 거리가 0.22 미만이면 `CLOSE`, 0.30 초과면 `OPEN`, 그 사이는 직전 값 유지. 확정은 5프레임 연속. 명령 손 pinch(`gripper_hand:=command`)일 때만 V자·샤카 중과 그만둔 뒤 0.7초(`pinch_settle_s`)는 그리퍼를 바꾸지 않는다.
- 그리퍼 기본은 조작 손 pinch(팀 합의로 명령 손에서 옮김). 명령 손 pinch로 되돌리려면 `-p gripper_hand:=command`, 명령 손 주먹/손바닥은 `-p gripper_gesture:=fist_palm` (역할표 `team_bridge.default_roles()`).
- 재시작은 샤카 또는 `/hand/activate`("조종 시작" 버튼), Space는 정지 전용(12/5 결정).
- 제어부: 그리퍼가 바뀌는 중·정지 후보(샤카 0.5초 전)에는 `HOLD`가 나가고, 확정되면 `HOLD → MOVE`라 기준점을 다시 잡으면 된다.
- 테스트: `python -m pytest -q tests` (ROS·웹캠 없이 가짜 손으로 양손 시나리오)

## 설치와 실행 (Ubuntu 24.04)
```bash
# 1. ROS 2 Jazzy, rosbag2, .venv-ros(rclpy + MediaPipe), 모델 설치
bash tools/setup_ros_jazzy.sh

# 2. 메시지 패키지 빌드
source /opt/ros/jazzy/setup.bash
colcon build --packages-select hand_teleop_msgs
source install/setup.bash

# 통합 조작 창 (실물·Gazebo 모두, 노드·bringup을 창에서 켜고 끔. 영상은 저장하지 않음)
.venv-ros/bin/pip install customtkinter==6.0.0   # 처음 한 번
./run_control.sh                  # 카메라: 창의 설정에서 고르거나 ./run_control.sh -p cam:=4

# 3. 인식 노드 실행 (Ctrl+C로 종료하면 평균 FPS 출력)
.venv-ros/bin/python -m hand_teleop.ros_node
# 제스처 없이 제어부 연동 시험: 활성화 후 손이 보이면 mode=MOVE로 발행
.venv-ros/bin/python -m hand_teleop.ros_node --ros-args -p gestures:=false -p mode_when_tracking:=move
ros2 service call /hand/activate std_srvs/srv/Trigger   # 손을 보인 상태에서 활성화 (손을 놓치면 다시 호출)
# 시뮬레이션에서 매번 활성화하기 번거로우면 (실물에서는 쓰지 않음)
.venv-ros/bin/python -m hand_teleop.ros_node --ros-args -p gestures:=false -p mode_when_tracking:=move -p auto_resume:=true

# 4. 다른 터미널에서 확인
ros2 topic echo /hand/state
```

노드 파라미터
| 파라미터 | 기본값 | 뜻 |
|---|---|---|
| `cam`, `width`, `height`, `fps` | 0, 640, 480, 30 | 웹캠 번호와 요청 해상도·FPS (실제 적용값은 시작 로그에 출력) |
| `min_confidence` | 0.5 | MediaPipe 손 검출·존재·추적 임계값. 이보다 낮으면 손 없음(`IDLE`) |
| `gestures` | true | 제스처 판별(양손 방식)로 mode·gripper를 정한다. false면 아래 `mode_when_tracking` 임시 동작, gripper는 항상 OPEN |
| `gripper_gesture` | pinch | 그리퍼 제스처. pinch = 엄지·검지 모으기/벌리기, fist_palm = 명령 손 주먹/손바닥 |
| `gripper_hand` | control | pinch를 볼 손. control = 조작 손, command = 명령 손(이전 방식) |
| `pinch_close`, `pinch_open` | 0.22, 0.30 | pinch 비율(엄지끝~검지끝 / 손목~중지 뿌리)이 이보다 작으면 CLOSE, 크면 OPEN |
| `pinch_open_frames` | 12 | 그리퍼 열기(CLOSE → OPEN) 확정 프레임 수(닫기는 5). 붙인 채 손목을 꺾거나 돌리면 검지 끝 랜드마크가 잠깐 튀어 열리는 것을 막는다. 대신 벌린 뒤 약 0.4초 뒤에 열린다 |
| `mode_when_tracking` | idle | `gestures:=false`일 때 활성화 상태에서 손이 보이면 낼 mode (idle / move / height / hold) |
| `overlap_frames` | 5 | 두 손 겹침 뒤 조작 손을 좌우 라벨로 확인할 연속 프레임 수. 0이면 겹치는 즉시 IDLE |
| `overlap_s` | 3.0 | 겹침 대기 최대 시간(초). 넘으면 IDLE |
| `overlap_near` | 1.0 | 조작 손만 사라졌을 때 겹침 대기로 볼 최대 거리(직전 조작 손 ↔ 명령 손). 1.0이면 사실상 거리 조건 없음(화면 안 순간 손실도 대기). 줄이면 멀리서 놓친 손은 일반 손 소실 |
| `lost_wait_s` | 1.2 | 겹침 없이 조작 손만 놓쳤을 때(다른 손은 보임)의 대기 최대 시간(초). 빠른 움직임 중 순간 손실(1초 안에 다시 잡힘)은 재개, 화면 밖으로 뺐다 다시 넣으면(더 오래 걸림) IDLE |
| `edge_margin` | 0.08 | 화면 가장자리 폭. 조작 손이 여기서 사라지면 화면 밖 이탈로 보고 겹침 대기를 하지 않음 |
| `auto_resume` | false | true면 손 소실·튐·겹침 뒤 화면에 손이 하나만 0.5초 보이면 자동 재개 (두 손이 보이면 어느 손인지 몰라 기다림). 정지(`x`·정지 제스처)는 활성화 전까지 유지. 시뮬레이션 시험용, 실물 금지 |
| `grace_frames` | 2 | 짧은 끊김 유예 프레임 수. 이 이하로 놓치면 `HOLD`로 기다림. 0이면 유예 없음 |
| `grace_s` | 0.1 | 짧은 끊김 유예 시간(초). 프레임 수와 둘 다 만족해야 유예 |
| `preview` | false | true면 카메라 미리보기 창(거울 반전, 저장 안 함, 창 크기 조절 가능). 점검·시연용. 저장소 루트의 `./run_preview.sh`로 바로 실행할 수 있다(뒤에 `-p 이름:=값` 추가 가능). 창에서 `a` = 지금 추적 중인 손으로 활성화("조종 시작" 버튼과 같음), Space·`x` = 정지(정지 전용, 다시 눌러도 활성화 안 됨; 인식부 해제 및 `/robot_safety/stop` 요청), `o`/`p` = 양손 활성화 시험(제스처를 끄고 시험할 때: 누른 뒤 5초 안에 명령 손을 올려 두 손이 0.5초 보이면 `o`는 먼저 있던 손, `p`는 다른 손을 조작 손으로) |
| `speed_warn` | 180 | 미리보기 속도 경고 기준(px/s, 640px 영상 기준). 조작 중 조작 손이 이보다 빠르면 "TOO FAST" 표시. 빠르면 영상이 흐려져 손을 놓치고 HOLD가 된다(12/7 측정: 200px/s 미만 놓침 0, 250px/s부터 놓침). 종료 때 속도 구간별 손 놓침 표를 출력한다 |
| `filter` | stateaware | none / ma / deadzone / oneeuro / stateaware. 기본은 필터 비교로 고른 상태 인지형. 원본 좌표는 `filter:=none`이나 `/hand/raw`(필터와 상관없이 항상 원본) |
| `ma_window` | 5 | 이동평균 프레임 수 |
| `deadzone_radius` | 0.003 | 데드존 반경 (정규화 단위) |
| `oneeuro_min_cutoff`, `oneeuro_beta`, `oneeuro_d_cutoff` | 0.005, 10.0, 1.0 | One Euro 파라미터 (필터 비교 선정값) |
| `stateaware_min_cutoff`, `stateaware_beta_still`, `stateaware_beta_move`, `stateaware_speed_th`, `stateaware_hold_s` | 0.5, 0.0, 50.0, 0.0125, 0.1 | 상태 인지형 파라미터 (정지·이동 beta, 정지 판정 속도(정규화/초)·유지 시간(초)) |
| `max_jump` | 0.1 | 한 프레임 최대 이동량 (정규화 단위). 넘으면 그 프레임 `IDLE` + 필터 초기화 |

```bash
.venv-ros/bin/python -m hand_teleop.ros_node --ros-args -p filter:=oneeuro   # 고정 One Euro로 바꿔 실행
```

ROS 없이 확인할 때:
```bash
.venv-ros/bin/python tools/check_env.py          # 웹캠 + MediaPipe FPS
.venv-ros/bin/python tools/capture.py            # 필터 비교 화면: 원본(빨강)과 필터 출력(초록), 1~4로 필터 전환 (q 종료)
.venv-ros/bin/python tools/gesture_preview.py    # 제스처 미리보기: 샤카 활성화·정지, V자, pinch(--gripper fist_palm이면 주먹·손바닥) → 나갈 mode·gripper 표시 (--log로 CSV, 옆에 처리 속도 _perf.csv)
.venv-ros/bin/python tools/gesture_preview.py --trials all --participant T02 --condition front_50cm --log ~/recordings/T02.csv   # 평가 시행 (화면 큐에 맞춰 동작, 결과 T02_trials.csv)
.venv-ros/bin/python tools/evaluate_trials.py ~/recordings/*_trials.csv --by-condition   # 평가 지표 표
.venv-ros/bin/python -m hand_teleop.tracker      # tracker 자체 점검 (카메라 불필요)
.venv-ros/bin/python -m hand_teleop.filters      # 필터 자체 점검: 같은 가상 입력에 필터 4개 적용 (카메라 불필요)
.venv-ros/bin/python -m hand_teleop.clutch       # 재개 보호 자체 점검 (카메라 불필요)
```

## 팔 안전 제어

팀 `bridge_node`가 로봇으로 궤적을 보내기 전에 독립 안전 모듈을 호출한다. [안전 제어 문서](docs/safety.md)에 관절 설정, ROS 2 정지·정지 해제 서비스, 안전 패널과 Gazebo 데모 실행 방법을 정리했다.

## 필터 비교 (녹화 → 오프라인 비교)
```bash
# 1. 구간별 녹화 (원본 좌표만 저장, 영상 저장 안 함). --guide: 화면 가운데에 동작 안내 (처음 3초는 READY)
.venv-ros/bin/python tools/capture.py --record data/still.csv --secs 23 --guide still   # 손을 가만히
.venv-ros/bin/python tools/capture.py --record data/move.csv  --secs 23 --guide move    # 좌우·상하로 자연스럽게
.venv-ros/bin/python tools/capture.py --record data/fine5.csv --secs 33 --guide fine    # 안내 박자에 맞춰 5mm 왕복

# 2. 비교: 필터·파라미터 조합마다 지표 계산 → data/results/summary.md, all.csv, filters.png
.venv-ros/bin/python tools/compare_filters.py --still data/still.csv --move data/move.csv --fine data/fine5.csv
```
| 지표 | 계산 | 목표 |
|---|---|---|
| 빠른 떨림 감소율 | 정지 녹화에서 0.5초 이동평균을 뺀 나머지(≈2Hz 이상)의 RMS, 원본 대비. 느린 손 흔들림을 뺀 잡음 성분 | 70% 이상 |
| 필터 추가 지연 | 1ms 격자로 보간한 원본·필터 출력의 상호상관이 최대인 시간차 | 50ms 이내 |
| 5mm 반영률 | 멈춘 구간 사이 이동량을 원본 이동 방향으로 투영한 비율 | 90% 이상 |
| 느린 이동 반영률 | 정지 녹화에 5mm/s 경사(3초)를 더해, 경사 끝에서 필터 출력이 따라간 비율. 5mm 크기는 미세 이동 녹화에서 잰다. 정지에서 출력을 얼리는 필터는 빠른 떨림·5mm 반영(멈춘 뒤 따라잡으면 통과)만으로 걸러지지 않아 추가했다 | 90% 이상 |
| 이동 중 추종 오차 | 이동 녹화에서 원본 대비 필터 출력의 2D RMS(px, `--mm-per-unit`을 주면 mm도). 지연만큼 시간을 맞춘 값도 같이 낸다(전체 오차 중 지연 몫과 모양이 뭉개진 몫을 나눠 보려고) | 보고 |
| 정지 떨림 감소율 (참고) | 1초 창마다 2D 표준편차 평균, 원본 대비 (처음 3초 제외). 이전 지표. 정지 떨림 대부분이 1Hz 미만의 실제 손 흔들림이라 지연 없이는 줄일 수 없어 목표에서 뺐다 | 참고 |

비율·시간 지표는 영상 좌표 → mm 배율 없이 계산된다. 지연 50ms 이내, 5mm 반영률 90% 이상, 느린 이동 반영률 90% 이상을 만족하는 조합 중 **빠른 떨림 감소가 가장 큰 것**을 고르고(`summary.md`에는 모든 목표를 만족하는 조합 중 **지연이 가장 짧은 것**도 함께 낸다), 추종 오차는 함께 보고한다. 노드와 같이 직전 프레임보다 `max_jump`(0.1)보다 튄 프레임은 손이 없는 것으로 보고 구간을 나눈다(노드는 그 프레임에서 IDLE·필터 초기화).

## 데이터 규칙
- 원본 영상은 저장하지 않고 랜드마크 좌표만 남긴다. rosbag2 녹화에도 영상 토픽은 넣지 않는다.

## 진행 상황
| 상태 | 항목 |
|---|---|
| 완료 | `/hand/state` 메시지 v0.1, 손 좌표 모듈, 인식 노드 (640×480에서 약 29.5 FPS, 처리 12~15 ms/프레임), 떨림 필터 3종과 교체 구조 |
| 진행 중 | rosbag2 녹화와 필터 오프라인 비교 (빠른 떨림 감소율, 교차상관 지연, 5mm 미세 이동 반영률, 이동 중 추종 오차), 파라미터 선정 |
| 진행 중 | 제스처 판별(양손 방식: 샤카 활성화·정지, V자 높이, pinch 그리퍼) 노드 연결, 실측 튜닝 |
| 예정 | 명령 생성 노드, Gazebo 시뮬레이션, OMX-AI 실물 연동 |
