"""인식 노드: 웹캠 → HandTracker → /hand/state (hand_teleop_msgs/HandState).

rclpy는 이 파일에서만 import한다. 손 좌표 로직은 tracker.py(순수 Python)에 있다.

    source /opt/ros/jazzy/setup.bash && source install/setup.bash
    .venv-ros/bin/python -m hand_teleop.ros_node
    .venv-ros/bin/python -m hand_teleop.ros_node --ros-args -p mode_when_tracking:=move

제스처 판별 (hand_teleop/gesture, 양손 방식, gestures 파라미터 기본 true):
- 명령 손(조작 손이 아닌 손) 제스처로 mode를 정한다. 샤카 0.5초 = 활성화(대기 중, 두 손이 보일 때 샤카가 아닌 손이
  조작 손) / 정지(조작 중), V자 = HEIGHT(하는 동안).
- 조작 손은 위치 + 그리퍼: 엄지·검지 모으기(pinch) = CLOSE, 벌리기 = OPEN(5프레임 연속일 때만).
  -p gripper_hand:=command면 예전처럼 명령 손 pinch. -p gripper_gesture:=fist_palm이면 명령 손 주먹 = CLOSE, 손바닥 = OPEN.
  그리퍼가 바뀌는 중·정지 후보는 HOLD.
- 손 소실·튐·겹침·유예는 아래 ResumeGuard 결과를 그대로 따른다(IDLE/HOLD면 제스처와 상관없이 그 값).
  HOLD·IDLE 동안 gripper는 직전 값 고정.
- -p gestures:=false면 이전 임시 동작: 무장 중 손이 보이면 `mode_when_tracking` 값, gripper는 항상 OPEN.
- 재개 보호 (clutch.py ResumeGuard): 시작할 때, 그리고 손을 놓치거나 위치가 튀면 무장이 풀린다.
  손이 다시 보여도 IDLE이고, 손이 보이는 상태에서 활성화해야 다시 조작 모드가 나간다(안전 규칙 "재개는 클러치 또는 버튼으로만").
  재개는 명령 손 샤카(제스처) 또는 "조종 시작" 버튼(/hand/activate, 미리보기 a 키). Space는 정지 전용(12/6 결정):
    ros2 service call /hand/activate std_srvs/srv/Trigger
  시뮬레이션 연동 시험에서 매번 부르기 번거로우면 -p auto_resume:=true (손이 다시 보이면 바로 재개, 실물에서는 쓰지 않는다).
- 짧은 끊김 유예: 무장 중 손을 `grace_frames`(기본 2) 프레임 이하·`grace_s`(기본 0.1)초 이하로 놓치면
  해제하지 않고 hand_detected=false + mode=HOLD로 기다린다. 조작 손이 놓친 위치에서 max_jump 이내로
  다시 잡히면 그대로 재개한다. 끄려면 -p grace_frames:=0.
- 조작 손 고정 (양손 방식): activate(hand)로 정한 손만 위치 연속성으로 추적한다. 두 손이 겹치거나 교차해
  구분할 수 없으면 HOLD로 `overlap_s`(3초)까지 기다리고, 조작 손 좌우 라벨의 손이 조작 손 쪽(겹치기 전 명령 손
  자리보다 조작 손 자리에 가까움)에서 `overlap_frames`(5) 프레임 연속 확인되면 재개, 아니면 IDLE.
  -p overlap_frames:=0이면 겹치는 즉시 IDLE. 활성화 직후 한 프레임은 HOLD(제어부 기준점 재설정).
- min_confidence: MediaPipe의 손 검출·존재·추적 임계값. 이보다 낮은 손은 MediaPipe가 버려서
  hand_detected=false(→ IDLE)가 된다. 메시지의 confidence(좌우 판별 점수)는 항상 0.5 이상이라
  그 값과 비교하는 방식으로는 일시정지가 걸리지 않는다.

미리보기: -p preview:=true면 카메라 화면 창을 띄운다(거울 반전 표시, 저장 안 함).
    창에서 a = 활성화(지금 추적 중인 손, "조종 시작" 버튼과 같음), Space·x = 정지(조작 중일 때만).
    Space는 정지 전용이라 다시 눌러도 활성화되지 않는다(12/6 결정). Space·x는 /robot_safety/stop도 요청한다.
    양손 방식 시험용(제스처를 끄고 시험할 때): o = 명령 손 샤카 대신. 조작 손을 화면에 두고 다른 손으로 o를 누른 뒤
    5초 안에 그 손(명령 손, 파랑 원)을 올려 두 손이 0.5초 보이면 조작 손으로 활성화.
    p = o와 같은데 추적 중이 아닌 손을 조작 손으로 정한다(제스처 흐름과 같은 경로).
    손 점검·시연용. 화면 표시에 프레임당 1~2ms가 더 든다.

필터: `filter` 파라미터로 none / ma / deadzone / oneeuro / stateaware 중 선택 (기본 stateaware: 필터 비교에서 목표를 만족하며 지연이 가장 짧음, 빠른 떨림 72%·지연 12ms. 원본 좌표가 필요하면 none).
    stateaware = 상태 인지형(정지면 beta_still로 강하게, 이동이면 beta_move로 빠르게, filters.StateAware).
    .venv-ros/bin/python -m hand_teleop.ros_node --ros-args -p filter:=oneeuro   # 고정 One Euro로 되돌릴 때
- 손을 놓치면 필터를 초기화한다. 다시 잡힌 첫 프레임은 원본 그대로 나간다.
- 한 프레임에 max_jump(정규화 단위)보다 멀리 튀면 다른 손으로 넘어간 것으로 보고
  그 프레임을 IDLE로 내고 필터를 초기화한다. 제어부는 IDLE → MOVE에서 기준점을 새로 잡으므로 로봇이 튀지 않는다.
- 필터 전 원본 위치는 /hand/raw (geometry_msgs/PointStamped, 같은 stamp·단위, 손이 잡힌 프레임만)로 따로 낸다.
  필터를 켠 채 rosbag2로 녹화해도 원본이 남는다. 제어에는 쓰지 않는다 (hand_teleop_msgs/README.md).
"""
import json
import math
from collections import deque
import sys
import time
from dataclasses import replace

import cv2
import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Header, String
from std_srvs.srv import Trigger

from hand_teleop_msgs.msg import HandState
from hand_teleop.camera import actual_settings, open_camera
from hand_teleop.clutch import HOLD, IDLE, OPERATE, ResumeGuard
from hand_teleop import preview_ui
from hand_teleop.filters import make_filter
from hand_teleop.gesture.team_bridge import GestureConfig, TwoHandGestures
from hand_teleop.tracker import HandTracker
from mediapipe.tasks.python.vision import HandLandmarksConnections

GUIDE_ALPHA = 0.45  # 미리보기 안내 선(가운데 선·가장자리 띠) 불투명도

HAND_LINES = [(c.start, c.end) for c in HandLandmarksConnections.HAND_CONNECTIONS]  # 미리보기 손 뼈대

MODES = {"idle": HandState.MODE_IDLE, "move": HandState.MODE_MOVE,
         "height": HandState.MODE_HEIGHT, "hold": HandState.MODE_HOLD}


class HandStateNode(Node):
    def __init__(self, **kwargs):  # kwargs: 통합 조작 창이 카메라를 바꿔 다시 만들 때 parameter_overrides
        super().__init__("hand_state_node", **kwargs)
        p = self.declare_parameter
        self.cam = p("cam", 0).value
        self.width = p("width", 640).value
        self.height = p("height", 480).value
        self.fps_req = p("fps", 30).value
        self.min_conf = p("min_confidence", 0.5).value
        mode_name = p("mode_when_tracking", "idle").value
        if mode_name not in MODES:
            raise ValueError(f"mode_when_tracking must be one of {list(MODES)}, got {mode_name!r}")
        self.mode_tracking = MODES[mode_name]
        self.use_gestures = p("gestures", True).value
        gcfg = GestureConfig(gripper_gesture=p("gripper_gesture", "pinch").value,  # pinch | fist_palm
                             gripper_hand=p("gripper_hand", "control").value,  # control | command (pinch를 볼 손)
                             pinch_close=p("pinch_close", 0.22).value,
                             pinch_open=p("pinch_open", 0.30).value,
                             pinch_open_frames=p("pinch_open_frames", 12).value)  # 열기만 더 길게 확인(물건 떨어뜨림 방지)
        self.gestures = TwoHandGestures(aspect=self.width / self.height, cfg=gcfg)  # 실제 프레임 크기로 step()에서 갱신
        self.gesture = None  # 이번 프레임 제스처 결과 (미리보기용)

        filter_name = p("filter", "stateaware").value
        filter_params = {
            "ma": {"window": p("ma_window", 5).value},
            "deadzone": {"radius": p("deadzone_radius", 0.003).value},
            "oneeuro": {"min_cutoff": p("oneeuro_min_cutoff", 0.005).value,  # 필터 비교 선정값(75%·38ms)
                        "beta": p("oneeuro_beta", 10.0).value,
                        "d_cutoff": p("oneeuro_d_cutoff", 1.0).value},
            "stateaware": {"min_cutoff": p("stateaware_min_cutoff", 0.5).value,
                           "beta_still": p("stateaware_beta_still", 0.0).value,
                           "beta_move": p("stateaware_beta_move", 50.0).value,
                           "speed_th": p("stateaware_speed_th", 0.0125).value,
                           "hold_s": p("stateaware_hold_s", 0.1).value},
        }.get(filter_name, {})
        self.filter = make_filter(filter_name, **filter_params)
        # 30fps에서 0.1/프레임 = 초당 영상 너비 3배. 정상적인 손 이동보다 훨씬 빠르다
        self.max_jump = p("max_jump", 0.1).value
        self.raw_prev: tuple[float, float] | None = None  # 직전 프레임 원본 기준점 (튐 판정용, 손이 없으면 None)

        self.auto_resume = p("auto_resume", False).value
        self.guard = ResumeGuard(auto_resume=self.auto_resume, grace_frames=p("grace_frames", 2).value,
                                 grace_s=p("grace_s", 0.1).value, max_jump=self.max_jump,
                                 overlap_frames=p("overlap_frames", 5).value, overlap_s=p("overlap_s", 3.0).value,
                                 overlap_near=p("overlap_near", 1.0).value,
                                 edge_margin=p("edge_margin", 0.08).value,
                                 lost_wait_s=p("lost_wait_s", 1.2).value)
        self.hand_last = None  # 이번 프레임에 잡힌 손 (버튼 활성화 때 조작 손으로 지정)
        self.frame_stamp = None  # 마지막 프레임 획득 시각 (활성화 stamp가 이보다 늦어야 함)
        # 진단: 조작 중 손 속도별 프레임 수와 손 놓침 횟수(빠르게 움직이면 흐려져 놓침, 12/7). 종료 때 표로 출력
        self.spd_win: deque = deque()          # 최근 0.2초 조작 손 원본 위치 (t, x, y)
        self.spd_last: float | None = None     # 직전 프레임 손 속도 (정규화/초)
        self.spd_frames: dict[int, int] = {}   # 속도 구간(100px/s 단위) → 조작 중 손이 보인 프레임 수
        self.spd_losses: dict[int, int] = {}   # 속도 구간 → 그 속도에서 손을 놓친 횟수
        # 미리보기 속도 경고: 이보다 빠르면 "too fast". 12/7 측정에서 200px/s 미만은 놓침 0, 250px/s부터 놓침
        self.speed_warn = p("speed_warn", 180.0).value   # px/s (640px 영상 기준)
        self.edge_band = p("edge_band", 0.10).value  # 미리보기 표시용: command_node edge_band와 같게
        self.ctrl_half = None  # 조작 손이 쓰는 화면 절반 (활성화 때 손이 있던 쪽, 미리보기 표시용)
        self.spd_warn_t = -1.0                 # 마지막으로 빠른 속도를 본 시각 (경고를 잠깐 유지)
        self.hold_once = False  # 활성화 직후 한 프레임 HOLD (제어부 기준점 재설정)
        self.one_since = None   # auto_resume: 화면에 손이 하나만 보이기 시작한 시각
        self.overlap_ok = 0     # 겹침 뒤 라벨 확인으로 재개한 횟수
        self.ov_why: dict[str, int] = {}  # 겹침 대기 중 프레임별 확인 결과 집계 (해제 로그용)
        self.ov_range: dict[str, tuple[float, float]] = {}  # 겹침 대기 중 라벨별 x 범위
        self.just_confirmed = False  # 겹침 확인 직후 HOLD → OPERATE를 유예 재개로 세지 않으려고
        self.preview = p("preview", False).value
        self.other_until = None  # 미리보기 o 키: 이 시각(perf_counter)까지 두 손을 기다린다
        self.two_since = None    # 두 손이 연속으로 보이기 시작한 시각
        self.other_pick = "tracked"  # o: 추적 중인 손을 조작 손으로, p: 다른 손(파랑)을 조작 손으로
        self.create_service(Trigger, "/hand/activate", self.on_activate)
        if self.preview:
            self.preview_stop_client = self.create_client(Trigger, "/robot_safety/stop")
            self.preview_stop_future = None

        qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=1)
        self.pub = self.create_publisher(HandState, "/hand/state", qos)
        self.activation_pub = self.create_publisher(Header, "/hand/activated", qos)
        # 브리지가 조작(RUNNING)을 끝내면(입력 끊김·정지) 인식도 해제해서 샤카 한 번으로 다시 시작하게 한다.
        # 안 하면 인식은 조작 중으로 남아 첫 샤카가 '정지'로 읽혀 샤카를 두 번 해야 한다.
        self.robot_state = None
        self.create_subscription(String, "/robot_safety/status", self.on_robot_status, 1)
        self.raw_pub = self.create_publisher(PointStamped, "/hand/raw", qos)

        self.cap = open_camera(self.cam, self.width, self.height, self.fps_req)
        self.tracker = HandTracker(min_confidence=self.min_conf, near=self.max_jump,
                                   recent_frames=self.guard.grace_frames)

        self.last_x = self.last_y = 0.0  # 손이 없을 때 유지할 마지막 값
        self.t0 = time.perf_counter()
        self.n = self.seen = self.read_fail = self.jumps = 0
        self.state = IDLE
        self.grace_ok = self.grace_fail = 0  # 유예 후 재개 / 유예 초과 해제 횟수
        self.other_seen = self.other_events = 0  # 무장 중 다른 손(명령 손 후보)이 보인 프레임 수 / 나타난 횟수
        self.prev_others = 0
        self.idle_switches = 0  # 해제 상태에서 추적 손이 다른 손으로 넘어간 횟수 (로봇 영향 없음, 로그용)
        self.overlap_frames, self.last_overlap = 0, -100  # 두 손이 겹쳐 조작 손을 구분 못 한 프레임 수 / 마지막 프레임 번호
        self.proc_ms_sum = 0.0
        self.win_t, self.win_n, self.win_proc = self.t0, 0, 0.0
        self.get_logger().info(
            f"cam={self.cam} requested {self.width}x{self.height}@{self.fps_req}, "
            f"actual {actual_settings(self.cap)}, min_conf={self.min_conf}, "
            f"mode_when_tracking={mode_name}, auto_resume={self.auto_resume}, "
            f"filter={filter_name} {filter_params}, max_jump={self.max_jump}, "
            f"grace={self.guard.grace_frames} frames/{self.guard.grace_s}s")
        if not self.auto_resume:
            self.get_logger().info("not armed: show your hand, then call /hand/activate")

    def activate(self, hand) -> bool:
        """이 손을 조작 손으로 정하고 무장한다. 손이 없으면 False. 다음 프레임부터 조작 모드가 나간다.
        - 버튼(/hand/activate, 미리보기 a 키): 지금 추적 중인 손(hand_last)
        - 양손 방식 제스처(제스처 판별 파트): 명령 손이 샤카를 0.5초 유지하면 다른 손(self.tracker.others 중 하나).
          step() 사이(발행 뒤)에 부른다. 정지 제스처는 self.guard.disarm("stop gesture")."""
        if hand is None:
            return False
        # 좌우는 이번 한 프레임 라벨이 아니라 최근 10프레임 다수결로 정한다(12/6 의견 ②)
        label = self.tracker.stable_label(hand)
        others = [c for c in self.tracker.hands if (c.x, c.y) != (hand.x, hand.y)]
        if any(self.tracker.stable_label(c) == label for c in others):
            # 조작 손과 다른 손이 같은 좌우로 잡히면 겹침 뒤 라벨 확인이 불가능하다 → 활성화하지 않는다(판단이 애매하면 정지)
            self.get_logger().info(f"activate refused: both hands labeled {'L' if label == 1 else 'R'}, try again")
            return False
        if label != hand.handedness:
            self.get_logger().info(f"activate: label this frame {hand.handedness} → recent majority {label}")
            hand = replace(hand, handedness=label)
        self.tracker.follow(hand)
        # 튐 판정·필터를 새 조작 손 기준으로 다시 시작한다. 안 하면 다른 손을 지정했을 때
        # 직전 추적 손과의 거리를 튐으로 보고 바로 해제된다(12/3 코드 점검).
        self.raw_prev = (hand.x, hand.y)
        self.filter.reset()
        # 다음 프레임 하나를 HOLD로 낸다. 조작 중 다시 활성화(다른 손)해도 MOVE → MOVE가 아니라
        # MOVE → HOLD → MOVE가 되어 제어부가 기준점을 새로 잡는다(로봇이 두 손 위치 차이만큼 튀지 않게).
        self.hold_once = True
        return self.guard.arm(hand)

    def on_activate(self, request, response):
        """/hand/activate (std_srvs/Trigger). 손이 보일 때만 무장. 다음 프레임부터 조작 모드가 나간다."""
        response.success = self.activate(self.hand_last)
        if response.success:
            self.publish_activation()
        response.message = "armed" if response.success else "no hand: show your hand first"
        self.get_logger().info(f"/hand/activate: {response.message}")
        return response

    def on_robot_status(self, msg):
        try:
            state = json.loads(msg.data).get("state")
        except (ValueError, AttributeError):
            return
        prev, self.robot_state = self.robot_state, state
        if prev == "RUNNING" and state != "RUNNING" and self.guard.armed:
            self.guard.disarm(f"robot {state}")
            self.get_logger().info(f"robot left RUNNING ({state}): disarmed, shaka to resume")

    def publish_activation(self):
        # 브리지는 직전 IDLE 프레임보다 늦은 활성화만 받는다. use_sim_time이면 시계가 루프마다 한 번만
        # 갱신돼 같은 바퀴의 프레임과 시각이 같아지므로(Gazebo에서 활성화 거부), 프레임보다 1ns 뒤로 찍는다.
        now = self.get_clock().now()
        if self.frame_stamp is not None and now <= self.frame_stamp:
            now = self.frame_stamp + Duration(nanoseconds=1)
        self.activation_pub.publish(Header(stamp=now.to_msg()))

    def step(self) -> bool:
        ok, frame = self.cap.read()
        stamp = self.get_clock().now()  # 프레임 획득 직후. 드라이버 버퍼 지연은 240fps 촬영으로 따로 잰다
        self.frame_stamp = stamp
        if not ok:
            # 발행하지 않는다: 제어부가 0.2초 끊김으로 "인식부 이상"을 감지해야 한다.
            # 카메라가 빠졌을 때 CPU를 100% 쓰며 헛도는 것을 막으려고 잠깐 쉰다.
            self.read_fail += 1
            self.hand_last = None
            if self.preview:
                key = preview_ui.key()
                if key in (ord(" "), ord("x")):
                    self.on_preview_key(key)
            self.get_logger().warn("camera read failed", throttle_duration_sec=2.0)
            time.sleep(0.01)
            return False
        t_proc = time.perf_counter()
        hand = self.tracker.process(frame, int((t_proc - self.t0) * 1000), side=self.guard.side,
                                    armed=self.guard.armed)
        self._speed_diag(t_proc, hand)
        if self.guard.overlapping:
            hand = None  # 겹침 대기 중: 어느 손인지 확인 전이므로 손 소실로 낸다(hand_detected=false + HOLD)
        self.hand_last = hand
        t = stamp.nanoseconds * 1e-9
        if self.tracker.ambiguous:  # 로그는 실제로 조작을 멈춘 때만 남긴다(아래 release)
            self.overlap_frames += 1
            self.last_overlap = self.n
        if self.tracker.switched:
            self.idle_switches += 1
            self.get_logger().info(f"idle: tracking moved to the other hand (#{self.idle_switches}, robot not affected)")
        n_others = len(self.tracker.others)
        if self.guard.armed and n_others:
            self.other_seen += 1
            if not self.prev_others:
                self.other_events += 1
                self.get_logger().info(f"other hand appeared while armed (#{self.other_events})")
        self.prev_others = n_others

        msg = HandState()
        msg.header.stamp = stamp.to_msg()
        msg.header.frame_id = "camera"
        msg.gripper = HandState.GRIPPER_OPEN
        was_armed = self.guard.armed
        jumped = False
        if hand is not None:
            jumped = (self.raw_prev is not None
                      and math.hypot(hand.x - self.raw_prev[0], hand.y - self.raw_prev[1]) > self.max_jump)
            self.raw_prev = (hand.x, hand.y)
            if jumped:
                self.jumps += 1
                self.filter.reset()
            self.last_x, self.last_y = self.filter.update(t, hand.x, hand.y)
            msg.hand_detected = True
            msg.handedness = hand.handedness
            msg.confidence = hand.confidence
            raw = PointStamped()
            raw.header = msg.header
            raw.point.x, raw.point.y = hand.x, hand.y
            self.raw_pub.publish(raw)
        else:
            if self.raw_prev is not None:  # 손을 놓친 첫 프레임: 다시 잡히면 필터를 새로 시작
                self.filter.reset()
                self.raw_prev = None
            msg.hand_detected = False
            msg.handedness = HandState.HANDEDNESS_UNKNOWN
            msg.confidence = 0.0
        # auto_resume: 손 소실·튐·겹침으로 풀린 뒤(guard.last 없음)에는 화면에 손이 하나뿐일 때만 자동 재개한다.
        # 두 손이 보이면 어느 손이 조작 손인지 모른다(교차 뒤 명령 손으로 재개되는 문제, 12/3 손 시험).
        # 손 하나가 auto_resume_s(0.5초) 이상 혼자 보여야 재개한다(교차 순간 두 손이 하나로 잡히는 프레임 제외).
        self.one_since = (self.one_since if self.one_since is not None else t) if len(self.tracker.hands) == 1 else None
        wait_one = (self.guard.auto_resume and self.guard.armed and self.guard.last is None
                    and (self.one_since is None or t - self.one_since < 0.5))
        prev_last = self.guard.last
        # 두 손 겹침: 위치 유예(2프레임)로는 재개하지 않는다. 그 사이 두 손이 서로를 지나가면 조작 손 자리에 온
        # 명령 손으로 재개된다(12/3 교차 시뮬레이션). 대신 HOLD로 overlap_s(3초)까지 기다리며 좌우 라벨로 다시 확인한다.
        # 다른 손이 보이는데 조작 손을 놓친 경우도 같다(교차 중 MediaPipe가 조작 손을 통째로 놓침, 12/3 손 시험).
        # 손이 하나도 없는 일반 손 소실은 기존 짧은 끊김 유예.
        # 단 직전 조작 손이 명령 손 가까이 있었고 화면 가장자리가 아닐 때만(가려짐). 화면 밖으로 나간 손은 일반 손 소실
        # → 유예 뒤 IDLE, 재개는 다시 활성화(12/6 의견 ③: 대기 중 다시 들어온 손으로 자동 재개되던 문제)
        lost_with_other = (hand is None and not self.tracker.ambiguous and self.tracker.hands
                           and self.guard.armed and self.guard.last is not None
                           and self.guard.loss_is_overlap(self.tracker.other_pos, frame.shape[0] / frame.shape[1]))
        if ((self.tracker.ambiguous or lost_with_other) and self.guard.last is not None
                and not self.guard.overlapping):
            self.ov_why, self.ov_range = {}, {}
            if lost_with_other:
                self.tracker.ambiguous_info = (f"control hand lost, {len(self.tracker.hands)} other hand(s) in view")
            self.guard.overlap(t, other=self.tracker.other_pos,
                               max_s=None if self.tracker.ambiguous else self.guard.lost_wait_s)
            wait = (f"waiting for control hand label up to {self.guard.ov_max}s" if self.guard.overlapping
                    else "stop")
            self.get_logger().info(f"hands overlapped ({self.tracker.ambiguous_info}): {wait}")
        relabel = None
        if self.guard.overlapping:
            relabel = self.tracker.relabel(self.guard.side)
            why = self.tracker.relabel_why or ("ok" if self.guard.on_control_side(relabel) else "wrong side")
            self.ov_why[why] = self.ov_why.get(why, 0) + 1
            for h in self.tracker.hands:  # 라벨별 x 범위 (해제 로그용: 라벨이 뒤바뀐 건지, 교차한 채 있던 건지)
                k = {1: "L", 2: "R"}.get(h.handedness, "?")
                lo, hi = self.ov_range.get(k, (h.x, h.x))
                self.ov_range[k] = (min(lo, h.x), max(hi, h.x))
        state = self.guard.update(t, None if wait_one else hand, jumped, relabel=relabel)  # 유예 집계는 이 값으로
        if self.guard.confirmed is not None:  # 겹침 뒤 조작 손 확인 → 다음 프레임부터 이 손을 추적(HOLD → MOVE)
            c = self.guard.confirmed
            self.tracker.follow(c)
            self.raw_prev = (c.x, c.y)
            self.filter.reset()
            self.overlap_ok += 1
            self.just_confirmed = True
            lab = {1: "L", 2: "R"}
            hands = ", ".join(f"{lab.get(h.handedness, '?')}@{h.x:.2f}" for h in self.tracker.hands)
            self.get_logger().info(
                f"resumed after overlap (#{self.overlap_ok}): control {lab.get(c.handedness)}@{c.x:.2f} confirmed "
                f"{self.guard.overlap_frames} frames, before overlap control@{self.guard.ov_ref[0]:.2f} "
                f"other@{self.guard.ov_other[0]:.2f}, hands now [{hands}]" if self.guard.ov_other else
                f"resumed after overlap (#{self.overlap_ok}): control {lab.get(c.handedness)}@{c.x:.2f}, hands now [{hands}]")
        out = HOLD if state == OPERATE and self.hold_once else state  # 활성화 직후 한 프레임 HOLD (activate() 참고)
        self.hold_once = False
        msg.mode = {OPERATE: self.mode_tracking, HOLD: HandState.MODE_HOLD}.get(out, HandState.MODE_IDLE)
        g = None
        if self.use_gestures:
            # 판별은 랜드마크 x만 뒤집어서 한다(team_bridge.to_mirrored). msg.x·y는 그대로
            self.gestures.aspect = frame.shape[1] / frame.shape[0]
            g = self.gestures.update(t, self.tracker.hands, hand, out, self.guard.side)
            msg.mode, msg.gripper = g.mode, g.gripper
        self.gesture = g
        if self.state == HOLD and state == OPERATE and not self.just_confirmed:
            self.grace_ok += 1
            self.get_logger().info("resumed after short dropout (grace)")
        if self.guard.auto_resume and self.guard.armed:
            if prev_last is not None and self.guard.last is None:
                self.get_logger().info(f"paused ({self.guard.reason}): auto resume when only one hand is in view 0.5s")
            elif prev_last is None and self.guard.last is not None and self.n > 0:
                self.get_logger().info("auto resumed (one hand in view)")
        if was_armed and not self.guard.armed:
            self.grace_fail += self.state == HOLD
            why = self.guard.reason
            if "not confirmed" in why:
                gd = self.guard  # g는 제스처 결과라 다른 이름 (같은 이름이면 아래 활성화 처리에서 AttributeError)
                ref = (f"before overlap control@{gd.ov_ref[0]:.2f} other@{gd.ov_other[0]:.2f}" if gd.ov_other
                       else f"before overlap control@{gd.ov_ref[0]:.2f} other@?") if gd.ov_ref else ""
                rng = ", ".join(f"{k} x {lo:.2f}~{hi:.2f}" for k, (lo, hi) in sorted(self.ov_range.items()))
                lab = {1: "L", 2: "R"}
                now = ", ".join(f"{lab.get(h.handedness, '?')}@{h.x:.2f}" for h in self.tracker.hands)
                why += f"; frames: {self.ov_why}; {ref}; labels seen: {rng}; hands now [{now}]"
            self.get_logger().info(f"disarmed ({why}): call /hand/activate to resume")
        self.state = state
        if state != HOLD:
            self.just_confirmed = False
        msg.x, msg.y = self.last_x, self.last_y
        self.pub.publish(msg)
        # 활성화·정지는 발행 뒤에 반영한다(다음 프레임부터 적용, activate() 설명 참고)
        if g is not None and g.activate is not None:
            ok = self.activate(g.activate)
            if ok:
                self.publish_activation()
            side = {HandState.HANDEDNESS_LEFT: "LEFT", HandState.HANDEDNESS_RIGHT: "RIGHT"}.get(self.guard.side, "-")
            self.get_logger().info(f"shaka 0.5s: {f'armed (two-hand), control hand {side}' if ok else 'failed'}")
        elif g is not None and g.stop and self.guard.armed:
            self.guard.disarm("stop gesture")
            self.get_logger().info("disarmed (stop gesture): shaka again with two hands in view to resume")
        if self.preview:
            self.show(frame, hand, msg)

        proc_ms = (time.perf_counter() - t_proc) * 1000
        self.n += 1
        self.seen += hand is not None
        self.proc_ms_sum += proc_ms
        self.win_n += 1
        self.win_proc += proc_ms
        now = time.perf_counter()
        if now - self.win_t >= 5.0:
            self.get_logger().info(
                f"{self.win_n / (now - self.win_t):.1f} FPS, process {self.win_proc / self.win_n:.1f} ms/frame, "
                f"hand {'yes' if hand else 'no'}, hands in view {len(self.tracker.hands)}")
            self.win_t, self.win_n, self.win_proc = now, 0, 0.0
        return True

    def show(self, frame, hand, msg):
        """미리보기 창. 거울 반전해서 보여 준다(화면의 오른쪽 = 내 오른쪽). a = 활성화, Space·x = 정지.
        카메라는 preview_ui.SCALE배로 키우고, 상태는 오른쪽 패널(preview_ui.compose)에 낸다."""
        frame = cv2.resize(frame, None, fx=preview_ui.SCALE, fy=preview_ui.SCALE)
        h, w = frame.shape[:2]
        armed = msg.mode != HandState.MODE_IDLE  # 조작 중(MOVE/HEIGHT/HOLD)일 때만 조작 손 색으로 표시
        gray = (160, 160, 160)
        # 정규화가 너비 기준이라 y도 w를 곱한다.
        # 조작 중: 조작 손 원본(빨강)·필터 출력(초록), 다른 손(명령 손 후보) 파랑.
        # 해제 중: 조작 손이 정해지지 않았으므로(활성화할 때 정해진다) 모든 손을 회색으로만 표시
        for c in self.tracker.hands:  # 랜드마크 21개와 손 뼈대 (조작 손 빨강, 다른 손 파랑, 해제 중 회색)
            ctrl = hand is not None and (c.x, c.y) == (hand.x, hand.y)
            col = gray if not armed else (0, 0, 255) if ctrl else (255, 128, 0)
            pts = [(int(p[0] * w), int(p[1] * h)) for p in c.landmarks]  # 랜드마크는 x·y 각각 너비·높이로 정규화
            for i, j in HAND_LINES:
                cv2.line(frame, pts[i], pts[j], col, 2, cv2.LINE_AA)
            for q in pts:
                cv2.circle(frame, q, 3, col, -1, cv2.LINE_AA)
        for c in self.tracker.others:
            cv2.circle(frame, (int(c.x * w), int(c.y * w)), 12, (255, 128, 0) if armed else gray, 2)
        if hand is not None:
            if armed:
                cv2.circle(frame, (int(hand.x * w), int(hand.y * w)), 9, (0, 0, 255), -1)
                cv2.circle(frame, (int(msg.x * w), int(msg.y * w)), 6, (0, 255, 0), -1)
            else:
                cv2.circle(frame, (int(hand.x * w), int(hand.y * w)), 12, gray, 2)
        # 조작 공간: 화면을 좌우 절반으로 나눈다(가운데 흰 선). 조작 중이면 조작 손 쪽 절반의 가장자리 이동 띠를
        # 노란 선으로 표시(선 바깥에 손을 두면 로봇이 그 방향으로 천천히 계속 움직인다, command_node edge_speed)
        # 안내 선은 복사본에 그려 반투명으로 섞는다(손·랜드마크를 가리지 않게)
        guide = frame.copy()
        cv2.line(guide, (w // 2, 0), (w // 2, h), (255, 255, 255), 2)
        if not armed:
            self.ctrl_half = None
        elif self.ctrl_half is None and hand is not None:
            self.ctrl_half = (0.0, 0.5) if hand.x < 0.5 else (0.5, 1.0)
        if self.ctrl_half is not None and self.edge_band > 0:
            lo, hi = self.ctrl_half
            b, yel = self.edge_band, (0, 220, 255)
            for xv in (lo + b, hi - b):
                cv2.line(guide, (int(xv * w), 0), (int(xv * w), h), yel, 2, cv2.LINE_AA)
            for yv in (b, h / w - b):
                cv2.line(guide, (int(lo * w), int(yv * w)), (int(hi * w), int(yv * w)), yel, 2, cv2.LINE_AA)
        cv2.addWeighted(guide, GUIDE_ALPHA, frame, 1 - GUIDE_ALPHA, 0, frame)
        frame = cv2.flip(frame, 1)
        mode = {v: k.upper() for k, v in MODES.items()}[msg.mode]
        lock = {HandState.HANDEDNESS_LEFT: "LEFT", HandState.HANDEDNESS_RIGHT: "RIGHT"}.get(self.guard.side, "-")
        note = None
        if self.guard.overlapping:
            note = "overlap: confirming control hand"
        elif self.n - self.last_overlap <= 3:
            note = "hands overlapped"
        # 속도 경고: 빠르면 영상이 흐려져 손을 놓친다(놓치면 HOLD → 로봇이 멈췄다 감). 경고는 0.7초 유지
        view = dict(mode=mode, armed=armed, side=lock, gripper="CLOSE" if msg.gripper == HandState.GRIPPER_CLOSE else "OPEN",
                    speed=(self.spd_last or 0.0) * 640, speed_warn=self.speed_warn,
                    fast=armed and time.perf_counter() - self.spd_warn_t < 0.7,
                    filter=self.filter.name, grip_hand=self.gestures.cfg.gripper_hand)
        if self.gesture is not None:
            g = self.gesture
            view.update(gesture=g.gesture, confidence=g.confidence, pinch=g.pinch,
                        shaka=self.gestures.clutch_progress(self.get_clock().now().nanoseconds * 1e-9))
        if self.other_until is not None:
            # 명령 손 샤카 0.5초 대신: o를 누른 뒤 5초 안에 두 손이 0.5초 연속으로 보이면,
            # 나중에 올린 손(파랑)을 명령 손으로 보고 먼저 있던 추적 중인 손을 조작 손으로 정한다
            now = time.perf_counter()
            two = hand is not None and len(self.tracker.others) == 1
            self.two_since = (self.two_since or now) if two else None
            if self.two_since is not None and now - self.two_since >= 0.5:
                pick = self.hand_last if self.other_pick == "tracked" else self.tracker.others[0]
                ok = self.activate(pick)
                if ok:
                    self.publish_activation()
                side = {HandState.HANDEDNESS_LEFT: "LEFT", HandState.HANDEDNESS_RIGHT: "RIGHT"}.get(
                    self.guard.side, "-")
                self.get_logger().info(f"{self.other_pick}: "
                                       f"{f'armed (two-hand), control hand {side}' if ok else 'failed'}")
                self.other_until = self.two_since = None
            elif now > self.other_until:
                self.get_logger().info(f"{self.other_pick}: failed: two hands not seen for 0.5s within 5s")
                self.other_until = self.two_since = None
            else:
                note = f"show both hands: {self.other_until - now:.1f}s"
        view["note"] = note
        preview_ui.show(preview_ui.compose(frame, view))
        self.on_preview_key(preview_ui.key())

    def on_preview_key(self, key):
        pending = self.preview_stop_future
        if key == ord("a"):
            if pending is not None and not pending.done():
                return
            ok = self.activate(self.hand_last)
            if ok:
                self.publish_activation()
            self.get_logger().info(f"a: {'armed' if ok else 'no hand: show your hand first'}")
        elif key in (ord("o"), ord("p")):  # 양손 방식 시험용(명령 손 샤카 대신). 5초 안에 두 손이 0.5초 보이면 활성화
            # o: 추적 중인 손(회색 실선)을 조작 손으로. p: 다른 손(회색 원)을 조작 손으로 = 제스처 흐름과 같은 경로
            if pending is not None and not pending.done():
                return
            self.other_until, self.two_since = time.perf_counter() + 5.0, None
            self.other_pick = "tracked" if key == ord("o") else "other"
        elif key in (ord(" "), ord("x")):
            self.other_until = self.two_since = None
            name = "Space" if key == ord(" ") else "x"
            if self.guard.armed:
                self.guard.disarm(f"stop ({name})")
                self.get_logger().info(f"disarmed (stop, {name})")
            if pending is None or pending.done():
                if self.preview_stop_client.service_is_ready():
                    self.preview_stop_future = self.preview_stop_client.call_async(Trigger.Request())
                else:
                    self.get_logger().warn("/robot_safety/stop unavailable; bridge stop unconfirmed")

    def _speed_diag(self, t: float, hand):
        """진단: 조작 중(무장, 겹침 대기 아님) 손 속도 구간별 프레임 수와, 손을 놓친 순간 직전 속도."""
        if not self.guard.armed or self.guard.overlapping:
            self.spd_win.clear()
            self.spd_last = None
            return
        px = 640  # 정규화 좌표 → 640px 영상 기준 픽셀
        if hand is None:
            if self.spd_win and self.spd_last is None:  # 다시 잡은 첫 프레임에 바로 놓침: 속도 모름
                self.spd_losses[-1] = self.spd_losses.get(-1, 0) + 1
            if self.spd_last is not None:
                b = int(self.spd_last * px // 100)
                self.spd_losses[b] = self.spd_losses.get(b, 0) + 1
                self.get_logger().info(f"control hand lost at speed {self.spd_last * px:.0f}px/s "
                                       f"(~{self.spd_last * px * 0.68:.0f}mm/s hand)")
            self.spd_win.clear()
            self.spd_last = None
            return
        self.spd_win.append((t, hand.x, hand.y))
        while len(self.spd_win) > 2 and t - self.spd_win[1][0] >= 0.2:
            self.spd_win.popleft()
        t0, x0, y0 = self.spd_win[0]
        if t > t0:  # 2프레임부터 잰다(재개 직후 바로 놓치는 경우도 세려고)
            self.spd_last = math.hypot(hand.x - x0, hand.y - y0) / (t - t0)
            if self.spd_last * px > self.speed_warn:
                self.spd_warn_t = t
            b = int(self.spd_last * px // 100)
            self.spd_frames[b] = self.spd_frames.get(b, 0) + 1

    def speed_table(self) -> str:
        """속도 구간별 손 놓침률. 1px ≈ 손 공간 0.68mm(11/26 실측, 노트북 웹캠·손 거리 기준)."""
        keys = sorted(set(self.spd_frames) | set(self.spd_losses))
        if not keys:
            return "speed vs loss: no data (activate and move the control hand)"
        rows = []
        for b in [k for k in keys if k >= 0]:
            n, k = self.spd_frames.get(b, 0), self.spd_losses.get(b, 0)
            rate = f"{k / n * 30:.2f}/s" if n else "-"
            rows.append(f"  {b * 100:4d}-{b * 100 + 99:4d}px/s (~{b * 68:3d}-{b * 68 + 67:3d}mm/s): "
                        f"{n:4d} frames, lost {k:2d} ({rate})")
        if self.spd_losses.get(-1):
            rows.append(f"  speed unknown (lost on the first frame after reacquire): lost {self.spd_losses[-1]}")
        return "speed vs loss (control hand, armed):\n" + "\n".join(rows)

    def summary(self) -> str:
        dt = time.perf_counter() - self.t0
        n = max(self.n, 1)
        return (f"{self.n} frames in {dt:.1f}s = {self.n / dt:.1f} FPS avg, "
                f"process {self.proc_ms_sum / n:.1f} ms/frame, hand seen {self.seen}/{self.n}, "
                f"read failures {self.read_fail}, jumps {self.jumps}, "
                f"grace resumed {self.grace_ok} / expired {self.grace_fail}, "
                f"other hand while armed: {self.other_events} times / {self.other_seen} frames, "
                f"hands overlapped {self.overlap_frames} frames (resumed by label {self.overlap_ok}), "
                f"idle tracking switches {self.idle_switches}")

    def close(self):
        self.cap.release()
        self.tracker.close()
        if self.preview:
            cv2.destroyAllWindows()


def main(args=None):
    rclpy.init(args=args)
    node = HandStateNode()
    try:
        # 카메라 read()가 프레임 주기를 정하므로 타이머 대신 직접 루프를 돈다. 파라미터 등 콜백은 spin_once로 처리.
        # spin_once는 콜백 하나만 처리하므로 여러 번 돈다: use_sim_time이면 /clock(200Hz)을 제때 처리해야
        # 시계가 가고, 못 하면 연속 프레임에 같은 stamp가 찍혀 브리지가 중복으로 버린다(Gazebo 입력 끊김).
        while rclpy.ok():
            node.step()
            for _ in range(5):
                rclpy.spin_once(node, timeout_sec=0)
    except KeyboardInterrupt:
        pass
    finally:
        print(node.summary(), file=sys.stderr)
        print(node.speed_table(), file=sys.stderr)
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
