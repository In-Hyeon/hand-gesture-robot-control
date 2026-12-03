"""인식 노드: 웹캠 → HandTracker → /hand/state (hand_teleop_msgs/HandState).

rclpy는 이 파일에서만 import한다. 손 좌표 로직은 tracker.py(순수 Python)에 있다.

    source /opt/ros/jazzy/setup.bash && source install/setup.bash
    .venv-ros/bin/python -m hand_teleop.ros_node
    .venv-ros/bin/python -m hand_teleop.ros_node --ros-args -p mode_when_tracking:=move

최소 버전(v0): 제스처 판별이 아직 없어서 mode·gripper는 임시값이다.
- mode: 무장(armed) 상태이고 손이 보이면 `mode_when_tracking` 값, 유예 중이면 HOLD, 아니면 IDLE.
  기본값 idle. 제어부 연동 시험에는 move로 켜면 "손 따라 움직임"을 확인할 수 있다.
- 재개 보호 (clutch.py ResumeGuard): 시작할 때, 그리고 손을 놓치거나 위치가 튀면 무장이 풀린다.
  손이 다시 보여도 IDLE이고, 손이 보이는 상태에서 활성화해야 다시 조작 모드가 나간다(안전 규칙 "재개는 클러치 또는 버튼으로만").
  활성화 제스처가 붙기 전까지는 서비스로 활성화한다:
    ros2 service call /hand/activate std_srvs/srv/Trigger
- 짧은 끊김 유예: 무장 중 손을 `grace_frames`(기본 2) 프레임 이하·`grace_s`(기본 0.1)초 이하로 놓치면
  해제하지 않고 hand_detected=false + mode=HOLD로 기다린다. 활성화한 손(좌우 같음)이 놓친 위치에서 max_jump 이내로
  다시 잡히면 그대로 재개한다. 끄려면 -p grace_frames:=0.
- 활성화한 손 고정: 무장 중에는 활성화할 때의 좌우 손만 추적한다. 반대 손만 보이면 손 소실로 본다.
  시뮬레이션 연동 시험에서 매번 부르기 번거로우면 -p auto_resume:=true (손이 다시 보이면 바로 재개, 실물에서는 쓰지 않는다).
- min_confidence: MediaPipe의 손 검출·존재·추적 임계값. 이보다 낮은 손은 MediaPipe가 버려서
  hand_detected=false(→ IDLE)가 된다. 메시지의 confidence(좌우 판별 점수)는 항상 0.5 이상이라
  그 값과 비교하는 방식으로는 일시정지가 걸리지 않는다.
- gripper: 항상 OPEN.

미리보기: -p preview:=true면 카메라 화면 창을 띄운다(거울 반전 표시, 저장 안 함). 창에서 Space = 활성화.
    양손 방식 시험용(제스처가 붙기 전): o = 명령 손 샤카 대신. 조작 손을 화면에 두고 다른 손으로 o를 누른 뒤
    5초 안에 그 손(명령 손, 파랑 원)을 올려 두 손이 0.5초 보이면 조작 손으로 활성화. x = 정지.
    손 점검·시연용. 화면 표시에 프레임당 1~2ms가 더 든다.

필터: `filter` 파라미터로 none / ma / deadzone / oneeuro 중 선택 (기본 none = 원본 좌표).
    .venv-ros/bin/python -m hand_teleop.ros_node --ros-args -p filter:=oneeuro -p oneeuro_beta:=10.0
- 손을 놓치면 필터를 초기화한다. 다시 잡힌 첫 프레임은 원본 그대로 나간다.
- 한 프레임에 max_jump(정규화 단위)보다 멀리 튀면 다른 손으로 넘어간 것으로 보고
  그 프레임을 IDLE로 내고 필터를 초기화한다. 제어부는 IDLE → MOVE에서 기준점을 새로 잡으므로 로봇이 튀지 않는다.
- 필터 전 원본 위치는 /hand/raw (geometry_msgs/PointStamped, 같은 stamp·단위, 손이 잡힌 프레임만)로 따로 낸다.
  필터를 켠 채 rosbag2로 녹화해도 원본이 남는다. 제어에는 쓰지 않는다 (hand_teleop_msgs/README.md).
"""
import math
import sys
import time

import cv2
import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_srvs.srv import Trigger

from hand_teleop_msgs.msg import HandState
from hand_teleop.camera import actual_settings, open_camera
from hand_teleop.clutch import HOLD, IDLE, OPERATE, ResumeGuard
from hand_teleop.filters import make_filter
from hand_teleop.tracker import HandTracker

MODES = {"idle": HandState.MODE_IDLE, "move": HandState.MODE_MOVE,
         "height": HandState.MODE_HEIGHT, "hold": HandState.MODE_HOLD}


class HandStateNode(Node):
    def __init__(self):
        super().__init__("hand_state_node")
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

        filter_name = p("filter", "none").value
        filter_params = {
            "ma": {"window": p("ma_window", 5).value},
            "deadzone": {"radius": p("deadzone_radius", 0.003).value},
            "oneeuro": {"min_cutoff": p("oneeuro_min_cutoff", 1.0).value,
                        "beta": p("oneeuro_beta", 10.0).value,
                        "d_cutoff": p("oneeuro_d_cutoff", 1.0).value},
        }.get(filter_name, {})
        self.filter = make_filter(filter_name, **filter_params)
        # 30fps에서 0.1/프레임 = 초당 영상 너비 3배. 정상적인 손 이동보다 훨씬 빠르다
        self.max_jump = p("max_jump", 0.1).value
        self.raw_prev: tuple[float, float] | None = None  # 직전 프레임 원본 기준점 (튐 판정용, 손이 없으면 None)

        self.auto_resume = p("auto_resume", False).value
        self.guard = ResumeGuard(auto_resume=self.auto_resume, grace_frames=p("grace_frames", 2).value,
                                 grace_s=p("grace_s", 0.1).value, max_jump=self.max_jump)
        self.hand_last = None  # 이번 프레임에 잡힌 손 (활성화 요청 때 좌우 기록용)
        self.preview = p("preview", False).value
        self.other_until = None  # 미리보기 o 키: 이 시각(perf_counter)까지 두 손을 기다린다
        self.two_since = None    # 두 손이 연속으로 보이기 시작한 시각
        self.create_service(Trigger, "/hand/activate", self.on_activate)

        qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=1)
        self.pub = self.create_publisher(HandState, "/hand/state", qos)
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
        - 버튼(/hand/activate, 미리보기 Space): 지금 추적 중인 손(hand_last)
        - 양손 방식 제스처(제스처 판별 파트): 명령 손이 샤카를 0.5초 유지하면 다른 손(self.tracker.others 중 하나).
          step() 사이(발행 뒤)에 부른다. 정지 제스처는 self.guard.disarm("stop gesture")."""
        if hand is None:
            return False
        self.tracker.follow(hand)
        return self.guard.arm(hand)

    def on_activate(self, request, response):
        """/hand/activate (std_srvs/Trigger). 손이 보일 때만 무장. 다음 프레임부터 조작 모드가 나간다."""
        response.success = self.activate(self.hand_last)
        response.message = "armed" if response.success else "no hand: show your hand first"
        self.get_logger().info(f"/hand/activate: {response.message}")
        return response

    def step(self) -> bool:
        ok, frame = self.cap.read()
        stamp = self.get_clock().now()  # 프레임 획득 직후. 드라이버 버퍼 지연은 240fps 촬영으로 따로 잰다
        if not ok:
            # 발행하지 않는다: 제어부가 0.2초 끊김으로 "인식부 이상"을 감지해야 한다.
            # 카메라가 빠졌을 때 CPU를 100% 쓰며 헛도는 것을 막으려고 잠깐 쉰다.
            self.read_fail += 1
            self.get_logger().warn("camera read failed", throttle_duration_sec=2.0)
            time.sleep(0.01)
            return False
        t_proc = time.perf_counter()
        hand = self.tracker.process(frame, int((t_proc - self.t0) * 1000), side=self.guard.side)
        self.hand_last = hand
        t = stamp.nanoseconds * 1e-9
        if self.tracker.ambiguous:
            if self.last_overlap != self.n - 1:  # 겹침이 시작된 프레임만 근거를 남긴다
                self.get_logger().info(f"hands overlapped ({self.tracker.ambiguous_info}): holding")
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
        state = self.guard.update(t, hand, jumped)
        msg.mode = {OPERATE: self.mode_tracking, HOLD: HandState.MODE_HOLD}.get(state, HandState.MODE_IDLE)
        if self.state == HOLD and state == OPERATE:
            self.grace_ok += 1
            self.get_logger().info("resumed after short dropout (grace)")
        if was_armed and not self.guard.armed:
            self.grace_fail += self.state == HOLD
            why = self.guard.reason + (", hands overlapped" if self.n - self.last_overlap <= 3 else "")
            self.get_logger().info(f"disarmed ({why}): call /hand/activate to resume")
        self.state = state
        msg.x, msg.y = self.last_x, self.last_y
        self.pub.publish(msg)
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
        """미리보기 창. 거울 반전해서 보여 준다(화면의 오른쪽 = 내 오른쪽). Space = 활성화."""
        h, w = frame.shape[:2]
        armed = self.guard.armed
        gray = (160, 160, 160)
        # 정규화가 너비 기준이라 y도 w를 곱한다.
        # 조작 중: 조작 손 원본(빨강)·필터 출력(초록), 다른 손(명령 손 후보) 파랑.
        # 해제 중: 조작 손이 정해지지 않았으므로(활성화할 때 정해진다) 모든 손을 회색으로만 표시
        for c in self.tracker.others:
            cv2.circle(frame, (int(c.x * w), int(c.y * w)), 8, (255, 128, 0) if armed else gray, 2)
        if hand is not None:
            if armed:
                cv2.circle(frame, (int(hand.x * w), int(hand.y * w)), 6, (0, 0, 255), -1)
                cv2.circle(frame, (int(msg.x * w), int(msg.y * w)), 4, (0, 255, 0), -1)
            else:
                cv2.circle(frame, (int(hand.x * w), int(hand.y * w)), 8, gray, 2)
        frame = cv2.flip(frame, 1)
        mode = {v: k.upper() for k, v in MODES.items()}[msg.mode]
        lock = {HandState.HANDEDNESS_LEFT: "LEFT", HandState.HANDEDNESS_RIGHT: "RIGHT"}.get(self.guard.side, "-")
        color = {"MOVE": (0, 200, 0), "HEIGHT": (0, 200, 0), "HOLD": (0, 200, 255)}.get(mode, (0, 0, 255))
        status = f"{mode}  control={lock}" if armed else f"{mode}  not armed (control hand set on activation)"
        cv2.putText(frame, status, (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, color, 2)
        if self.other_until is not None:
            # 명령 손 샤카 0.5초 대신: o를 누른 뒤 5초 안에 두 손이 0.5초 연속으로 보이면,
            # 나중에 올린 손(파랑)을 명령 손으로 보고 먼저 있던 추적 중인 손을 조작 손으로 정한다
            now = time.perf_counter()
            two = hand is not None and len(self.tracker.others) == 1
            self.two_since = (self.two_since or now) if two else None
            if self.two_since is not None and now - self.two_since >= 0.5:
                ok = self.activate(self.hand_last)
                side = {HandState.HANDEDNESS_LEFT: "LEFT", HandState.HANDEDNESS_RIGHT: "RIGHT"}.get(
                    self.guard.side, "-")
                self.get_logger().info(f"o: {f'armed (two-hand), control hand {side}' if ok else 'failed'}")
                self.other_until = self.two_since = None
            elif now > self.other_until:
                self.get_logger().info("o: failed: two hands not seen for 0.5s within 5s")
                self.other_until = self.two_since = None
            else:
                cv2.putText(frame, f"show both hands: {self.other_until - now:.1f}s", (10, 65),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 128, 0), 2)
        cv2.putText(frame, "Space: activate  o: two-hand activate (5s)  x: stop", (10, h - 15),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)
        cv2.imshow("hand_state_node", frame)
        key = cv2.waitKey(1) & 0xFF
        if key == ord(" "):
            ok = self.activate(self.hand_last)
            self.get_logger().info(f"Space: {'armed' if ok else 'no hand: show your hand first'}")
        elif key == ord("o"):  # 양손 방식 시험용: 명령 손 샤카 대신. 3초 안에 명령 손을 올리면 추적 중인 손으로 활성화
            self.other_until, self.two_since = time.perf_counter() + 5.0, None
        elif key == ord("x"):  # 정지 제스처 대신
            if self.guard.armed:
                self.guard.disarm("stop (x key)")
                self.get_logger().info("disarmed (stop, x key): call /hand/activate to resume")

    def summary(self) -> str:
        dt = time.perf_counter() - self.t0
        n = max(self.n, 1)
        return (f"{self.n} frames in {dt:.1f}s = {self.n / dt:.1f} FPS avg, "
                f"process {self.proc_ms_sum / n:.1f} ms/frame, hand seen {self.seen}/{self.n}, "
                f"read failures {self.read_fail}, jumps {self.jumps}, "
                f"grace resumed {self.grace_ok} / expired {self.grace_fail}, "
                f"other hand while armed: {self.other_events} times / {self.other_seen} frames, "
                f"hands overlapped {self.overlap_frames} frames, idle tracking switches {self.idle_switches}")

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
        while rclpy.ok():
            node.step()
            rclpy.spin_once(node, timeout_sec=0)
    except KeyboardInterrupt:
        pass
    finally:
        print(node.summary(), file=sys.stderr)
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
