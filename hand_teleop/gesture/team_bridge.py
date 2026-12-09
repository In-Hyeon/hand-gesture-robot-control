"""팀 인식 노드(`hand_teleop.ros_node`)에 제스처 판별을 붙이는 다리 — 양손 방식 (12/3 팀 결정).

ROS 없는 순수 Python (팀 규칙: rclpy는 ros_node.py에서만).

역할 나누기 (팀 README "양손 방식"):
- 명령 손: 샤카 0.5초 = 활성화(대기 중) / 정지(조작 중), V자 = 높이 모드.
  활성화 뒤에는 내려도 된다(모드는 MOVE, 그리퍼는 마지막 목표 유지).
- 조작 손: 위치 + 그리퍼(엄지·검지 pinch, 모으면 CLOSE·벌리면 OPEN. 12/8 팀 합의, 이전엔 명령 손).
  gripper_hand="command"면 예전처럼 명령 손 pinch. gripper_gesture="fist_palm"(주먹·손바닥)은 항상 명령 손.

pinch 판별은 원준 님 저장소 p_silmu의 `omx_teleop.input_processing.hand_features`·`DwellHysteresis`와 같은 식:
비율 = 엄지끝(4)~검지끝(8) 거리 / 손목(0)~중지 뿌리(9) 거리 (픽셀 기준, 가로세로 비율 보정),
0.22 미만이면 CLOSE, 0.30 초과면 OPEN, 그 사이는 직전 값 유지(히스테리시스). 확정은 원본의 0.08초 대신
팀 요구사항 5프레임 연속. 바뀌는 중(확정 전)은 HOLD로 위치를 고정한다.
명령 손 pinch일 때만: V자·샤카를 하는 동안과 그만둔 뒤 0.7초(pinch_settle_s: 손가락이 말리며 엄지·검지가
잠깐 닿는 구간)는 그리퍼를 바꾸지 않는다. 조작 손 pinch에는 필요 없다(조작 손은 V자·샤카를 하지 않음).

손 소실·튐·겹침·짧은 끊김 유예는 팀 `ResumeGuard`·`tracker` 한 곳에만 있다(12/2 인현 님 요청). 여기서는
ResumeGuard 결과(operate / hold / idle)를 받아 mode만 정한다.

노드에서 쓰는 모양 (step() 안, guard.update() 뒤):

    g = self.gestures.update(t, self.tracker.hands, hand, out, self.guard.side)
    msg.mode, msg.gripper = g.mode, g.gripper
    ... 발행 ...
    if g.activate is not None: self.activate(g.activate)   # 명령 손이 아닌 손이 조작 손
    if g.stop: self.guard.disarm("stop gesture")

hand 객체는 팀 tracker.Hand (x, y, handedness, confidence, landmarks)와 같은 속성을 가지면 된다.

좌표 규칙: 팀 노드는 영상을 반전하지 않는다. 이 모듈의 규칙은 거울 모드 영상(+ 실제 손 라벨)으로 만들었으므로
판별할 때만 랜드마크 x를 1 - x로 뒤집는다. /hand/state의 x·y는 건드리지 않는다.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .features import normalize_landmarks
from .rules import NONE, RuleConfig, classify_normalized

# hand_teleop_msgs/msg/HandState.msg 상수
MODE_IDLE, MODE_MOVE, MODE_HEIGHT, MODE_HOLD = 0, 1, 2, 3
GRIPPER_OPEN, GRIPPER_CLOSE = 0, 1
HANDEDNESS_UNKNOWN, HANDEDNESS_LEFT, HANDEDNESS_RIGHT = 0, 1, 2
# hand_teleop.clutch 상태 (문자열이 같으면 그대로 넘겨도 된다)
OPERATE, HOLD, IDLE = "operate", "hold", "idle"
ABSENT = "absent"  # 명령 손이 화면에 없음 (제스처 판별 결과와 구분)


def default_roles():
    # 기능 → 제스처 이름. 팀 결정(12/2): 높이 V자, 클러치 샤카. gripper_open/close는 gripper_gesture="fist_palm"일 때만 씀
    # (그리퍼 기본은 pinch: 손바닥 판별이 각도에 따라 불안정해서)
    return {"gripper_open": "palm", "gripper_close": "fist", "height": "peace", "clutch": "call"}


def pinch_ratio(landmarks, aspect: float):
    """엄지끝~검지끝 거리 / 손목~중지 뿌리 거리. x에 aspect를 곱해 픽셀 비율로 맞춘다 (반전과 무관).
    손바닥 크기가 0이거나 값이 이상하면 None."""
    pts = np.asarray(landmarks, dtype=np.float64)[:, :2] * np.array([aspect, 1.0])
    palm = float(np.linalg.norm(pts[0] - pts[9]))
    if not np.all(np.isfinite(pts)) or palm < 1e-6:
        return None
    return float(np.linalg.norm(pts[4] - pts[8])) / palm


def to_mirrored(landmarks, handedness: int):
    """팀 노드 좌표(반전 안 함, 실제 손 라벨) → 판별용 좌표(거울 영상, 실제 손 라벨)."""
    pts = np.array(landmarks, dtype=np.float64)
    pts[:, 0] = 1.0 - pts[:, 0]
    side = {HANDEDNESS_LEFT: "Left", HANDEDNESS_RIGHT: "Right"}.get(int(handedness), "")
    return pts, side


@dataclass
class GestureConfig:
    roles: dict = None
    clutch_hold_s: float = 0.5
    clutch_grace_s: float = 0.15  # 샤카 유지 중 이보다 짧은 끊김(오인식)은 봐준다
    clutch_release_s: float = 0.5  # 전환 뒤 샤카가 이만큼 안 보여야 "풀었다"로 본다. 쥔 채 인식이 잠깐 끊겼다 돌아와도
                                   # 다시 켜지지 않게 (웹캠 시험: 쥔 채 끊김 0.06~0.46초, 일부러 푼 경우 0.54초~)
    stable_frames: int = 5        # 팀 요구사항: 제스처는 5프레임 연속일 때만 실행
    min_gesture_conf: float = 0.3  # 이보다 낮으면 "none" (판단이 애매하면 실행 안 함)
    gripper_gesture: str = "pinch"  # "pinch"(원준 님 p_silmu 방식) | "fist_palm"(roles의 gripper_open/close)
    pinch_close: float = 0.22       # p_silmu hand_control.yaml pinch_close_ratio
    pinch_open: float = 0.30        # p_silmu hand_control.yaml pinch_open_ratio
    pinch_open_frames: int = 12     # 열기(CLOSE → OPEN)만 더 길게 확인. 붙인 채 손목을 꺾거나 돌리면 검지 끝 랜드마크가
                                    # 5~10프레임 튀어 OPEN이 됐다(12/8 진단 녹화: 12프레임이면 잘못 열림 0, 열기 0.4초)
    gripper_hand: str = "control"   # pinch를 볼 손: "control"(조작 손, 12/8 팀 합의) | "command"(명령 손, 이전 방식)
    pinch_settle_s: float = 0.7     # (gripper_hand="command"일 때만) 명령 손이 V자·샤카를 그만둔 뒤 이만큼은 pinch를 안 본다. V자를 내리며 손가락이
                                    # 말리는 중 엄지·검지가 잠깐 닿아 CLOSE가 되지 않게 (웹캠 시험: 0.51초에 닿음, 0.7초면 사라짐)

    def __post_init__(self):
        if self.roles is None:
            self.roles = default_roles()
        if self.gripper_gesture not in ("pinch", "fist_palm"):
            raise ValueError(f"gripper_gesture must be 'pinch' or 'fist_palm', got {self.gripper_gesture!r}")
        if self.gripper_hand not in ("control", "command"):
            raise ValueError(f"gripper_hand must be 'control' or 'command', got {self.gripper_hand!r}")
        if not 0 < self.pinch_close < self.pinch_open:
            raise ValueError("pinch_close < pinch_open 이어야 한다")
        if self.pinch_open_frames < 1:
            raise ValueError("pinch_open_frames >= 1 이어야 한다")
        if self.pinch_settle_s < 0:
            raise ValueError("pinch_settle_s >= 0 이어야 한다")


@dataclass
class GestureResult:
    mode: int                 # MODE_*
    gripper: int              # GRIPPER_*
    activate: object = None   # 이번 프레임에 활성화 → 노드가 activate(이 손) 호출 (조작 손이 될 손)
    stop: bool = False        # 이번 프레임에 정지 제스처 확정 → 노드가 guard.disarm("stop gesture")
    command: object = None    # 이번 프레임에 명령 손으로 본 손 (디버그·미리보기)
    gesture: str = ABSENT     # 명령 손 제스처 (디버그·로그)
    confidence: float = 0.0
    pinch: object = None      # pinch 비율 (gripper_hand 쪽 손, (pinch 방식에서 판별에 쓴 프레임만, 로그용)


class TwoHandGestures:
    def __init__(self, aspect: float, rule_cfg: RuleConfig | None = None, cfg: GestureConfig | None = None):
        self.aspect = aspect  # 영상 너비/높이. 노드가 실제 프레임 크기로 갱신해도 된다
        self.rule_cfg = rule_cfg or RuleConfig()
        self.cfg = cfg or GestureConfig()
        self.reset()

    def reset(self):
        self.gripper = GRIPPER_OPEN   # 처음 값은 OPEN (팀 노드 기본값)
        self.height = False
        self._clutch_start = self._clutch_last = None
        self._clutch_seen = None      # 샤카가 마지막으로 보인 시각 (풀었는지 판단용)
        self._clutch_ready = True     # 샤카로 한 번 전환하면 손을 풀었다가 다시 해야 다음 전환
        self._run, self._run_len = None, 0
        self._shape_last = None       # 명령 손이 V자·샤카였던 마지막 시각 (pinch 전환 유예용)
        self._pinch_reset()

    def _pinch_reset(self):
        self._pinch_cand, self._pinch_n = None, 0

    # ---- 판별 ----
    def classify(self, hand) -> tuple[str, float]:
        pts, side = to_mirrored(hand.landmarks, hand.handedness)
        try:
            r = classify_normalized(normalize_landmarks(pts, side, self.aspect), self.rule_cfg)
        except ValueError:  # 손바닥 크기 0 등 잘못된 랜드마크
            return NONE, 0.0
        return (r.gesture, r.confidence) if r.confidence >= self.cfg.min_gesture_conf else (NONE, r.confidence)

    @staticmethod
    def _same(a, b) -> bool:
        return a is b or (a is not None and b is not None and (a.x, a.y) == (b.x, b.y))

    def pick_command(self, hands, control, side):
        """조작 중 명령 손: 조작 손이 아닌 손이 하나뿐일 때 그 손. 조작 손을 놓친 프레임(유예·겹침)에는
        조작 손 좌우(side)가 아닌 손이 하나뿐일 때만. 여럿이거나 모르면 None (제스처 실행 안 함)."""
        if control is not None:
            rest = [h for h in hands if not self._same(h, control)]
        else:
            rest = [h for h in hands if side is not None and h.handedness != side]
        return rest[0] if len(rest) == 1 else None

    # ---- 시간 안정화 ----
    def _stable(self, g):
        if g == self._run:
            self._run_len += 1
        else:
            self._run, self._run_len = g, 1
        return g if self._run_len >= self.cfg.stable_frames else None

    def _clutch_step(self, t, is_clutch, seen=None) -> tuple[bool, bool]:
        """(샤카 유지 중인가, 이번 프레임에 0.5초가 찼는가). seen: 샤카가 화면에 보이는가(기본 is_clutch).
        대기 중에는 손이 하나뿐이라 활성화 후보가 아니어도 샤카가 보이면 아직 쥐고 있는 것으로 본다."""
        seen = is_clutch if seen is None else seen
        if seen:
            self._clutch_seen = t
        if is_clutch:
            if self._clutch_start is None:
                self._clutch_start = t
            self._clutch_last = t
        elif self._clutch_last is not None and t - self._clutch_last > self.cfg.clutch_grace_s:
            self._clutch_start = self._clutch_last = None  # 유지 끊김 (0.5초를 처음부터 다시 셈)
        if (not self._clutch_ready and not seen
                and (self._clutch_seen is None or t - self._clutch_seen >= self.cfg.clutch_release_s)):
            self._clutch_ready = True  # 진짜로 풀었음 → 다음 전환 가능
        holding = self._clutch_start is not None
        fired = (is_clutch and self._clutch_ready and holding
                 and t - self._clutch_start >= self.cfg.clutch_hold_s)
        if fired:
            self._clutch_ready = False
        return holding, fired

    def _pinch_step(self, ratio):
        """히스테리시스 + 연속 확정(닫기 stable_frames=5, 열기 pinch_open_frames=12). 확정 전이면 바뀌려는 목표, 아니면 None."""
        if ratio is None:
            self._pinch_reset()
            return None
        if ratio < self.cfg.pinch_close:
            want = GRIPPER_CLOSE
        elif ratio > self.cfg.pinch_open:
            want = GRIPPER_OPEN
        else:
            want = self.gripper  # 사이 구간: 직전 값 유지
        if want == self.gripper:
            self._pinch_reset()
            return None
        if want != self._pinch_cand:
            self._pinch_cand, self._pinch_n = want, 0
        self._pinch_n += 1
        if self._pinch_n >= (self.cfg.pinch_open_frames if want == GRIPPER_OPEN else self.cfg.stable_frames):
            self.gripper = want
            self._pinch_reset()
            return None
        return want

    def clutch_progress(self, t: float) -> float:
        """샤카 유지가 얼마나 찼는지 0~1 (미리보기 게이지용)."""
        if self._clutch_start is None or not self._clutch_ready:
            return 0.0
        return min((t - self._clutch_start) / self.cfg.clutch_hold_s, 1.0)

    # ---- 메인 ----
    def update(self, t: float, hands, control, state: str, side: int | None = None) -> GestureResult:
        """t: 초, hands: 이번 프레임 손 전체(tracker.hands), control: 추적 중인 조작 손(없으면 None),
        state: 이번 프레임 ResumeGuard 결과(활성화 직후 HOLD 반영한 값), side: guard.side (조작 손 좌우)."""
        roles = self.cfg.roles
        hands = list(hands or [])

        if state == IDLE:
            # 대기: 샤카 하는 손이 명령 손, 다른 한 손이 조작 손 후보. 손이 정확히 두 개일 때만 활성화한다
            self.height = False
            self._run, self._run_len = None, 0
            self._pinch_reset()
            labeled = [(h, *self.classify(h)) for h in hands]
            shaka = [x for x in labeled if x[1] == roles["clutch"]]
            cmd = shaka[0] if len(shaka) == 1 else None
            target = None
            if cmd is not None and len(hands) == 2:
                target = next(h for h in hands if h is not cmd[0])
            _, fired = self._clutch_step(t, target is not None, seen=bool(shaka))
            res = GestureResult(MODE_IDLE, self.gripper, command=cmd[0] if cmd else None,
                                gesture=cmd[1] if cmd else (labeled[0][1] if len(labeled) == 1 else ABSENT),
                                confidence=cmd[2] if cmd else 0.0)
            if fired:
                res.activate = target
                self._shape_last = t  # 방금까지 샤카 → 손을 푸는 동안 pinch 안 봄
            return res

        # 조작 중 (OPERATE / HOLD): 명령 손 제스처 + 조작 손 pinch(gripper_hand="control")
        cmd = self.pick_command(hands, control, side)
        g, conf = self.classify(cmd) if cmd is not None else (ABSENT, 0.0)
        stable = self._stable(g)
        holding, fired = self._clutch_step(t, g == roles["clutch"])
        res = GestureResult(MODE_HOLD, self.gripper, command=cmd, gesture=g, confidence=conf)
        pinch = self.cfg.gripper_gesture == "pinch"
        if g in (roles["height"], roles["clutch"]):
            self._shape_last = t
        if pinch and self.cfg.gripper_hand == "control":
            if control is not None:
                res.pinch = pinch_ratio(control.landmarks, self.aspect)
        else:
            settling = self._shape_last is not None and t - self._shape_last < self.cfg.pinch_settle_s
            if pinch and cmd is not None and g not in (roles["height"], roles["clutch"]) and not settling:
                res.pinch = pinch_ratio(cmd.landmarks, self.aspect)  # V자·샤카에서 손을 바꾸는 중(settling)엔 None
        if fired or state == HOLD or holding:
            self._pinch_reset()   # 위치·그리퍼 고정 중에는 pinch 후보도 버린다
        if fired:
            res.stop = True       # 정지 확정. 노드가 disarm → 다음 프레임부터 IDLE
            self.height = False
            return res
        if state == HOLD:
            return res            # 짧은 끊김·겹침·활성화 직후: 위치 고정, 그리퍼 고정(12/2 결정)
        if holding:
            return res            # 정지 후보: 0.5초 확정 전이라도 바로 위치 고정

        # 높이 모드: V자를 하고 있는 동안만 (5프레임 연속으로 V자가 아니면, 명령 손을 내려도 MOVE로)
        if stable == roles["height"]:
            self.height = True
        elif stable is not None:
            self.height = False

        # 그리퍼: 5프레임 연속일 때만 바꾼다. 바뀌는 중(다른 그리퍼 목표가 보이는데 아직 확정 전)은 HOLD
        if pinch:
            target = self._pinch_step(res.pinch)
        else:
            if stable == roles["gripper_open"]:
                self.gripper = GRIPPER_OPEN
            elif stable == roles["gripper_close"]:
                self.gripper = GRIPPER_CLOSE
            target = {roles["gripper_open"]: GRIPPER_OPEN, roles["gripper_close"]: GRIPPER_CLOSE}.get(g)
        res.gripper = self.gripper
        if target is not None and target != self.gripper:
            return res
        res.mode = MODE_HEIGHT if self.height else MODE_MOVE
        return res
