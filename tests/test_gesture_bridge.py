"""양손 방식 다리(team_bridge.TwoHandGestures) 시나리오 테스트 (30 FPS, 가짜 손).

팀 노드 흐름을 흉내 낸다: ResumeGuard 상태(operate/hold/idle)는 테스트가 직접 정하고,
다리가 돌려준 activate/stop을 노드처럼 상태에 반영한다.
"""
from dataclasses import dataclass

import pytest
import numpy as np

from fake_hands import make_hand  # tests/fake_hands.py
from hand_teleop.gesture.team_bridge import (
    ABSENT,
    GRIPPER_CLOSE,
    GRIPPER_OPEN,
    HANDEDNESS_LEFT,
    HANDEDNESS_RIGHT,
    HOLD,
    IDLE,
    MODE_HEIGHT,
    MODE_HOLD,
    MODE_IDLE,
    MODE_MOVE,
    OPERATE,
    GestureConfig,
    TwoHandGestures,
    pinch_ratio,
    to_mirrored,
)

DT = 1 / 30
ASPECT = 4 / 3


@dataclass
class Hand:  # 팀 tracker.Hand와 같은 속성
    x: float
    y: float
    handedness: int
    confidence: float
    landmarks: np.ndarray


def team_hand(gesture, side="Right", x=0.5):
    """팀 노드가 넘기는 모양: 반전 안 한 영상 좌표 + 실제 손 라벨."""
    mirrored = make_hand(gesture, handedness=side, aspect=ASPECT, rng=np.random.default_rng(0))
    pts = mirrored.copy()
    pts[:, 0] = 1.0 - pts[:, 0]
    return Hand(x, 0.4, HANDEDNESS_RIGHT if side == "Right" else HANDEDNESS_LEFT, 0.9, pts)


class Node:
    """팀 노드 흉내: 조작 손 = 오른손(x 0.3), 명령 손 = 왼손(x 0.7)."""

    def __init__(self, cfg=None):
        self.g = TwoHandGestures(ASPECT, cfg=cfg)
        self.t = 0.0
        self.armed = False
        self.control = None
        self.activations = self.stops = 0

    def run(self, cmd_gesture, seconds, control_gesture="palm", state=None):
        r = None
        for _ in range(round(seconds / DT)):
            ctrl = team_hand(control_gesture, "Right", 0.3) if control_gesture else None
            cmd = team_hand(cmd_gesture, "Left", 0.7) if cmd_gesture else None
            hands = [h for h in (ctrl, cmd) if h is not None]
            st = state or (OPERATE if self.armed else IDLE)
            control = ctrl if self.armed else None
            r = self.g.update(self.t, hands, control, st, HANDEDNESS_RIGHT if self.armed else None)
            if r.activate is not None:
                self.armed, self.activations = True, self.activations + 1
                assert r.activate is ctrl  # 샤카가 아닌 손이 조작 손
            if r.stop:
                self.armed, self.stops = False, self.stops + 1
            self.t += DT
        return r


def activated(cfg=None):
    n = Node(cfg)
    n.run("call", 0.6)
    n.run("palm", 0.8)  # 샤카를 0.5초 넘게 풀어야 다음 전환(정지)이 가능, pinch는 0.7초 뒤부터 봄
    return n


def test_unmirror_round_trip():
    h = team_hand("call", "Left")
    pts, side = to_mirrored(h.landmarks, h.handedness)
    assert side == "Left"
    assert np.allclose(pts, make_hand("call", handedness="Left", aspect=ASPECT, rng=np.random.default_rng(0)))


def test_gestures_recognized_from_team_coordinates():
    g = TwoHandGestures(ASPECT)
    for side in ("Right", "Left"):
        for name in ("palm", "fist", "peace", "call"):
            assert g.classify(team_hand(name, side))[0] == name, (side, name)


def test_two_hand_shaka_activates_other_hand():
    n = Node()
    r = n.run("call", 0.4)
    assert n.activations == 0 and r.mode == MODE_IDLE  # 0.5초 전
    n.run("call", 0.2)
    assert n.activations == 1


def test_single_hand_shaka_does_not_activate():
    n = Node()
    n.run("call", 1.0, control_gesture=None)  # 명령 손만 보임: 조작 손이 없어서 활성화 안 함
    assert n.activations == 0


def test_control_hand_shaka_is_ignored_while_operating():
    n = activated()
    r = n.run("palm", 1.0, control_gesture="call")  # 조작 손이 샤카처럼 보여도 정지·HOLD 아님
    assert n.stops == 0 and r.mode == MODE_MOVE


def test_held_shaka_after_activation_holds_until_released():
    n = Node()
    n.run("call", 0.6)
    assert n.activations == 1
    r = n.run("call", 1.0)  # 계속 쥐고 있어도 정지로 다시 넘어가지 않음 (풀었다가 다시 해야 함)
    assert n.stops == 0 and r.mode == MODE_HOLD
    r = n.run(None, 0.3)  # 명령 손을 내리면 조작 시작
    assert r.mode == MODE_MOVE


def test_command_shaka_stops():
    n = activated()
    r = n.run("call", 0.1)
    assert r.mode == MODE_HOLD and n.stops == 0  # 정지 후보: 확정 전에도 위치 고정
    n.run("call", 0.5)
    assert n.stops == 1 and not n.armed
    n.run("call", 1.0)  # 쥔 채로는 다시 활성화되지 않음
    assert n.activations == 1


def test_shaka_flicker_after_stop_does_not_rearm():
    # 웹캠 시험에서 있던 경우: 정지 뒤 샤카를 쥔 채 인식이 0.2초 끊겼다 돌아옴 → 다시 켜지면 안 됨
    n = activated()
    n.run("call", 0.6)
    assert n.stops == 1 and not n.armed
    n.run("call", 0.3)
    n.run("palm", 0.2)  # 인식 끊김 (6프레임)
    n.run("call", 1.0)
    assert n.activations == 1 and not n.armed
    n.run("palm", 0.6)  # 정말로 풂
    n.run("call", 0.6)
    assert n.activations == 2 and n.armed


def test_shaka_held_with_one_hand_still_counts_as_held():
    n = activated()
    n.run("call", 0.6)
    assert n.stops == 1
    n.run("call", 0.6, control_gesture=None)  # 조작 손을 내려도 샤카는 계속 쥐고 있음
    n.run("call", 1.0)  # 두 손이 다시 보여도 쥔 채로는 활성화 안 됨
    assert n.activations == 1


def test_height_while_peace_then_back_to_move():
    n = activated()
    assert n.run("peace", 0.3).mode == MODE_HEIGHT
    assert n.run(None, 0.3).mode == MODE_MOVE  # 명령 손을 내리면 5프레임 뒤 MOVE


def test_pinch_ratio_matches_team_c_formula():
    # 원준 님 p_silmu hand_features: 엄지끝~검지끝 / 손목~중지 뿌리 (픽셀). 맞닿음은 작고, 펴진 손은 크다
    assert pinch_ratio(team_hand("ok", "Left").landmarks, ASPECT) < 0.22
    for name in ("palm", "fist", "peace", "call"):
        assert pinch_ratio(team_hand(name, "Left").landmarks, ASPECT) > 0.30, name


def test_pinch_gripper_with_hold_while_changing():
    # 기본: 조작 손 pinch (12/8 팀 합의)
    n = activated()
    r = n.run(None, 2 * DT, control_gesture="ok")  # 조작 손 엄지·검지 맞닿음
    assert r.mode == MODE_HOLD and r.gripper == GRIPPER_OPEN  # 바뀌는 중: 위치 고정
    r = n.run(None, 0.3, control_gesture="ok")
    assert r.gripper == GRIPPER_CLOSE and r.mode == MODE_MOVE
    r = n.run("peace", 0.3, control_gesture="ok")  # 명령 손 V자 중에도 집은 채로
    assert r.mode == MODE_HEIGHT and r.gripper == GRIPPER_CLOSE
    r = n.run(None, 0.3, control_gesture="palm")  # 벌려도 9프레임으로는 아직 (열기는 12프레임)
    assert r.gripper == GRIPPER_CLOSE and r.mode == MODE_HOLD
    r = n.run(None, 0.2, control_gesture="palm")  # 벌리면 OPEN
    assert r.gripper == GRIPPER_OPEN and r.mode == MODE_MOVE


def test_short_landmark_glitch_does_not_open():
    # 12/8 진단 녹화: 붙인 채 손목을 꺾으면 검지 끝이 5~10프레임 튀어 비율이 OPEN 쪽으로 나왔다 → 열리면 안 됨
    n = activated()
    n.run(None, 0.3, control_gesture="ok")
    n.run(None, 10 * DT, control_gesture="palm")
    r = n.run(None, 0.3, control_gesture="ok")
    assert r.gripper == GRIPPER_CLOSE and r.mode == MODE_MOVE


def test_control_pinch_right_after_v_is_not_delayed():
    # 조작 손 pinch에는 V자·샤카 뒤 0.7초 유예가 없다 (명령 손 손가락이 말리는 문제는 조작 손과 무관)
    n = activated()
    n.run("peace", 0.3)
    r = n.run(None, 0.3, control_gesture="ok")
    assert r.gripper == GRIPPER_CLOSE


def test_command_hand_pinch_ignored_by_default():
    n = activated()
    r = n.run("ok", 0.5)  # 명령 손 pinch는 무시
    assert r.gripper == GRIPPER_OPEN and r.mode == MODE_MOVE


def test_command_hand_option_keeps_old_behavior():
    cfg = lambda: GestureConfig(gripper_hand="command")
    n = activated(cfg())
    r = n.run("ok", 2 * DT)
    assert r.mode == MODE_HOLD and r.gripper == GRIPPER_OPEN
    r = n.run("ok", 0.3)
    assert r.gripper == GRIPPER_CLOSE and r.mode == MODE_MOVE
    r = n.run(None, 0.5)
    assert r.gripper == GRIPPER_CLOSE  # 명령 손을 내려도 마지막 목표 유지
    r = n.run("palm", 0.5, control_gesture="ok")  # 이 방식에서는 조작 손 pinch 무시
    assert r.gripper == GRIPPER_OPEN
    # 웹캠 시험에서 있던 경우: V자를 내리며 손가락이 말리는 중 엄지·검지가 닿음(0.51초) → V자 뒤 0.7초는 pinch 안 봄
    n = activated(cfg())
    n.run("peace", 0.3)
    r = n.run("ok", 0.5)
    assert r.gripper == GRIPPER_OPEN and r.pinch is None
    r = n.run("ok", 0.4)
    assert r.gripper == GRIPPER_CLOSE


def test_pinch_settle_validation():
    with pytest.raises(ValueError):
        GestureConfig(pinch_settle_s=-0.1)
    with pytest.raises(ValueError):
        GestureConfig(gripper_hand="left")
    with pytest.raises(ValueError):
        GestureConfig(pinch_open_frames=0)


def test_pinch_hysteresis_and_five_frames():
    g = TwoHandGestures(ASPECT)
    assert [g._pinch_step(0.20) for _ in range(5)] == [GRIPPER_CLOSE] * 4 + [None]
    assert g.gripper == GRIPPER_CLOSE
    for _ in range(10):  # 0.22~0.30 사이: 직전 값 유지
        assert g._pinch_step(0.26) is None
    assert g.gripper == GRIPPER_CLOSE
    for _ in range(11):  # 열기는 12프레임 (pinch_open_frames)
        g._pinch_step(0.35)
    g._pinch_step(0.10)  # 11프레임 만에 끊기면 처음부터
    for _ in range(11):
        g._pinch_step(0.35)
    assert g.gripper == GRIPPER_CLOSE
    g._pinch_step(0.35)
    assert g.gripper == GRIPPER_OPEN


def test_peace_and_shaka_do_not_open_closed_gripper():
    n = activated(GestureConfig(gripper_hand="command"))
    n.run("ok", 0.3)
    r = n.run("peace", 0.5)  # V자는 엄지·검지가 벌어져 있어도 그리퍼 그대로
    assert r.mode == MODE_HEIGHT and r.gripper == GRIPPER_CLOSE
    r = n.run("call", 0.3)  # 정지 후보 중에도 그대로
    assert r.gripper == GRIPPER_CLOSE


def test_fist_palm_option_still_works():
    n = activated(GestureConfig(gripper_gesture="fist_palm"))
    r = n.run("fist", 2 * DT)
    assert r.mode == MODE_HOLD and r.gripper == GRIPPER_OPEN  # 바뀌는 중
    r = n.run("fist", 0.3)
    assert r.gripper == GRIPPER_CLOSE and r.mode == MODE_MOVE
    r = n.run(None, 0.5)
    assert r.gripper == GRIPPER_CLOSE
    r = n.run("ok", 0.3)  # 이 방식에서는 pinch를 보지 않음
    assert r.gripper == GRIPPER_CLOSE


def test_gripper_frozen_during_guard_hold():
    n = activated()
    r = n.run(None, 0.5, control_gesture="ok", state=HOLD)  # 짧은 끊김 유예 중
    assert r.mode == MODE_HOLD and r.gripper == GRIPPER_OPEN


def test_guard_idle_overrides_everything():
    n = activated()
    n.run("peace", 0.3)
    n.armed = False  # ResumeGuard가 손 소실로 해제
    r = n.run("peace", 0.3)
    assert r.mode == MODE_IDLE and not n.g.height


def test_command_hand_picked_by_side_when_control_lost():
    g = TwoHandGestures(ASPECT)
    left = team_hand("fist", "Left", 0.7)
    assert g.pick_command([left], None, HANDEDNESS_RIGHT) is left
    assert g.pick_command([team_hand("fist", "Right")], None, HANDEDNESS_RIGHT) is None
    r = g.update(0.0, [], None, HOLD, HANDEDNESS_RIGHT)
    assert r.gesture == ABSENT and r.mode == MODE_HOLD


def test_with_team_resume_guard():
    """팀 clutch.ResumeGuard와 노드 순서 그대로: guard.update → 제스처 → 발행 → activate/disarm."""
    from hand_teleop.clutch import ResumeGuard

    guard, g, t = ResumeGuard(), TwoHandGestures(ASPECT), 0.0
    hold_once, modes = False, []

    def frame(cmd_gesture, control=True):
        nonlocal t, hold_once
        ctrl = team_hand("palm", "Right", 0.3) if control else None
        cmd = team_hand(cmd_gesture, "Left", 0.7) if cmd_gesture else None
        hands = [h for h in (ctrl, cmd) if h is not None]
        hand = ctrl if guard.armed else (hands[0] if hands else None)  # 해제 중에는 tracker가 아무 손이나 추적
        state = guard.update(t, hand, False)
        out = HOLD if state == OPERATE and hold_once else state
        hold_once = False
        r = g.update(t, hands, hand if guard.armed else None, out, guard.side)
        if r.activate is not None:
            hold_once = True
            guard.arm(r.activate)
        elif r.stop and guard.armed:
            guard.disarm("stop gesture")
        modes.append(r.mode)
        t += DT
        return r

    for _ in range(18):                      # 명령 손(왼손) 샤카 0.6초 → 오른손이 조작 손
        frame("call")
    assert guard.armed and guard.side == HANDEDNESS_RIGHT
    for _ in range(10):                      # 명령 손을 내리면 MOVE
        r = frame(None)
    assert r.mode == MODE_MOVE
    r = frame(None, control=False)           # 조작 손 1프레임 끊김 → 유예 HOLD
    assert r.mode == MODE_HOLD and guard.armed
    assert frame(None).mode == MODE_MOVE     # 같은 손이 다시 잡히면 재개
    for _ in range(4):                       # 조작 손 4프레임 끊김 → 해제(IDLE)
        r = frame(None, control=False)
    assert r.mode == MODE_IDLE and not guard.armed
    for _ in range(18):                      # 다시 샤카로 활성화
        frame("call")
    for _ in range(18):                      # 샤카를 0.5초 넘게 풀어야 다음 전환
        frame(None)
    for _ in range(18):                      # 샤카 0.6초 → 정지
        r = frame("call")
    assert not guard.armed and frame(None).mode == MODE_IDLE
