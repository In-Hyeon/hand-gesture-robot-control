"""ROS 없이 웹캠으로 제스처 + 재개 보호를 확인하는 미리보기 (Windows·Ubuntu 공통).

ros_node.HandStateNode.step()과 같은 순서로 부른다: tracker → 튐 판정 → 겹침 대기 → ResumeGuard → 제스처 →
(발행 자리) → 활성화·정지 반영. 떨림 필터·로그 집계·auto_resume은 뺐다. /hand/state에 나갈 mode·gripper를 화면에 보여 준다.

    python tools/gesture_preview.py --cam 1            # ZIO 웹캠
    python tools/gesture_preview.py --cam 0 --log runs/preview.csv   # 프레임 로그 + 처리 속도(runs/preview_perf.csv)
    python tools/gesture_preview.py --cam 0 --guide --steps 3-8,11-15 --log runs/redo.csv     # 가이드 일부 단계만 다시
    python tools/gesture_preview.py --cam 0 --trials all --participant T02 --condition front_50cm --log runs/T02_trials.csv   # 평가 시행 (결과는 runs/T02_trials_trials.csv)

창 키: Space = 정지(12/5 팀 결정: Space는 정지 전용), a = 지금 추적 중인 손으로 활성화("조종 시작" 버튼 대신),
q/Esc = 종료.
카메라 영상은 저장하지 않는다(데이터 규칙: 원본 영상 대신 기록만). 남는 것은 --log CSV뿐.
명령 손 샤카 0.5초 = 활성화(두 손이 보일 때 샤카가 아닌 손이 조작 손) / 정지, V자 = 높이,
조작 손 엄지·검지 모으기(pinch) = 그리퍼 CLOSE, 벌리기 = OPEN (12/8 팀 합의, 명령 손 pinch는 무시).
--gripper fist_palm이면 명령 손 주먹 = CLOSE, 손바닥 = OPEN.
조작 손이 화면 가장자리에 머물면 로봇이 그쪽으로 계속 움직인다(#27). 손을 뺄 때는 빠르게.
화면은 거울 반전(내 오른손이 화면 오른쪽). 빨강 = 조작 손, 파랑 = 명령 손, 회색 = 해제 중인 손.
"""
import argparse
import csv
import math
import sys
import time
from dataclasses import replace
from pathlib import Path

import cv2

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from hand_teleop.camera import actual_settings, open_camera  # noqa: E402
from hand_teleop.clutch import HOLD, IDLE, OPERATE, ResumeGuard  # noqa: E402
from hand_teleop.gesture.team_bridge import (  # noqa: E402
    GRIPPER_CLOSE, MODE_HEIGHT, MODE_HOLD, MODE_IDLE, MODE_MOVE, GestureConfig, TwoHandGestures, pinch_ratio)
from hand_teleop.gesture.perf import TARGET_FPS, perf_stats  # noqa: E402
from hand_teleop.gesture.trials import TrialRunner, build_plan  # noqa: E402
from hand_teleop.tracker import HandTracker  # noqa: E402

# 가이드 녹화 (--guide): 한 단계씩 진행. 오른손 = 조작 손, 왼손 = 명령 손.
# 단계마다: 준비 PREP_S초(다음 동작 읽기) → 동작 중 → 기대 상태가 단계별 시간만큼 연속으로 맞으면 자동으로 다음 단계.
# 확인될 때까지는 시간 제한 없이 기다린다. 키(손을 떼면 해제되므로 보조용): n = 지금 단계 끝내기/준비 건너뛰기,
# b = 이 단계 다시, q = 종료. 로그 step 열: 준비 중 = "번호p", 동작 중 = 번호 (1부터).
# 판정(12/6 다시 짬): "단계 동안 한 번이라도 나왔나"가 아니라 "지금 프레임이 기대 상태인가"가 정한 시간만큼 연속이어야 통과.
# 12/6 녹화에서 해제 → 샤카로 다시 켬 → MOVE 한 번만으로 4·6단계가 통과했고, 12단계는 1초 만에 지나갔음.
# check(st, fr): st = 이 단계(준비 시작부터) 통계, fr = 이번 프레임. 조작 중 다시 켜지면 seg_* 통계는 처음부터.
PREP_S = 3.0
CALL_RECENT_S = 0.5  # 샤카가 이 시간 안에 보였으면 "샤카 유지 중" (인식 깜빡임 0.06~0.46초)


def _seq(modes, *want):
    """modes 안에 want가 이 순서로 나왔는지."""
    i = 0
    for m in modes:
        if i < len(want) and m == want[i]:
            i += 1
    return i == len(want)


NEEDS_ARMED = {4, 5, 6, 7, 8, 9, 12, 13}  # 조작 중이어야 하는 단계 (해제되면 카드에 안내)
GUIDE = [  # (지시, 기대 결과, 지금 맞는가(st, fr), 연속 유지 초)
    ("두 손을 편하게 보이기 (아무 모양)", "IDLE 유지 (활성화 안 됨)",
     lambda st, fr: not st["armed_any"] and fr["nh"] == 2, 3.0),
    ("왼손만 올려서 샤카 유지 (오른손은 내린 채)", "IDLE 유지 (조작 손이 없어서)",
     lambda st, fr: not st["armed_any"] and fr["nh"] == 1 and fr["call"], 3.0),
    ("두 손 올리고 왼손 샤카 유지", "켜짐, 쥐고 있는 동안 HOLD",
     lambda st, fr: fr["armed"] and fr["nh"] == 2 and fr["mode"] == "HOLD" and fr["cmd"] == "call", 1.0),
    ("왼손 내리고, 오른손을 천천히 좌우·상하로", "MOVE (2초 이어서)",
     lambda st, fr: fr["armed"] and fr["mode"] == "MOVE" and fr["cmd"] == "absent", 2.0),
    ("왼손 V자 유지, 오른손은 위아래로", "HEIGHT",
     lambda st, fr: fr["mode"] == "HEIGHT" and fr["cmd"] == "peace", 1.5),
    ("V자를 내리기 (오른손은 그대로)", "HEIGHT → MOVE (다시 켜지 않고)",
     lambda st, fr: _seq(st["seg_modes"], "HEIGHT", "MOVE") and fr["mode"] == "MOVE" and fr["cmd"] != "peace", 1.5),
    ("오른손 엄지·검지 끝을 붙여 유지 (pinch, 왼손은 내린 채)", "OPEN → CLOSE, 그다음 MOVE",
     lambda st, fr: st["seg_grip0"] == 0 and fr["grip"] == 1 and fr["mode"] == "MOVE", 1.0),
    ("오른손 엄지·검지를 벌려 유지", "CLOSE → OPEN, 그다음 MOVE (떼고 0.4초 뒤)",
     lambda st, fr: st["seg_grip0"] == 1 and fr["grip"] == 0 and fr["mode"] == "MOVE", 1.0),
    ("왼손 올려 엄지·검지 붙이기 (오른손은 벌린 채 그대로)", "변화 없음 (MOVE, gripper 그대로)",
     lambda st, fr: (st["seg_cmd_pinch"] < PINCH_CLOSE and st["seg_grips"] == {st["seg_grip0"]}
                     and fr["armed"] and fr["mode"] == "MOVE"), 1.0),
    ("오른손을 빠르게 화면 밖으로 빼기 (왼손도 내린 채)", "IDLE (손 놓침으로 해제)",
     lambda st, fr: st["lost"] > 0 and not fr["armed"] and fr["nh"] == 0, 1.0),
    ("두 손 올리고 왼손 샤카 유지 → 다시 켜기", "켜짐",
     lambda st, fr: st["activated"] > 0 and fr["armed"], 1.0),
    ("왼손 내리고 오른손 움직이기", "MOVE (2초 이어서)",
     lambda st, fr: fr["armed"] and fr["mode"] == "MOVE" and fr["cmd"] == "absent", 2.0),
    ("시작하면 두 손을 교차했다가 제자리로", "겹침 확인 HOLD → MOVE 재개",
     lambda st, fr: st["seg_overlap"] > 0 and fr["armed"] and fr["mode"] == "MOVE", 1.0),
    ("왼손 올려서 샤카 유지 → 정지", "정지 → IDLE",
     lambda st, fr: st["stopped"] > 0 and not fr["armed"], 1.0),
    ("샤카를 계속 쥐고 있기 (두 손 다 보이게)", "IDLE 유지 (다시 켜지지 않음)",
     lambda st, fr: st["activated"] == 0 and not fr["armed"] and fr["nh"] == 2 and fr["call"], 3.0),
]


def parse_steps(text, n):
    """"3-8,11-15" → [2, 3, ..., 7, 10, ..., 14] (0부터). 범위 밖·중복은 오류."""
    out = []
    for part in text.split(","):
        lo, _, hi = part.strip().partition("-")
        lo, hi = int(lo), int(hi or lo)
        if not 1 <= lo <= hi <= n:
            raise SystemExit(f"--steps: {part!r} (1~{n})")
        out += [i - 1 for i in range(lo, hi + 1)]
    if len(set(out)) != len(out):
        raise SystemExit("--steps: 같은 단계가 두 번 있음")
    return out


# 되돌릴 수 없는 실패: 이 조건이 되면 그 단계는 X로 기록하고 다음으로 (12/6 재녹화에서 15단계가 다시 켜진 뒤
# "이 단계에서 켜진 적 없음"을 영원히 만족 못 해 끝나지 않았음)
FAIL_IF = {
    1: ("켜짐", lambda st: st["armed_any"]),
    2: ("켜짐", lambda st: st["armed_any"]),
    15: ("다시 켜짐", lambda st: st["activated"] > 0),
}


# --gripper fist_palm일 때 GUIDE 7·8·9번 (그리퍼가 명령 손 주먹·손바닥, 조작 손 모양은 무시)
FIST_PALM_SAY = {6: "왼손 주먹 유지", 7: "왼손 손바닥(다섯 손가락 쫙) 유지"}
FIST_PALM_STEP9 = ("오른손 모양 바꾸기: 주먹 → pinch → 손바닥 (왼손은 내린 채)", "변화 없음 (MOVE, gripper 그대로)",
                   lambda st, fr: ({"fist", "palm"} <= st["seg_ctrl"] and st["seg_grips"] == {st["seg_grip0"]}
                                   and fr["armed"] and fr["mode"] == "MOVE"), 1.0)
PINCH_CLOSE = GestureConfig().pinch_close  # 9단계: 명령 손 pinch가 이 값 아래로 내려간 적이 있어야 통과

_FONTS = {}  # 크기별 글꼴 (매 프레임 파일을 다시 읽지 않게)


def put_korean(img, lines, org, size=22):
    """cv2.putText는 한글을 못 그려서 Pillow로 그린다. 글꼴이 없으면 None을 돌려준다."""
    try:
        import numpy as np
        from PIL import Image, ImageDraw, ImageFont
        font = _FONTS.get(size)
        if font is None:
            for f in ("C:/Windows/Fonts/malgunbd.ttf", "/usr/share/fonts/truetype/nanum/NanumGothicBold.ttf",
                      "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc"):
                if Path(f).exists():
                    font = _FONTS[size] = ImageFont.truetype(f, size)
                    break
        if font is None:
            return None
        pil = Image.fromarray(cv2.cvtColor(img, cv2.COLOR_BGR2RGB))
        d = ImageDraw.Draw(pil)
        x, y = org
        for text, color in lines:
            d.text((x, y), text, font=font, fill=color, stroke_width=2, stroke_fill=(0, 0, 0))
            y += size + 8
        return cv2.cvtColor(np.asarray(pil), cv2.COLOR_RGB2BGR)
    except ImportError:
        return None


def _font(size, bold=True):
    key = (size, bold)
    if key not in _FONTS:
        from PIL import ImageFont
        names = (("C:/Windows/Fonts/malgunbd.ttf" if bold else "C:/Windows/Fonts/malgun.ttf"),
                 "/usr/share/fonts/truetype/nanum/NanumGothicBold.ttf",
                 "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc")
        _FONTS[key] = next((ImageFont.truetype(f, size) for f in names if Path(f).exists()), None)
    return _FONTS[key]


def guide_card(img, idx, total, say, expect, status, hint):
    """화면 아래 반투명 카드: 단계 배지 + 지시 한 줄, 상태 점 + 기대 결과, 키 안내, 얇은 진행 막대.
    status: "ready"(회색) / "wait"(주황) / "ok"(초록). Pillow·한글 글꼴이 없으면 None."""
    try:
        import numpy as np
        from PIL import Image, ImageDraw
    except ImportError:
        return None
    big, mid, small = _font(16), _font(13, bold=False), _font(11, bold=False)
    if big is None:
        return None
    H, W = img.shape[:2]
    base = Image.fromarray(cv2.cvtColor(img, cv2.COLOR_BGR2RGB)).convert("RGBA")
    layer = Image.new("RGBA", base.size, (0, 0, 0, 0))
    d = ImageDraw.Draw(layer)
    x0, y0, x1, y1 = 14, H - 92, W - 14, H - 14
    d.rounded_rectangle((x0, y0, x1, y1), radius=14, fill=(16, 16, 22, 210))
    accent = {"ready": (150, 150, 160), "wait": (255, 176, 70), "ok": (80, 220, 140)}[status]
    badge = f"{idx}/{total}"
    bw = d.textlength(badge, font=small) + 16
    d.rounded_rectangle((x0 + 12, y0 + 11, x0 + 12 + bw, y0 + 29), radius=9, fill=(255, 255, 255, 40))
    d.text((x0 + 20, y0 + 13), badge, font=small, fill=(230, 230, 235, 255))
    d.text((x0 + 22 + bw, y0 + 9), say, font=big, fill=(255, 255, 255, 255))
    d.ellipse((x0 + 14, y0 + 41, x0 + 23, y0 + 50), fill=accent + (255,))
    label = {"ready": "기대", "wait": "아직", "ok": "확인됨"}[status]
    d.text((x0 + 30, y0 + 37), f"{label}  ·  {expect}", font=mid, fill=accent + (255,))
    d.text((x0 + 14, y0 + 58), hint, font=small, fill=(170, 170, 180, 255))
    bar_w = (x1 - x0 - 28) * (idx - (0 if status != "ready" else 1)) / total
    d.rounded_rectangle((x0 + 14, y1 - 6, x1 - 14, y1 - 4), radius=1, fill=(255, 255, 255, 35))
    if bar_w > 0:
        d.rounded_rectangle((x0 + 14, y1 - 6, x0 + 14 + bar_w, y1 - 4), radius=1, fill=accent + (230,))
    out = Image.alpha_composite(base, layer).convert("RGB")
    return cv2.cvtColor(np.asarray(out), cv2.COLOR_RGB2BGR)


MODE_NAME = {MODE_IDLE: "IDLE", MODE_MOVE: "MOVE", MODE_HEIGHT: "HEIGHT", MODE_HOLD: "HOLD"}
MODE_COLOR = {MODE_IDLE: (0, 0, 255), MODE_MOVE: (0, 200, 0), MODE_HEIGHT: (255, 160, 0), MODE_HOLD: (0, 200, 255)}
SIDE = {1: "L", 2: "R"}


class Preview:
    def __init__(self, max_jump=0.1, grace_frames=2, grace_s=0.1, gripper="pinch"):
        self.max_jump = max_jump
        self.guard = ResumeGuard(grace_frames=grace_frames, grace_s=grace_s, max_jump=max_jump)
        self.tracker = HandTracker(near=max_jump, recent_frames=grace_frames)
        self.gestures = TwoHandGestures(aspect=4 / 3, cfg=GestureConfig(gripper_gesture=gripper))
        self.raw_prev = None
        self.hold_once = False
        self.hand = None
        self.log = []  # 이벤트 (화면 아래에 최근 것 표시)
        self.track_ms = self.gesture_ms = 0.0  # 이번 프레임 처리 시간 (_perf.csv)
        self.fev = set()  # 이번 프레임 이벤트: activated / lost / overlap_ok / stopped (가이드 판정용)
        self.refused = ""  # 마지막 활성화 거부 이유 (두 손이 같은 좌우)

    def event(self, t, text):
        self.log.append((t, text))
        print(f"{t:8.2f}s  {text}")

    def activate(self, hand):
        """ros_node.activate()와 같다: 이 손을 조작 손으로 고정, 다음 프레임 하나는 HOLD.
        좌우는 최근 10프레임 다수결(tracker.stable_label), 두 손이 같은 좌우면 활성화 거부(#12)."""
        if hand is None:
            return False
        label = self.tracker.stable_label(hand)
        others = [c for c in self.tracker.hands if (c.x, c.y) != (hand.x, hand.y)]
        if any(self.tracker.stable_label(c) == label for c in others):
            self.refused = f"both hands labeled {SIDE.get(label, '?')}"
            return False
        if label != hand.handedness:
            hand = replace(hand, handedness=label)
        self.tracker.follow(hand)
        self.raw_prev = (hand.x, hand.y)
        self.hold_once = True
        return self.guard.arm(hand)

    def step(self, frame, t):
        g_ = self.guard
        self.fev = set()
        c0 = time.perf_counter()
        hand = self.tracker.process(frame, int(t * 1000), side=g_.side, armed=g_.armed)
        self.track_ms = (time.perf_counter() - c0) * 1000  # 손 인식 (MediaPipe + 손 고르기)
        if g_.overlapping:
            hand = None
        self.hand = hand
        jumped = False
        if hand is not None:
            jumped = self.raw_prev is not None and math.hypot(hand.x - self.raw_prev[0],
                                                             hand.y - self.raw_prev[1]) > self.max_jump
            self.raw_prev = (hand.x, hand.y)
        else:
            self.raw_prev = None
        # 조작 손이 명령 손 가까이에서 사라졌을 때만 겹침 대기, 화면 밖 이탈은 일반 손 소실 (ros_node, #12)
        lost_with_other = (hand is None and not self.tracker.ambiguous and self.tracker.hands
                           and g_.armed and g_.last is not None
                           and g_.loss_is_overlap(self.tracker.other_pos, frame.shape[0] / frame.shape[1]))
        if (self.tracker.ambiguous or lost_with_other) and g_.last is not None and not g_.overlapping:
            g_.overlap(t, other=self.tracker.other_pos, max_s=None if self.tracker.ambiguous else g_.lost_wait_s)
            self.event(t, "hands overlapped: confirming control hand" if g_.overlapping else "hands overlapped: stop")
        relabel = self.tracker.relabel(g_.side) if g_.overlapping else None
        was_armed = g_.armed
        state = g_.update(t, hand, jumped, relabel=relabel)
        if g_.confirmed is not None:
            c = g_.confirmed
            self.tracker.follow(c)
            self.raw_prev = (c.x, c.y)
            self.event(t, "resumed after overlap")
            self.fev.add("overlap_ok")
        out = HOLD if state == OPERATE and self.hold_once else state
        self.hold_once = False
        if was_armed and not g_.armed:
            self.event(t, f"disarmed ({g_.reason})")
            self.fev.add("lost")

        self.gestures.aspect = frame.shape[1] / frame.shape[0]
        c0 = time.perf_counter()
        r = self.gestures.update(t, self.tracker.hands, hand, out, g_.side)
        self.gesture_ms = (time.perf_counter() - c0) * 1000  # 제스처 판별
        # ---- 여기서 /hand/state 발행 (mode = r.mode, gripper = r.gripper) ----
        if r.activate is not None:
            ok = self.activate(r.activate)
            if ok:
                self.fev.add("activated")
            self.event(t, f"shaka 0.5s: armed, control hand {SIDE.get(g_.side, '-')}" if ok
                       else f"shaka: refused ({self.refused}), try again")
        elif r.stop and g_.armed:
            g_.disarm("stop gesture")
            self.event(t, "stop gesture (shaka 0.5s)")
            self.fev.add("stopped")
        return state, r

    def draw(self, frame, t, state, r, guide=False):
        h, w = frame.shape[:2]
        armed = r.mode != MODE_IDLE
        for c in self.tracker.hands:
            is_ctrl = self.hand is not None and (c.x, c.y) == (self.hand.x, self.hand.y)
            is_cmd = r.command is not None and (c.x, c.y) == (r.command.x, r.command.y)
            color = (0, 0, 255) if is_ctrl and armed else (255, 128, 0) if is_cmd else (160, 160, 160)
            for p in c.landmarks:
                cv2.circle(frame, (int(p[0] * w), int(p[1] * h)), 2, color, -1)
            cv2.circle(frame, (int(c.x * w), int(c.y * w)), 10, color, 2)
        frame = cv2.flip(frame, 1)
        name = MODE_NAME[r.mode]
        cv2.putText(frame, f"{name}  guard={state}  control={SIDE.get(self.guard.side, '-')}",
                    (10, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.8, MODE_COLOR[r.mode], 2)
        grip = "CLOSE" if r.gripper == GRIPPER_CLOSE else "OPEN"
        pinch = f"   pinch {r.pinch:.2f}" if r.pinch is not None else ""
        cv2.putText(frame, f"command: {r.gesture} {r.confidence:.2f}   gripper={grip}{pinch}", (10, 64),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.65, (255, 255, 0), 2)
        bar = self.gestures.clutch_progress(t)
        if bar > 0:
            cv2.rectangle(frame, (10, 78), (10 + int(200 * bar), 92), (255, 128, 0), -1)
            cv2.rectangle(frame, (10, 78), (210, 92), (255, 255, 255), 1)
        for i, (te, text) in enumerate([] if guide else self.log[-4:]):
            cv2.putText(frame, f"{te:6.1f}s {text}", (10, h - 100 + 20 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                        (255, 255, 255), 1)
        if not guide:
            cv2.putText(frame, "Space: stop  a: activate  q: quit", (10, h - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                    (255, 255, 255), 1)
        return frame


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cam", type=int, default=0)
    ap.add_argument("--width", type=int, default=640)
    ap.add_argument("--height", type=int, default=480)
    ap.add_argument("--exposure", type=float,
                    help="노출 고정 (Windows 예: -5 = 1/32초). 어두운 방에서 FPS가 20 아래로 떨어질 때. 기본은 자동")
    ap.add_argument("--guide", action="store_true", help="화면에 단계별 지시를 띄우고 끝나면 자동 종료 (로그에 step 열)")
    ap.add_argument("--log", help="프레임별 CSV (t, mode, gripper, 명령 손 제스처·신뢰도·pinch 비율, 손 수, guard 상태)")
    ap.add_argument("--gripper", choices=("pinch", "fist_palm"), default="pinch",
                    help="그리퍼 제스처: pinch(엄지·검지, 기본) 또는 fist_palm(주먹·손바닥)")
    ap.add_argument("--steps", help="--guide에서 이 단계만 순서대로 (예: 3-8,11-15). 기본은 1~15 전부")
    ap.add_argument("--trials", choices=("all", "nonop", "intent"),
                    help="평가 시행: nonop(비조작 5종×4회, 꺼짐·조작 중) / intent(켜기·끄기·잡기·놓기 10회, 높이 5회) / all. "
                         "--log 필요, 결과는 <log>_trials.csv")
    ap.add_argument("--reps", type=int, help="--trials 반복 수를 모두 이 값으로 (예: 1 = 한 번씩 훑기, 약 2분). 기본은 정식 횟수")
    ap.add_argument("--participant", default="", help="참여자 ID (예: T02). --trials 결과에 기록")
    ap.add_argument("--condition", default="", help="촬영 조건 (예: front_50cm). --trials 결과에 기록")
    a = ap.parse_args()
    if a.trials and (a.guide or not a.log):
        ap.error("--trials는 --guide와 같이 쓸 수 없고 --log가 필요하다")
    reps = {} if a.reps is None else {"reps_intent": a.reps, "reps_height": a.reps, "reps_nonop": a.reps}
    runner = TrialRunner(build_plan(("nonop", "intent") if a.trials == "all" else (a.trials,), **reps)) if a.trials else None
    order = parse_steps(a.steps, len(GUIDE)) if a.steps else list(range(len(GUIDE)))
    if a.gripper == "fist_palm":
        for i, say in FIST_PALM_SAY.items():
            GUIDE[i] = (say, *GUIDE[i][1:])
        GUIDE[8] = FIST_PALM_STEP9

    cap = open_camera(a.cam, a.width, a.height, 30)
    if sys.platform == "win32":  # DirectShow는 해상도·FPS 뒤에 MJPG를 요청해야 적용된다(USB 2.0 웹캠 30 FPS용)
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    if a.exposure is not None:  # 어두우면 자동 노출이 길어져 카메라가 30 → 15~20 FPS로 떨어진다. 고정하면 30 FPS(대신 어두워짐)
        cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 0.25 if sys.platform == "win32" else 1)  # 수동
        cap.set(cv2.CAP_PROP_EXPOSURE, a.exposure)
    print(f"camera {a.cam}: {actual_settings(cap)}" + (f", exposure {a.exposure}" if a.exposure is not None else ""))
    pv = Preview(gripper=a.gripper)

    def free(path):  # 같은 이름이 있으면 덮어쓰지 않고 _2, _3 ...
        path = Path(path).expanduser()  # ~/recordings/... (Windows에서도)
        p, i = path, 2
        while p.exists():
            p = path.with_name(f"{path.stem}_{i}{path.suffix}")
            i += 1
        p.parent.mkdir(parents=True, exist_ok=True)
        return p
    writer, f, pw, pf = None, None, None, None
    if a.log:
        a.log = free(a.log)
        f = open(a.log, "w", newline="", encoding="utf-8")
        writer = csv.writer(f)
        writer.writerow(["t", "step", "mode", "gripper", "gesture", "confidence", "pinch", "hands", "guard",
                         "control_side"])
        pp = free(Path(a.log).with_name(Path(a.log).stem + "_perf.csv"))
        pf = open(pp, "w", newline="", encoding="utf-8")  # 처리 속도: FPS가 낮아 안 남긴 프레임까지 전부
        pw = csv.writer(pf)
        pw.writerow(["t", "fps", "track_ms", "gesture_ms"])
    t0 = time.perf_counter()
    n, fps_t, fps = 0, t0, 0.0
    stamps = []        # 최근 프레임 시각 (최근 0.5초 FPS, _perf.csv)
    g_i, g_go, st, results = 0, False, None, {}  # 가이드: 단계 번호(0부터), 동작 중인지, 단계 통계, 단계별 결과
    g_t0, g_go_t, ok_since = None, None, None  # 준비 시작 시각, 동작 시작 시각, 기대 상태가 연속으로 맞기 시작한 시각
    last_call = -1e9  # 샤카가 마지막으로 보인 시각
    steps_out = []  # 단계별 결과 (--log 옆 _steps.csv)
    tw, tf, last_rec = None, None, None  # 시행 결과 파일 (한 줄씩 바로 기록: 중간에 꺼져도 남게)
    if runner is not None:
        tp = free(Path(a.log).with_name(Path(a.log).stem + "_trials.csv"))
        tf = open(tp, "w", newline="", encoding="utf-8")
        tw = csv.writer(tf)
        tw.writerow(["participant", "condition", "no", "label", "kind", "cue_s", "end_s", "result", "latency_s", "events"])
        print(f"trials: {tp} ({len(runner.plan)}회)")

    def new_seg(st_):  # 조작 중 다시 켜지면 그 뒤만 본다 (해제 → 다시 켬으로 통과하지 않게)
        st_.update(seg_modes=[], seg_grips=set(), seg_grip0=pv.gestures.gripper, seg_ctrl=set(), seg_overlap=0,
                   seg_cmd_pinch=math.inf)

    def start_step():
        st_ = {"armed_any": pv.guard.armed, "activated": 0, "lost": 0, "overlap_ok": 0, "stopped": 0}
        new_seg(st_)
        return st_
    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                time.sleep(0.01)
                continue
            t = time.perf_counter() - t0
            state, r = pv.step(frame, t)
            stamps = [s_ for s_ in stamps if t - s_ <= 0.5] + [t]
            fps_now = (len(stamps) - 1) / (stamps[-1] - stamps[0]) if len(stamps) > 5 else 30.0
            tag = None
            advance = False
            failed = None  # 되돌릴 수 없는 실패 사유 (FAIL_IF)
            if a.guide:
                if g_t0 is None:
                    g_t0, st = t, start_step()
                if not g_go and t - g_t0 >= PREP_S:  # 준비 끝 → 동작 시작 (통계는 준비 시작부터)
                    g_go, g_go_t, ok_since = True, t, None
                    pv.event(t, f"step {order[g_i] + 1} start")
                tag = f"{order[g_i] + 1}" if g_go else f"{order[g_i] + 1}p"
                for k in ("activated", "lost", "overlap_ok", "stopped"):
                    st[k] += k in pv.fev
                if "activated" in pv.fev:
                    new_seg(st)
                st["seg_overlap"] += "overlap_ok" in pv.fev  # 마지막으로 켠 뒤의 겹침 재개만 (해제 전 것으로 통과 안 되게)
                hands_now = pv.tracker.hands
                if any(pv.gestures.classify(h)[0] == "call" for h in hands_now):
                    last_call = t
                fr = {"mode": MODE_NAME[r.mode], "grip": r.gripper, "armed": pv.guard.armed, "nh": len(hands_now),
                      "cmd": r.gesture, "call": t - last_call <= CALL_RECENT_S}
                st["armed_any"] |= fr["armed"]
                if not st["seg_modes"] or st["seg_modes"][-1] != fr["mode"]:
                    st["seg_modes"].append(fr["mode"])
                st["seg_grips"].add(r.gripper)
                if pv.guard.armed and pv.hand is not None:
                    st["seg_ctrl"].add(pv.gestures.classify(pv.hand)[0])
                if pv.guard.armed and r.command is not None:  # 9단계: 명령 손 pinch가 그리퍼를 안 바꾸는지
                    st["seg_cmd_pinch"] = min(st["seg_cmd_pinch"], pinch_ratio(r.command.landmarks, pv.gestures.aspect))
                fail = FAIL_IF.get(order[g_i] + 1)
                if g_go and fail and fail[1](st):
                    failed = fail[0]
                elif g_go:
                    if GUIDE[order[g_i]][2](st, fr):
                        ok_since = t if ok_since is None else ok_since
                        advance = t - ok_since >= GUIDE[order[g_i]][3]
                    else:
                        ok_since = None
            ts = None
            if runner is not None:
                ts = runner.update(t, pv.guard.armed, MODE_NAME[r.mode], r.gripper, pv.fev)
                if ts.reset:
                    pv.guard.disarm("trial reset")
                    pv.event(t, "trial reset: off")
                if ts.record is not None:
                    last_rec = ts.record
                    rc = ts.record
                    tw.writerow([a.participant, a.condition, rc.no, rc.label, rc.kind, f"{rc.cue_t:.2f}", f"{rc.end_t:.2f}",
                                 rc.result, "" if rc.latency is None else f"{rc.latency:.2f}", rc.events])
                    tf.flush()
                    pv.event(t, f"trial {rc.no} {rc.label}: {rc.result}")
                tag = f"T{ts.no}" if ts.phase == "go" else f"T{ts.no}p"
            if writer:
                writer.writerow([f"{t:.3f}", tag or "", MODE_NAME[r.mode], r.gripper, r.gesture, f"{r.confidence:.3f}",
                                 "" if r.pinch is None else f"{r.pinch:.3f}", len(pv.tracker.hands), state, SIDE.get(pv.guard.side, "")])
            if pw:
                pw.writerow([f"{t:.3f}", f"{fps_now:.1f}", f"{pv.track_ms:.2f}", f"{pv.gesture_ms:.3f}"])
            n += 1
            if time.perf_counter() - fps_t >= 1.0:
                fps, n, fps_t = n / (time.perf_counter() - fps_t), 0, time.perf_counter()
            img = pv.draw(frame, t, state, r, guide=a.guide or runner is not None)
            if ts is not None and ts.trial is not None:
                tr = ts.trial
                prev = f"   ·   직전 {last_rec.no} {last_rec.label}: {last_rec.result}" if last_rec else ""
                if ts.phase == "wait_armed":
                    card = (f"다음: {tr.say}", "먼저 켜기: 두 손을 보이고 왼손 샤카", "wait",
                            f"켜지면 {runner.prep_s:.0f}초 뒤 시작   ·   n 건너뛰기{prev}")
                elif ts.phase == "prep":
                    card = (f"다음: {tr.say}", "손을 편하게 두고 기다리기", "ready",
                            f"{ts.remain:.0f}초 뒤 '지금!'   ·   n 건너뛰기{prev}")
                elif tr.kind == "intent":
                    card = (f"지금! {tr.say}", f"{ts.remain:.1f}초 안에", "ok", f"n 건너뛰기{prev}")
                else:
                    card = (f"지금: {tr.say}", f"{ts.remain:.0f}초 동안 평소처럼 (로봇은 신경 쓰지 않기)", "ok",
                            f"n 건너뛰기{prev}")
                drawn = guide_card(img, ts.no, len(runner.plan), *card)
                if drawn is not None:
                    img = drawn
                else:
                    cv2.putText(img, f"trial {ts.no} {tr.label} {ts.phase} {ts.remain:.1f}s", (12, img.shape[0] - 40),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)
            if a.guide:
                say, expect, check, need = GUIDE[order[g_i]]
                if not g_go:
                    status = "ready"
                    hint = f"{max(0.0, PREP_S - (t - g_t0)):.0f}초 뒤 시작 (손은 그대로)   ·   n 건너뛰기"
                elif ok_since is not None:
                    status = "ok"
                    hint = f"확인 중 {t - ok_since:.1f} / {need:.1f}초   ·   그대로 유지"
                else:
                    status = "wait"
                    hint = "확인될 때까지 천천히   ·   b 이 단계 다시   ·   n 넘기기"
                    if order[g_i] + 1 in NEEDS_ARMED and not pv.guard.armed:
                        status, hint = "wait", "해제됨: 두 손을 보이고 왼손 샤카로 다시 켜기"
                    elif order[g_i] + 1 == 11 and pv.guard.armed and st["activated"] == 0:
                        hint = "이미 켜져 있음: 샤카로 먼저 끄고 → 손을 풀었다가 → 다시 샤카"
                drawn = guide_card(img, order[g_i] + 1, len(GUIDE), say, expect, status, hint)
                if drawn is not None:
                    img = drawn
                else:
                    cv2.putText(img, f"step {order[g_i] + 1} {'GO' if g_go else 'ready'}  n: next  b: redo", (12, img.shape[0] - 40),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)
            cv2.putText(img, f"{fps:.1f} FPS", (img.shape[1] - 110, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                        (255, 255, 255), 2)
            cv2.imshow("gesture_preview", img)
            raw = cv2.waitKey(1)
            key = raw & 0xFF
            if key in (ord("q"), 27):
                print(f"quit: key {raw} at {t:.1f}s")
                break
            if cv2.getWindowProperty("gesture_preview", cv2.WND_PROP_VISIBLE) < 1:
                print(f"quit: window closed at {t:.1f}s")
                break
            if runner is not None:
                if key == ord("n"):
                    rc = runner.skip(t)
                    if rc is not None:
                        last_rec = rc
                        tw.writerow([a.participant, a.condition, rc.no, rc.label, rc.kind, f"{rc.cue_t:.2f}",
                                     f"{rc.end_t:.2f}", rc.result, "", rc.events])
                        tf.flush()
                        pv.event(t, f"trial {rc.no} {rc.label}: skip (n)")
                if runner.done:
                    print("trials finished")
                    break
            if a.guide and key == ord("n") and not g_go:  # 준비 건너뛰기
                g_t0 = t - PREP_S
            elif a.guide and (advance or failed or key == ord("n")):  # 확인됨(자동)·실패 확정·n → 결과 기록, 다음 단계
                results[order[g_i] + 1] = advance  # 실패·n으로 넘긴 단계는 통과로 치지 않는다
                res_txt = "O" if advance else f"X({failed})" if failed else "X(n)"
                pv.event(t, f"step {order[g_i] + 1} {res_txt} modes={st['seg_modes']}")
                steps_out.append([order[g_i] + 1, GUIDE[order[g_i]][0], res_txt, f"{g_go_t:.2f}", f"{t:.2f}",
                                  f"{t - g_go_t:.1f}", st["activated"], st["lost"], st["overlap_ok"], st["stopped"],
                                  " ".join(st["seg_modes"])])
                g_go, g_i, g_t0, st = False, g_i + 1, t, start_step()
                if g_i >= len(order):
                    print("guide finished:", " ".join(f"{k}:{'O' if v else 'X'}" for k, v in results.items()))
                    break
            elif a.guide and key == ord("b"):
                if not g_go and g_i > 0:
                    g_i -= 1
                g_go, g_t0, st = False, t, start_step()  # 이 단계(또는 이전 단계) 준비부터 다시
                pv.event(t, f"step {order[g_i] + 1} redo")
            elif key == ord("a"):  # "조종 시작" 버튼 대신 (재시작은 샤카 또는 버튼, 12/5 팀 결정)
                ok = pv.activate(pv.hand)
                pv.event(t, "a key: armed" if ok else "a key: no hand" if pv.hand is None
                         else f"a key: refused ({pv.refused})")
            elif key == ord(" ") and pv.guard.armed:  # Space = 정지 전용
                pv.guard.disarm("stop (Space)")
                pv.event(t, "stop (Space)")
    finally:
        cap.release()
        pv.tracker.close()
        cv2.destroyAllWindows()
        if f:
            f.close()
        if tf:
            tf.close()
        if pf:
            pf.close()
            with open(pf.name, encoding="utf-8") as rf:
                ps = perf_stats(list(csv.DictReader(rf)))
            if ps["fps"] is not None:
                tm, gm = ps["track_ms"], ps["gesture_ms"]
                print(f"perf: {pf.name}  FPS {ps['fps']:.1f} (느린 5% {ps['fps_p5']:.1f}, {TARGET_FPS:.0f} 초과 "
                      f"{ps['above'] * 100:.0f}%), 손 인식 중앙값 {tm[0]:.1f}ms·95% {tm[1]:.1f}ms, "
                      f"제스처 판별 중앙값 {gm[0]:.2f}ms·95% {gm[1]:.2f}ms")
        if a.log and steps_out:  # 단계별 결과 (통과 = 기대 상태가 정한 시간만큼 연속, n으로 넘긴 단계는 X)
            sp = free(Path(a.log).with_name(Path(a.log).stem + "_steps.csv"))
            with open(sp, "w", newline="", encoding="utf-8") as sf:
                w = csv.writer(sf)
                w.writerow(["step", "instruction", "result", "start_s", "end_s", "action_s", "activations",
                            "lost", "overlap_resumed", "stops", "modes_since_last_activation"])
                w.writerows(steps_out)
            print(f"steps: {sp}")


if __name__ == "__main__":
    main()
