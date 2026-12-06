"""손 좌표 모듈: 웹캠 프레임 → MediaPipe 랜드마크 21개 → 추적 중인 손 하나의 기준점.

ROS 없이 돌아가는 순수 Python. ROS 노드는 이 모듈을 감싸기만 한다.
좌표 규칙은 hand_teleop_msgs/README.md 참고 (좌우 반전 안 한 영상, 두 축 모두 영상 너비로 정규화).
"""
import math
from collections import Counter, deque
from dataclasses import dataclass, replace
from pathlib import Path

import cv2
import mediapipe as mp
import numpy as np
from mediapipe.tasks.python import BaseOptions, vision

MODEL = Path(__file__).resolve().parent.parent / "models" / "hand_landmarker.task"
BASE_IDX = (0, 5, 17)  # 손목, 검지 MCP, 새끼 MCP: 손가락을 움직여도 덜 흔들리는 점들
LEFT, RIGHT = 1, 2      # HandState.HANDEDNESS_*


@dataclass
class Hand:
    x: float                # 기준점, 영상 너비로 정규화
    y: float
    handedness: int         # LEFT / RIGHT
    confidence: float       # 0~1
    landmarks: np.ndarray   # (21, 3) MediaPipe 원본 정규화 좌표. 제스처 판별용(필터 안 거침)


def base_point(lm: np.ndarray, w: int, h: int) -> tuple[float, float]:
    """랜드마크(21,3, MediaPipe 정규화) → 기준점 (x, y), 두 축 모두 너비 기준."""
    p = lm[list(BASE_IDX), :2].mean(axis=0)
    return float(p[0]), float(p[1] * h / w)


def select_hand(hands: list[Hand], prev: Hand | None, side: int | None = None,
                recent: bool = True, near: float = 0.1, armed: bool | None = None) -> Hand | None:
    """추적할 손 하나를 고른다.
    1. 위치 연속성: 직전에 추적하던 손(recent=방금 전까지 보였음)의 위치에서 near 이내에 손이 있으면
       좌우 라벨과 상관없이 가장 가까운 손. 좌우는 직전 손 값을 이어받는다.
       MediaPipe 좌우 라벨은 두 손이 같이 보일 때 흔들려서, 라벨로만 찾으면 다른 손으로 넘어간다(12/3 손 점검).
       무장 중(side 있음)에 근처에 손이 없으면 None = 손 소실(→ 유예). 먼 손은 라벨이 같아도 받지 않는다.
       새 손이 들어오는 순간 MediaPipe가 추적 중인 손을 한 프레임 놓치고 새 손에 같은 라벨을 붙이는 일이 있다(12/3 손 점검).
    2. 오래 놓친 뒤(recent=False)에는 side가 있을 때 그 좌우의 손만 남긴다. 없으면 None = 손 소실.
    3. 직전 손과 좌우가 같은 손 중 가장 가까운 손, 그것도 없으면 판별 점수가 가장 높은 손.
    armed: 조작 중인지. 생략하면 side가 있을 때 조작 중으로 본다(auto_resume은 side 없이 조작하므로 따로 넘긴다)."""
    if armed is None:
        armed = side is not None
    if not hands:
        return None
    if prev is not None and recent:
        nearest = min(hands, key=lambda c: (c.x - prev.x) ** 2 + (c.y - prev.y) ** 2)
        if (nearest.x - prev.x) ** 2 + (nearest.y - prev.y) ** 2 <= near ** 2:
            return replace(nearest, handedness=prev.handedness)
        if armed:
            return None
    if side is not None:
        hands = [c for c in hands if c.handedness == side]
    if not hands:
        return None
    if prev is not None:
        same = [c for c in hands if c.handedness == prev.handedness]
        if same:
            return min(same, key=lambda c: (c.x - prev.x) ** 2 + (c.y - prev.y) ** 2)
        # 해제 상태(side=None)에서 추적하던 손이 사라지면 남은 손으로 넘어간다. 조작 중에는 노드가 side를 넘겨 막는다.
    return max(hands, key=lambda c: c.confidence)


class HandTracker:
    def __init__(self, num_hands: int = 2, min_confidence: float = 0.5, video_mode: bool = True,
                 near: float = 0.1, recent_frames: int = 2):
        """video_mode=False면 IMAGE 모드: 프레임마다 독립적으로 검출한다(프레임 간 추적·보정 없음).
        MediaPipe가 VIDEO 모드에서 좌표를 얼마나 다듬는지 비교할 때만 쓴다(tools/mp_smoothing_check.py)."""
        self.video_mode = video_mode
        opts = vision.HandLandmarkerOptions(
            base_options=BaseOptions(model_asset_path=str(MODEL)),
            running_mode=vision.RunningMode.VIDEO if video_mode else vision.RunningMode.IMAGE,
            num_hands=num_hands,
            min_hand_detection_confidence=min_confidence,
            min_hand_presence_confidence=min_confidence,
            min_tracking_confidence=min_confidence,
        )
        self._lm = vision.HandLandmarker.create_from_options(opts)
        self.prev: Hand | None = None
        self.near = near                    # 위치 연속성 거리 (노드의 max_jump와 같은 값)
        self.recent_frames = recent_frames  # 이 프레임 수 이하로 놓쳤으면 연속성 유지 (노드의 grace_frames)
        self.missed = 0                     # 직전 손을 연속으로 못 찾은 프레임 수
        self.hands: list[Hand] = []         # 이번 프레임에 잡힌 손 전체 (원본 좌우 라벨·랜드마크)
        self.others: list[Hand] = []        # 그중 추적 중인 손(조작 손)이 아닌 손. 양손 방식의 명령 손 후보
        self.ambiguous = False              # 이번 프레임에 두 손이 겹쳐 조작 손을 구분할 수 없었는지
        self.ambiguous_info = ""            # 겹침 판정 근거 (로그용)
        self.switched = False               # 해제 상태에서 추적 손이 다른 손(직전 명령 손 자리)으로 넘어갔는지 (로그용)
        self.margin = 0.03                  # 조작 손 후보가 다른 위치보다 이만큼은 더 가까워야 구분된다 (약 19px)
        self._other_prev: tuple[float, float] | None = None  # 직전에 구분된 프레임의 다른 손(명령 손) 위치
        self._last_ms = -1
        self.relabel_why = ""
        self._other_missed = 0   # 다른 손이 안 보인 연속 프레임 수
        self.other_keep = 15     # 다른 손 위치를 기억하는 프레임 수 (30fps에서 0.5초)
        self.relabel_sep = 2 * near  # 겹침 뒤 확인할 때 두 손이 떨어져 있어야 하는 거리 (교차 도중 재개 방지)
        # 손별 MediaPipe 원래 라벨 기록(위치 연속성으로 이어 붙임). 활성화 때 좌우를 한 프레임이 아니라 다수결로 정한다
        # (12/6 의견 ②: 활성화 순간 라벨이 틀리면 조작 손 좌우가 잘못 고정돼 겹침 뒤 확인이 실패)
        self.label_frames = 10
        self._tracks: list[dict] = []   # {"x", "y", "labels": deque, "missed"}

    def reset(self):
        """추적 대상을 잊는다."""
        self.prev = None

    def follow(self, hand: Hand):
        """다음 프레임부터 이 손을 추적한다(위치 연속성 기준점). 양손 방식에서 명령 손이 샤카를 하면
        다른 손(self.others나 self.hands 중 하나)을 넘겨 조작 손으로 정한다. ResumeGuard.arm()과 같이 부른다."""
        self.prev = hand
        self.missed = 0
        rest = [c for c in self.hands if (c.x, c.y) != (hand.x, hand.y)]  # 이번 프레임의 다른 손 = 명령 손 위치
        o = min(rest, key=lambda c: (c.x - hand.x) ** 2 + (c.y - hand.y) ** 2, default=None)
        self._other_prev = (o.x, o.y) if o is not None else None

    def stable_label(self, hand: Hand) -> int:
        """이 손(이번 프레임 self.hands 중 하나)의 최근 label_frames 프레임 원래 라벨 다수결. 동률이면 최근 값.
        기록이 없으면 이번 프레임 라벨."""
        tr = next((k for k in self._tracks if (k["x"], k["y"]) == (hand.x, hand.y) and not k["missed"]), None)
        if tr is None or not tr["labels"]:
            return hand.handedness
        counts = Counter(tr["labels"])
        best = max(counts.values())
        return next(lb for lb in reversed(tr["labels"]) if counts[lb] == best)

    def _update_tracks(self, hands: list[Hand]):
        """손별 라벨 기록을 위치 연속성(near 이내 가장 가까운 기록)으로 이어 붙인다. recent_frames 넘게 안 보이면 버린다."""
        free = list(self._tracks)
        for k in free:
            k["missed"] += 1
        for h in sorted(hands, key=lambda c: c.x):
            k = min(free, key=lambda k: math.hypot(k["x"] - h.x, k["y"] - h.y), default=None)
            if k is not None and math.hypot(k["x"] - h.x, k["y"] - h.y) <= self.near:
                free.remove(k)
            else:
                k = {"labels": deque(maxlen=self.label_frames)}
                self._tracks.append(k)
            k.update(x=h.x, y=h.y, missed=0)
            k["labels"].append(h.handedness)
        self._tracks = [k for k in self._tracks if k["missed"] <= self.recent_frames]

    @property
    def other_pos(self) -> tuple[float, float] | None:
        """직전에 구분된 프레임의 다른 손(명령 손) 위치. 겹침 대기(ResumeGuard.overlap)에 넘긴다."""
        return self._other_prev

    def relabel(self, side: int | None) -> Hand | None:
        """겹침 뒤 조작 손을 좌우 라벨로 다시 찾는다(ResumeGuard 겹침 대기용). 이번 프레임에 라벨이 side인 손이
        딱 하나이고 다른 손과 relabel_sep(0.2) 이상 떨어져 있으면 그 손, 아니면 None.
        0.1이면 교차 도중(두 손이 서로 지나가는 중)에도 통과해, 다음 겹침의 기준 위치가 너무 가까워졌다(12/3 손 시험).
        위치는 겹친 뒤 어느 손인지 알려 주지 못하지만, 두 손이 떨어져 있을 때 MediaPipe 좌우 라벨은 거의 맞다
        (12/3 두 손 녹화 1622프레임: 둘 다 뒤바뀐 프레임 0, 같은 라벨 2.3%)."""
        self.relabel_why = ""  # 확인 못 한 이유 (로그용)
        if side is None:
            self.relabel_why = "no side"
            return None
        same = [c for c in self.hands if c.handedness == side]
        if len(same) != 1:
            self.relabel_why = ("no hand" if not self.hands else "no control label" if not same
                                else "same label")
            return None
        c = same[0]
        if any(o is not c and math.hypot(o.x - c.x, o.y - c.y) < self.relabel_sep for o in self.hands):
            self.relabel_why = "too close"
            return None
        return c

    def process(self, bgr: np.ndarray, t_ms: int, side: int | None = None, armed: bool | None = None) -> Hand | None:
        """BGR 프레임 1장 → 추적 중인 손. 없으면 None (prev는 유지해서 다시 나타나면 같은 손을 고른다).
        side: 활성화한 손의 좌우(오래 놓친 뒤 다시 찾을 때만 쓴다). armed: 조작 중인지(겹침 정지·먼 손 무시를 켠다).
        armed를 생략하면 side가 있을 때 조작 중으로 본다."""
        if armed is None:
            armed = side is not None
        t_ms = max(t_ms, self._last_ms + 1)  # VIDEO 모드는 타임스탬프가 단조 증가해야 한다
        self._last_ms = t_ms
        h, w = bgr.shape[:2]
        img = mp.Image(image_format=mp.ImageFormat.SRGB, data=cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB))
        res = self._lm.detect_for_video(img, t_ms) if self.video_mode else self._lm.detect(img)

        hands = []
        for lms, cats in zip(res.hand_landmarks, res.handedness):
            lm = np.array([(p.x, p.y, p.z) for p in lms], dtype=np.float32)
            x, y = base_point(lm, w, h)
            # 반전하지 않은 영상을 넣으면 MediaPipe Tasks 라벨이 실제 손과 그대로 맞는다
            # (2026-12-03 실측: 오른손 149/149프레임 "Right"). 뒤집지 않는다.
            label = RIGHT if cats[0].category_name == "Right" else LEFT  # side(고정 좌우 인자)와 다른 이름
            hands.append(Hand(x, y, label, float(cats[0].score), lm))

        recent = self.missed <= self.recent_frames
        # 겹침 판정 (무장 중에만): 위치 연속성만으로는 두 손이 겹치거나 교차할 때 다른 손으로 넘어간다(12/3 손 점검).
        # 조작 손 후보(직전 조작 손 위치에 가장 가까운 손)가 ① 다른 후보보다 margin 이상 더 가깝고
        # ② 직전 명령 손 위치보다도 조작 손 위치에 margin 이상 더 가까워야 구분된 것으로 본다.
        # 아니면(겹침·교차·한 손이 가려짐) 이번 프레임은 손 소실이고 self.ambiguous=True. 노드는 유예 없이 바로 해제한다
        # (유예 중에 두 손이 서로를 지나가면 명령 손으로 재개되므로).
        # 두 손이 가까워도 각자 제자리면 구분되므로 정지하지 않는다(한 뼘 거리, 명령 손 내리기).
        self.ambiguous, self.ambiguous_info = False, ""
        if armed and self.prev is not None and recent and hands:
            def d(c, p):
                return math.hypot(c.x - p[0], c.y - p[1])
            ctrl = (self.prev.x, self.prev.y)
            cands = sorted(hands, key=lambda c: d(c, ctrl))
            best = d(cands[0], ctrl)
            if best <= self.near:
                if len(cands) > 1 and d(cands[1], ctrl) - best < self.margin:
                    self.ambiguous_info = f"two hands near control: {best:.3f} vs {d(cands[1], ctrl):.3f}"
                elif self._other_prev is not None and d(cands[0], self._other_prev) - best < self.margin:
                    self.ambiguous_info = (f"hand between control/other: {best:.3f} vs "
                                           f"{d(cands[0], self._other_prev):.3f}, {len(hands)} hands")
                self.ambiguous = bool(self.ambiguous_info)
        hand = None if self.ambiguous else select_hand(hands, self.prev, side, recent=recent, near=self.near,
                                                       armed=armed)
        self.switched = (not armed and hand is not None and self.prev is not None and recent
                         and self._other_prev is not None
                         and math.hypot(hand.x - self._other_prev[0], hand.y - self._other_prev[1])
                         < math.hypot(hand.x - self.prev.x, hand.y - self.prev.y))
        self.hands = hands
        self._update_tracks(hands)
        self.others = [c for c in hands if hand is None or (c.x, c.y) != (hand.x, hand.y)]
        if not self.ambiguous:  # 구분된 프레임에서만 명령 손 위치를 갱신한다
            ref = hand if hand is not None else self.prev
            near_other = min(self.others, key=lambda c: (c.x - ref.x) ** 2 + (c.y - ref.y) ** 2, default=None) \
                if ref is not None else None
            if near_other is not None:
                self._other_prev, self._other_missed = (near_other.x, near_other.y), 0
            else:
                # 명령 손이 한두 프레임 안 잡혀도 위치를 잠깐(0.5초) 기억한다. 바로 지우면 겹침 대기가
                # 명령 손 위치 없이 시작돼 조작 손 쪽을 가르지 못한다(12/3 손 시험)
                self._other_missed += 1
                if self._other_missed > self.other_keep:
                    self._other_prev = None
        if hand is not None:
            self.prev = hand
            self.missed = 0
        else:
            self.missed += 1
        return hand

    def close(self):
        self._lm.close()


if __name__ == "__main__":
    # 카메라 없이 도는 자체 점검
    lm = np.zeros((21, 3), np.float32)
    lm[[0, 5, 17], :2] = [[0.4, 0.8], [0.5, 0.6], [0.3, 0.6]]
    x, y = base_point(lm, 640, 480)
    assert abs(x - 0.4) < 1e-6 and abs(y - 2 / 3 * 0.75) < 1e-6, (x, y)

    a = Hand(0.2, 0.3, RIGHT, 0.9, lm)
    b = Hand(0.6, 0.3, RIGHT, 0.95, lm)
    c = Hand(0.25, 0.3, LEFT, 0.99, lm)
    assert select_hand([], None) is None
    assert select_hand([a, b, c], None) is c                      # 처음엔 신뢰도 최고
    p = Hand(0.21, 0.3, RIGHT, 1, lm)
    assert select_hand([a, b, c], p).x == a.x                     # 위치 연속성: 가장 가까운 손
    flipped = Hand(0.22, 0.3, LEFT, 0.6, lm)                      # 추적 중인 손의 라벨이 잠깐 뒤집힘
    far_r = Hand(0.7, 0.3, RIGHT, 0.99, lm)                       # 다른 손이 고정된 라벨을 받음
    h = select_hand([flipped, far_r], p, side=RIGHT)
    assert h.x == flipped.x and h.handedness == RIGHT             # 라벨이 아니라 위치로 같은 손, 좌우는 이어받음
    far_l = Hand(0.7, 0.3, LEFT, 0.99, lm)
    assert select_hand([far_l], p) is far_l                       # 근처에 없고 해제 상태면 남은 손
    assert select_hand([far_l], p, side=RIGHT) is None            # 무장 중: 먼 반대 손은 무시
    assert select_hand([far_r], p, side=RIGHT) is None            # 무장 중: 먼 손은 라벨이 같아도 무시(튐 방지)
    assert select_hand([far_r], p, side=RIGHT, recent=False) is far_r  # 오래 놓친 뒤엔 라벨로 찾음
    assert select_hand([b, far_l], p, side=RIGHT, recent=False) is b  # 오래 놓친 뒤엔 라벨로 찾음
    assert select_hand([a, c], None, side=RIGHT) is a

    # process()가 side 인자(고정 좌우)를 그대로 쓰는지: MediaPipe 결과를 가짜로 바꿔 확인 (12/3 변수 이름 충돌 버그)
    from types import SimpleNamespace as NS
    tr = HandTracker()
    tr._lm.close()
    res = None
    tr._lm = NS(detect_for_video=lambda im, t: res, close=lambda: None)
    fake = lambda hs: NS(hand_landmarks=[[NS(x=x, y=0.5, z=0)] * 21 for _, x in hs],  # noqa: E731
                         handedness=[[NS(category_name=n, score=0.9)] for n, _ in hs])
    img = np.zeros((480, 640, 3), np.uint8)
    res = fake([("Right", 0.3)])
    assert tr.process(img, 0).handedness == RIGHT                  # 반전 안 한 영상: 라벨 그대로
    res = fake([("Left", 0.8)])
    assert tr.process(img, 33, side=RIGHT) is None                 # 고정=오른손, 먼 왼손만 보임 → 손 소실
    res = fake([("Right", 0.31), ("Left", 0.8)])
    assert tr.process(img, 66, side=RIGHT).x < 0.5
    assert len(tr.hands) == 2 and [round(c.x, 2) for c in tr.others] == [0.8]  # 명령 손 후보 = 조작 손이 아닌 손
    # 양손 방식: 명령 손(0.31)이 샤카 → 다른 손(0.8)을 조작 손으로 고정. 라벨과 상관없이 위치로 따라간다
    tr.follow(tr.others[0])
    res = fake([("Left", 0.32), ("Left", 0.81)])                   # 두 손이 같은 라벨을 받아도
    h = tr.process(img, 99, side=LEFT)
    assert abs(h.x - 0.81) < 1e-6 and [round(c.x, 2) for c in tr.others] == [0.32]
    # 겹침: 무장 중 직전 위치 근처에 손 2개 → 구분 불가, 손 소실로 본다
    res = fake([("Left", 0.78), ("Right", 0.86)])
    assert tr.process(img, 132, side=LEFT) is None and tr.ambiguous
    res = fake([("Left", 0.80), ("Right", 0.40)])                   # 떨어지면 다시 조작 손
    assert abs(tr.process(img, 165, side=LEFT).x - 0.80) < 1e-6 and not tr.ambiguous
    # 가림: 다른 손이 가까이(0.12) 있다가 두 위치 사이에 손 하나만 남으면, 어느 손인지 모르므로 손 소실
    res = fake([("Left", 0.80), ("Right", 0.92)])
    assert abs(tr.process(img, 198, side=LEFT).x - 0.80) < 1e-6
    res = fake([("Left", 0.85)])
    assert tr.process(img, 231, side=LEFT) is None and tr.ambiguous
    res = fake([("Left", 0.86)])                                     # 겹친 동안은 계속 손 소실
    assert tr.process(img, 264, side=LEFT) is None and tr.ambiguous
    res = fake([("Left", 0.80), ("Right", 0.40)])
    assert tr.process(img, 297, side=LEFT) is not None
    # 한 뼘 거리(0.2)에서 명령 손을 내려도, 남은 손이 조작 손 자리에 있으면 정지하지 않는다
    res = fake([("Left", 0.80), ("Right", 0.60)])
    assert tr.process(img, 300, side=LEFT) is not None
    res = fake([("Left", 0.80)])
    assert tr.process(img, 303, side=LEFT) is not None and not tr.ambiguous
    # 가까워도(0.07) 각자 제자리면 구분된다
    res = fake([("Left", 0.80), ("Right", 0.73)])
    assert abs(tr.process(img, 306, side=LEFT).x - 0.80) < 1e-6 and not tr.ambiguous
    # auto_resume(좌우 고정 없이 조작)이어도 armed=True면 겹침 정지가 켜진다
    res = fake([("Left", 0.80), ("Right", 0.40)])
    tr.process(img, 320, armed=True)
    res = fake([("Left", 0.79), ("Right", 0.83)])
    assert tr.process(img, 323, armed=True) is None and tr.ambiguous
    res = fake([("Left", 0.80), ("Right", 0.40)])
    tr.process(img, 326, armed=True)
    # 해제 상태(side=None)에서는 겹침 판정을 하지 않는다. 교차 뒤 다른 손을 따라가면 switched로 알린다
    res = fake([("Left", 0.78), ("Right", 0.86)])
    assert tr.process(img, 330) is not None and not tr.ambiguous
    res = fake([("Left", 0.60), ("Right", 0.90)])
    tr.process(img, 333)
    res = fake([("Left", 0.84)])                                     # 0.60 자리 손이 사라지고 0.90 쪽 손만 남아 가까이 옴
    assert tr.process(img, 336) is not None and tr.switched
    # relabel: 라벨이 side인 손이 하나이고 다른 손과 떨어져 있을 때만
    res = fake([("Right", 0.30), ("Left", 0.70)])
    tr.process(img, 400)
    assert abs(tr.relabel(RIGHT).x - 0.30) < 1e-6 and abs(tr.relabel(LEFT).x - 0.70) < 1e-6 and tr.relabel(None) is None
    res = fake([("Right", 0.30), ("Right", 0.70)])                   # 같은 라벨 → 확인 불가
    tr.process(img, 433)
    assert tr.relabel(RIGHT) is None
    res = fake([("Right", 0.47), ("Left", 0.59)])                    # 교차 도중(0.12) → 확인 불가
    tr.process(img, 466)
    assert tr.relabel(RIGHT) is None
    # stable_label: 활성화 순간 한 프레임 라벨이 틀려도 최근 다수결로 맞는 쪽 (12/6 의견 ②)
    tr2 = HandTracker()
    tr2._lm.close()
    tr2._lm = NS(detect_for_video=lambda im, t: res, close=lambda: None)
    for i in range(6):
        res = fake([("Right", 0.30 + 0.005 * i), ("Left", 0.75)])
        tr2.process(img, 500 + 33 * i)
    res = fake([("Left", 0.33), ("Left", 0.75)])                     # 이번 프레임만 오른손이 L
    tr2.process(img, 800)
    right = min(tr2.hands, key=lambda c: c.x)
    assert right.handedness == LEFT and tr2.stable_label(right) == RIGHT
    assert tr2.stable_label(max(tr2.hands, key=lambda c: c.x)) == LEFT
    print("tracker self-check OK")
