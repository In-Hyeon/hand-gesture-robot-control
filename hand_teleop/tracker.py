"""손 좌표 모듈: 웹캠 프레임 → MediaPipe 랜드마크 21개 → 추적 중인 손 하나의 기준점.

ROS 없이 돌아가는 순수 Python. ROS 노드는 이 모듈을 감싸기만 한다.
좌표 규칙은 hand_teleop_msgs/README.md 참고 (좌우 반전 안 한 영상, 두 축 모두 영상 너비로 정규화).
"""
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
                recent: bool = True, near: float = 0.1) -> Hand | None:
    """추적할 손 하나를 고른다.
    1. 위치 연속성: 직전에 추적하던 손(recent=방금 전까지 보였음)의 위치에서 near 이내에 손이 있으면
       좌우 라벨과 상관없이 가장 가까운 손. 좌우는 직전 손 값을 이어받는다.
       MediaPipe 좌우 라벨은 두 손이 같이 보일 때 흔들려서, 라벨로만 찾으면 다른 손으로 넘어간다(12/3 손 점검).
       무장 중(side 있음)에 근처에 손이 없으면 None = 손 소실(→ 유예). 먼 손은 라벨이 같아도 받지 않는다.
       새 손이 들어오는 순간 MediaPipe가 추적 중인 손을 한 프레임 놓치고 새 손에 같은 라벨을 붙이는 일이 있다(12/3 손 점검).
    2. 오래 놓친 뒤(recent=False)에는 side가 있을 때 그 좌우의 손만 남긴다. 없으면 None = 손 소실.
    3. 직전 손과 좌우가 같은 손 중 가장 가까운 손, 그것도 없으면 판별 점수가 가장 높은 손."""
    if not hands:
        return None
    if prev is not None and recent:
        nearest = min(hands, key=lambda c: (c.x - prev.x) ** 2 + (c.y - prev.y) ** 2)
        if (nearest.x - prev.x) ** 2 + (nearest.y - prev.y) ** 2 <= near ** 2:
            return replace(nearest, handedness=prev.handedness)
        if side is not None:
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
        self._last_ms = -1

    def reset(self):
        """추적 대상을 잊는다(예: 새로 활성화할 때)."""
        self.prev = None

    def process(self, bgr: np.ndarray, t_ms: int, side: int | None = None) -> Hand | None:
        """BGR 프레임 1장 → 추적 중인 손. 없으면 None (prev는 유지해서 다시 나타나면 같은 손을 고른다).
        side를 주면 그 좌우의 손만 추적한다(무장 중 활성화한 손 고정, 반대 손만 보이면 None)."""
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

        hand = select_hand(hands, self.prev, side, recent=self.missed <= self.recent_frames, near=self.near)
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
    print("tracker self-check OK")
