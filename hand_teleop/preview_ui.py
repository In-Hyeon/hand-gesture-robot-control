"""인식 노드 미리보기 창 화면 구성 (ROS 없는 순수 Python). ros_node.show()가 카메라 그림을 그린 뒤 부른다.

화면 = 카메라(1.5배, 거울 반전, 테두리 색 = mode) + 오른쪽 정보 패널(mode, 조작 손, 그리퍼·pinch,
명령 손 제스처·샤카 진행, 손 속도, 키 안내). 창은 크기 조절 가능(WINDOW_NORMAL). 영상은 저장하지 않는다.
OpenCV 기본 글꼴은 한글이 안 나와서 영문으로 쓴다.
"""
import time

import cv2
import numpy as np

SCALE = 1.5          # 카메라 화면 확대 배율 (640x480 → 960x720)
PANEL_W = 400
WINDOW = "hand_state_node"
FONT = cv2.FONT_HERSHEY_SIMPLEX

BG, CARD, FG, DIM = (30, 30, 30), (48, 48, 48), (235, 235, 235), (150, 150, 150)
GREEN, CYAN, ORANGE, RED, BLUE = (147, 230, 0), (220, 200, 60), (0, 165, 255), (70, 70, 235), (255, 150, 40)
MODE_COLOR = {"MOVE": GREEN, "HEIGHT": CYAN, "HOLD": ORANGE, "IDLE": RED}

_fps = {"t": None, "v": 0.0}
_window = {"made": False}


def _text(img, s, org, scale=0.6, color=FG, thick=1):
    cv2.putText(img, s, org, FONT, scale, color, thick, cv2.LINE_AA)


def _bar(img, x, y, w, frac, color, h=14, marks=()):
    """가로 막대. frac 0~1, marks = 기준선 위치(0~1) 목록."""
    cv2.rectangle(img, (x, y), (x + w, y + h), (90, 90, 90), 1)
    fill = int(max(0.0, min(frac, 1.0)) * w)
    if fill > 0:
        cv2.rectangle(img, (x + 1, y + 1), (x + fill, y + h - 1), color, -1)
    for m in marks:
        mx = x + int(m * w)
        cv2.line(img, (mx, y - 4), (mx, y + h + 4), FG, 1)


def _card(img, y, h, title):
    cv2.rectangle(img, (12, y), (PANEL_W - 12, y + h), CARD, -1)
    _text(img, title, (24, y + 24), 0.5, DIM)
    return y + h + 10


def compose(cam, v: dict) -> np.ndarray:
    """cam: 그림을 다 그린(반전된) 카메라 프레임. v: 화면에 낼 값 (ros_node.show() 참고). → 창에 띄울 이미지."""
    now = time.perf_counter()
    if _fps["t"] is not None:
        dt = now - _fps["t"]
        if dt > 0:
            _fps["v"] = 1 / dt if _fps["v"] == 0 else 0.9 * _fps["v"] + 0.1 / dt
    _fps["t"] = now

    mode = v["mode"]
    mcol = MODE_COLOR.get(mode, RED)
    cam = cam.copy()
    ch, cw = cam.shape[:2]
    cv2.rectangle(cam, (0, 0), (cw - 1, ch - 1), mcol, 6)  # 테두리 = 지금 나가는 mode
    if v.get("fast"):
        _text(cam, "TOO FAST - slow down", (cw // 2 - 210, ch - 30), 1.1, RED, 3)
    if v.get("note"):
        _text(cam, v["note"], (20, 50), 0.9, ORANGE, 2)

    p = np.full((ch, PANEL_W, 3), BG, np.uint8)
    _text(p, "HAND TELEOP PREVIEW", (16, 30), 0.6, DIM)
    _text(p, f"{_fps['v']:4.1f} FPS   filter: {v.get('filter', '-')}", (16, 54), 0.5, DIM)

    # mode
    y = 70
    cv2.rectangle(p, (12, y), (PANEL_W - 12, y + 96), mcol, -1)
    _text(p, mode, (28, y + 58), 1.6, (20, 20, 20), 4)
    sub = f"control hand: {v['side']}" if v["armed"] else "not armed"
    _text(p, sub, (28, y + 84), 0.6, (20, 20, 20), 2)
    y += 110

    # gripper
    y0 = y
    y = _card(p, y, 112, f"GRIPPER ({v.get('grip_hand', 'control')} hand pinch)")
    closed = v.get("gripper") == "CLOSE"
    gcol = ORANGE if closed else GREEN
    cv2.rectangle(p, (24, y0 + 36), (150, y0 + 72), gcol, -1)
    _text(p, v.get("gripper", "-"), (36, y0 + 63), 0.85, (20, 20, 20), 2)
    pinch = v.get("pinch")
    _text(p, "pinch" + (f" {pinch:.2f}" if pinch is not None else " -"), (170, y0 + 50), 0.55)
    # 0~0.5 범위, 0.22 아래 CLOSE / 0.30 위 OPEN
    _bar(p, 170, y0 + 60, PANEL_W - 200, (pinch or 0) / 0.5, gcol, marks=(0.22 / 0.5, 0.30 / 0.5))
    _text(p, "close<0.22   open>0.30", (170, y0 + 98), 0.45, DIM)

    # command hand
    y0 = y
    y = _card(p, y, 92, "COMMAND HAND")
    if v.get("gesture") is not None:
        _text(p, f"{v['gesture']}  ({v.get('confidence', 0):.2f})", (24, y0 + 54), 0.7)
        _text(p, "shaka", (24, y0 + 80), 0.5, DIM)
        _bar(p, 90, y0 + 68, PANEL_W - 120, v.get("shaka", 0.0), CYAN)
    else:
        _text(p, "gestures off", (24, y0 + 54), 0.6, DIM)

    # speed
    y0 = y
    y = _card(p, y, 80, "HAND SPEED")
    warn, bx, bw = v["speed_warn"], 150, PANEL_W - 180  # 막대 끝 = 상한선(speed_warn)의 2배
    armed_spd = v["armed"] and v.get("speed") is not None
    if armed_spd:
        _text(p, f"{v['speed']:.0f} px/s", (24, y0 + 56), 0.6, RED if v.get("fast") else FG)
    else:
        _text(p, "-", (24, y0 + 56), 0.6, DIM)
    _bar(p, bx, y0 + 44, bw, v["speed"] / (2 * warn) if armed_spd else 0, RED if v.get("fast") else GREEN)
    lx = bx + bw // 2  # 상한선: 이보다 빠르면 영상이 흐려져 손을 놓친다
    cv2.line(p, (lx, y0 + 34), (lx, y0 + 66), RED, 3)
    _text(p, f"limit {warn:.0f}", (lx - 34, y0 + 28), 0.45, RED)

    # 색 안내 (카메라 화면)
    _text(p, "red = control hand   blue = command hand", (16, y + 14), 0.45, DIM)
    _text(p, "green dot = filtered output   gray = not armed", (16, y + 34), 0.45, DIM)

    # keys
    keys = [("a", "activate"), ("Space / x", "stop"), ("o / p", "two-hand test (5s)"), ("Ctrl+C", "quit (terminal)")]
    ky = ch - 22 * len(keys) - 16
    _text(p, "KEYS", (16, ky - 10), 0.5, DIM)
    for i, (k, d) in enumerate(keys):
        _text(p, k, (24, ky + 16 + 22 * i), 0.55, FG, 2)
        _text(p, d, (140, ky + 16 + 22 * i), 0.55, DIM)
    return np.hstack([cam, p])


def show(img):
    if not _window["made"]:
        cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)  # 창 모서리를 끌어 크기 조절 가능
        cv2.resizeWindow(WINDOW, img.shape[1], img.shape[0])
        _window["made"] = True
    cv2.imshow(WINDOW, img)


def key() -> int:
    """눌린 키(없으면 255). 통합 UI(control_app)는 show·key를 바꿔 끼워 Tk 창에 그린다."""
    return cv2.waitKey(1) & 0xFF


if __name__ == "__main__":  # 자체 점검: 화면 구성만 그려서 파일로 저장 (python -m hand_teleop.preview_ui out.png)
    import sys
    cam = np.zeros((int(480 * SCALE), int(640 * SCALE), 3), np.uint8)
    img = compose(cam, dict(mode="MOVE", armed=True, side="RIGHT", gripper="CLOSE", pinch=0.18, gesture="palm",
                            confidence=0.91, shaka=0.4, speed=150.0, speed_warn=180.0, fast=False, filter="stateaware",
                            note="show both hands: 3.2s"))
    assert img.shape == (int(480 * SCALE), int(640 * SCALE) + PANEL_W, 3)
    out = sys.argv[1] if len(sys.argv) > 1 else "preview_ui_check.png"
    cv2.imwrite(out, img)
    print("preview_ui self-check OK:", out)
