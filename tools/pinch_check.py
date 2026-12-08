"""pinch 판별 진단: 손 자세별로 pinch 비율 계산 방식(2D / 3D / MediaPipe world)을 비교할 좌표를 녹화한다.

화면 안내에 따라 조작 손 하나만 보이고 자세를 바꾼다(단계마다 준비 2초 + 녹화 5초).
    python tools/pinch_check.py                      # data/pinch_check_<시각>.csv
    python tools/pinch_check.py --cam 0 --out data/pinch_bent.csv
저장하는 것은 랜드마크 좌표뿐이다(영상 저장 안 함): 프레임마다 단계·라벨, 영상 랜드마크 21×3, world 랜드마크 21×3.
"""
import argparse
import csv
import sys
import time
from pathlib import Path

import cv2
import mediapipe as mp
import numpy as np
from mediapipe.tasks.python import BaseOptions, vision
from mediapipe.tasks.python.vision import HandLandmarksConnections

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from hand_teleop.camera import open_camera  # noqa: E402
from hand_teleop.tracker import MODEL  # noqa: E402

LINES = [(c.start, c.end) for c in HandLandmarksConnections.HAND_CONNECTIONS]
# (라벨, 자세, 화면 안내, 터미널 안내)
STEPS = [
    ("close", "normal", "PINCH (thumb+index touch), palm to camera", "엄지·검지 붙임, 손바닥이 카메라를 향하게"),
    ("open", "normal", "OPEN fingers, palm to camera", "손가락 벌림, 손바닥이 카메라를 향하게"),
    ("close", "bent", "PINCH, wrist bent OUTWARD", "엄지·검지 붙인 채 손목을 바깥쪽으로 꺾기"),
    ("open", "bent", "OPEN, wrist bent OUTWARD", "손가락 벌린 채 손목을 바깥쪽으로 꺾기"),
    ("close", "side", "PINCH, hand turned sideways", "엄지·검지 붙인 채 손을 옆으로 돌리기(손날이 카메라 쪽)"),
    ("open", "side", "OPEN, hand turned sideways", "손가락 벌린 채 손을 옆으로 돌리기"),
    ("close", "move", "PINCH and MOVE around slowly", "엄지·검지 붙인 채 천천히 이리저리 이동"),
]
PREP_S, REC_S = 2.0, 5.0


def ratios(lm, wl, aspect):
    """pinch 비율 세 가지: 2D(지금 방식, 픽셀), 3D(영상 좌표 + z), world(MediaPipe 미터 좌표)."""
    p2 = lm[:, :2] * [aspect, 1.0]
    p3 = lm * [aspect, 1.0, aspect]  # z는 x와 같은 축척(너비 기준)
    out = []
    for p in (p2, p3, wl):
        palm = np.linalg.norm(p[0] - p[9])
        out.append(np.linalg.norm(p[4] - p[8]) / palm if palm > 1e-6 else np.nan)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cam", type=int, default=0)
    ap.add_argument("--out", default=f"data/pinch_check_{time.strftime('%m%d_%H%M')}.csv")
    a = ap.parse_args()
    cap = open_camera(a.cam, 640, 480, 30)
    lmk = vision.HandLandmarker.create_from_options(vision.HandLandmarkerOptions(
        base_options=BaseOptions(model_asset_path=str(MODEL)), running_mode=vision.RunningMode.VIDEO, num_hands=1))
    out = Path(a.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    f = open(out, "w", newline="", encoding="utf-8")
    w = csv.writer(f)
    w.writerow(["t", "step", "label", "pose", "score", "r2d", "r3d", "rworld"]
               + [f"{k}{i}" for i in range(21) for k in ("x", "y", "z")]
               + [f"w{k}{i}" for i in range(21) for k in ("x", "y", "z")])
    t0 = time.perf_counter()
    step, step_t, last_ms, n = 0, t0, -1, 0
    print(f"녹화: {out}  (q/Esc = 중단)")
    print(f"[1/{len(STEPS)}] {STEPS[0][3]}")
    try:
        while step < len(STEPS):
            ok, frame = cap.read()
            if not ok:
                continue
            now = time.perf_counter()
            ms = max(int((now - t0) * 1000), last_ms + 1)
            last_ms = ms
            res = lmk.detect_for_video(mp.Image(image_format=mp.ImageFormat.SRGB,
                                                data=cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)), ms)
            h, wd = frame.shape[:2]
            label, pose, say, _ = STEPS[step]
            el = now - step_t
            recording = el >= PREP_S
            r = None
            if res.hand_landmarks:
                lm = np.array([(p.x, p.y, p.z) for p in res.hand_landmarks[0]])
                wl = np.array([(p.x, p.y, p.z) for p in res.hand_world_landmarks[0]])
                r = ratios(lm, wl, wd / h)
                pts = [(int(x * wd), int(y * h)) for x, y, _ in lm]
                for i, j in LINES:
                    cv2.line(frame, pts[i], pts[j], (0, 0, 255), 2)
                if recording:
                    w.writerow([f"{now - t0:.3f}", step + 1, label, pose, f"{res.handedness[0][0].score:.3f}"]
                               + [f"{v:.4f}" for v in r] + [f"{v:.5f}" for v in lm.ravel()]
                               + [f"{v:.5f}" for v in wl.ravel()])
                    n += 1
            img = cv2.flip(frame, 1)
            col = (0, 200, 0) if recording else (0, 200, 255)
            cv2.putText(img, f"{step + 1}/{len(STEPS)} {say}", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.65, col, 2)
            cv2.putText(img, f"REC {REC_S - (el - PREP_S):.1f}s" if recording else f"get ready {PREP_S - el:.1f}s",
                        (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.7, col, 2)
            txt = "no hand" if r is None else f"2D {r[0]:.2f}   3D {r[1]:.2f}   world {r[2]:.2f}   (close<0.22 open>0.30)"
            cv2.putText(img, txt, (10, h - 20), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
            cv2.imshow("pinch_check", img)
            if cv2.waitKey(1) & 0xFF in (ord("q"), 27):
                break
            if el >= PREP_S + REC_S:
                step, step_t = step + 1, now
                if step < len(STEPS):
                    print(f"[{step + 1}/{len(STEPS)}] {STEPS[step][3]}")
    finally:
        f.close()
        cap.release()
        lmk.close()
        cv2.destroyAllWindows()
    print(f"저장: {out} ({n}프레임)")


if __name__ == "__main__":
    main()
