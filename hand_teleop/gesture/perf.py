"""처리 속도 집계 (gesture_preview.py --log 옆 *_perf.csv): FPS, 손 인식 시간, 제스처 판별 시간.

_perf.csv는 FPS가 낮아 프레임 로그에 안 남긴 프레임까지 모든 프레임을 한 줄씩 남긴다
(t, fps, track_ms, gesture_ms, recorded). 프레임 간격이 GAP_S보다 길면(카메라 멈춤·창 끌기 등)
그 간격은 FPS 계산에서 뺀다. ROS·OpenCV 없이 돌아서 단위 테스트한다.
"""
from __future__ import annotations

GAP_S = 0.5        # 이보다 긴 프레임 간격은 끊김으로 보고 뺀다
TARGET_FPS = 25.0  # 이 FPS 이하 프레임은 프레임 로그에 기록하지 않는다 (미리보기 --min-fps 기본값)


def percentile(xs, q):
    """q(0~100) 백분위수, 선형 보간. 비어 있으면 None."""
    xs = sorted(xs)
    if not xs:
        return None
    k = (len(xs) - 1) * q / 100
    lo = int(k)
    hi = min(lo + 1, len(xs) - 1)
    return xs[lo] + (xs[hi] - xs[lo]) * (k - lo)


def _floats(rows, key):
    out = []
    for r in rows:
        v = r.get(key)
        if v not in (None, ""):
            out.append(float(v))
    return out


def perf_stats(rows, gap_s=GAP_S, target_fps=TARGET_FPS):
    """rows: dict 목록 (t 필수, track_ms·gesture_ms는 있으면). 시간 순서대로.

    fps        : 끊김을 뺀 구간의 평균 FPS (프레임 간격 수 / 간격 합)
    fps_p5     : 느린 쪽 5% 프레임의 FPS (= 1 / 간격 95 백분위수)
    above      : 간격이 1/target_fps보다 짧은 프레임 비율 (target FPS를 넘긴 비율)
    gaps       : 뺀 끊김 수
    track_ms·gesture_ms : (중앙값, 95 백분위수, 최댓값), 열이 없으면 None
    """
    ts = _floats(rows, "t")
    dts = [b - a for a, b in zip(ts, ts[1:])]
    ok = [d for d in dts if 0 < d <= gap_s]
    out = {"frames": len(ts), "seconds": sum(ok), "gaps": sum(d > gap_s for d in dts),
           "fps": None, "fps_p5": None, "above": None}
    if ok:
        out["fps"] = len(ok) / sum(ok)
        out["fps_p5"] = 1 / percentile(ok, 95)
        out["above"] = sum(d < 1 / target_fps for d in ok) / len(ok)
    for key in ("track_ms", "gesture_ms"):
        v = _floats(rows, key)
        out[key] = (percentile(v, 50), percentile(v, 95), max(v)) if v else None
    return out
