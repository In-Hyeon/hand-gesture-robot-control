"""처리 속도 집계 (gesture_preview.py --log 옆 _perf.csv)."""
import pytest

from hand_teleop.gesture.perf import percentile, perf_stats


def frames(n, dt, t0=0.0, **cols):
    return [{"t": f"{t0 + i * dt:.4f}", **cols} for i in range(n)]


def test_percentile():
    assert percentile([], 50) is None
    assert percentile([3, 1, 2], 50) == 2
    assert percentile([0, 10], 95) == pytest.approx(9.5)
    assert percentile([5], 95) == 5


def test_steady_30fps():
    s = perf_stats(frames(91, 1 / 30))
    assert s["frames"] == 91
    assert s["fps"] == pytest.approx(30, abs=0.1)
    assert s["above"] == 1.0
    assert s["gaps"] == 0
    assert s["track_ms"] is None and s["gesture_ms"] is None  # 예전 로그(열 없음)도 FPS는 낸다


def test_gap_excluded_and_slow_frames():
    rows = frames(31, 1 / 30) + frames(11, 1 / 20, t0=3.0)  # 1초 30 FPS → 2초 끊김 → 0.5초 20 FPS
    s = perf_stats(rows)
    assert s["gaps"] == 1
    assert s["seconds"] == pytest.approx(1.5, abs=0.01)
    assert s["fps"] == pytest.approx(40 / 1.5, abs=0.1)
    assert s["above"] == pytest.approx(30 / 40)
    assert s["fps_p5"] == pytest.approx(20, abs=0.1)


def test_processing_times():
    rows = frames(20, 1 / 30, track_ms="12.0", gesture_ms="0.5")
    rows[-1]["track_ms"] = "40.0"
    rows[0]["gesture_ms"] = ""  # 빈 칸은 건너뛴다
    s = perf_stats(rows)
    med, p95, mx = s["track_ms"]
    assert med == 12.0 and mx == 40.0 and 12.0 <= p95 <= 40.0
    assert s["gesture_ms"] == (0.5, 0.5, 0.5)
