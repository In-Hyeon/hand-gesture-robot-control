"""평가 시행 결과(gesture_preview.py --trials 가 만든 *_trials.csv)를 모아 지표 표를 만든다.

    python tools/evaluate_trials.py runs/*_trials.csv
    python tools/evaluate_trials.py runs/*_trials.csv --by-condition      # 조건(거리·각도)별로 따로
    python tools/evaluate_trials.py runs/*_trials.csv --md results.md     # 마크다운으로 저장

참여자별 비율을 먼저 내고, 참여자 평균과 t 분포 95% 신뢰구간을 낸다(같은 사람의 시행은 독립이 아니므로).
skip(건너뜀·시작 상태 어긋남)은 분모에서 뺀다. 참여자 ID가 비어 있으면 파일 이름을 쓴다.

처리 속도: X_trials.csv 옆의 X_perf.csv(모든 프레임)를 찾아 참여자별 FPS·손 인식·제스처 판별 시간 표를 붙인다.
_perf.csv가 없는 예전 기록은 프레임 로그 X.csv의 t로 FPS만 낸다(FPS가 낮아 안 남긴 프레임이 빠져 높게 나옴).
"""
import argparse
import csv
import glob
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from hand_teleop.gesture.perf import TARGET_FPS, perf_stats  # noqa: E402
from hand_teleop.gesture.trials import summarize  # noqa: E402


def load(paths):
    rows = []
    for p in paths:
        with open(p, encoding="utf-8") as f:
            for r in csv.DictReader(f):
                r["participant"] = r.get("participant") or Path(p).stem
                r["latency"] = r.get("latency_s", "")
                r["_file"] = p
                rows.append(r)
    return rows


def table(rows, title):
    lines = [f"### {title}", "", "| 지표 | 참여자 | 시행 | 평균 | 95% CI | 참여자별 | 걸린 시간 중앙값 |",
             "|---|---|---|---|---|---|---|"]
    for m in summarize(rows):
        if m["mean"] is None:
            lines.append(f"| {m['metric']} | 0 | 0 | - | - | - | - |")
            continue
        ci = f"±{m['ci95'] * 100:.1f}%p" if m["ci95"] is not None else "-"
        per = ", ".join(f"{p} {k}/{n}" for p, (k, n) in m["per_participant"].items())
        lat = f"{m['latency_median']:.2f}초" if m["latency_median"] is not None else "-"
        lines.append(f"| {m['metric']} | {m['participants']} | {m['trials']} | {m['mean'] * 100:.1f}% | {ci} | {per} | {lat} |")
    return "\n".join(lines) + "\n"


def perf_source(trials_path):
    """X_trials.csv → (X_perf.csv 또는 X.csv, 모든 프레임인지). 없으면 (None, False)."""
    p = Path(trials_path)
    stem = p.stem[:-len("_trials")] if p.stem.endswith("_trials") else p.stem
    for name, full in ((stem + "_perf.csv", True), (stem + ".csv", False)):
        if (p.parent / name).exists():
            return p.parent / name, full
    return None, False


def fmt_ms(v, d):
    return "/".join(f"{x:.{d}f}" for x in v) if v else "-"


def perf_table(paths, rows):
    who = {}
    for r in rows:
        who.setdefault(r["_file"], r["participant"])
    lines = ["### 처리 속도", "", f"| 참여자 | 파일 | 프레임 | FPS | 느린 5% FPS | {TARGET_FPS:.0f} FPS 초과 | "
             "손 인식 ms (중앙값/95%/최대) | 제스처 판별 ms (중앙값/95%/최대) |", "|---|---|---|---|---|---|---|---|"]
    found = 0
    for tp in paths:
        src, full = perf_source(tp)
        if src is None:
            continue
        with open(src, encoding="utf-8") as f:
            s = perf_stats(list(csv.DictReader(f)))
        if s["fps"] is None:
            continue
        found += 1
        note = "" if full else " (기록된 프레임만)"
        lines.append(f"| {who.get(tp, Path(tp).stem)} | {src.name}{note} | {s['frames']} | {s['fps']:.1f} | "
                     f"{s['fps_p5']:.1f} | {s['above'] * 100:.0f}% | {fmt_ms(s['track_ms'], 1)} | "
                     f"{fmt_ms(s['gesture_ms'], 2)} |")
    return "\n".join(lines) + "\n" if found else ""


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("files", nargs="+", help="*_trials.csv (와일드카드 가능)")
    ap.add_argument("--by-condition", action="store_true", help="조건별 표를 따로")
    ap.add_argument("--md", help="결과를 이 마크다운 파일로도 저장")
    a = ap.parse_args()
    paths = sorted({p for pat in a.files for p in (glob.glob(pat) or [pat])})
    rows = load(paths)
    if not rows:
        raise SystemExit("시행 결과가 없다")
    out = [f"파일 {len(paths)}개, 시행 {len(rows)}개 중 skip {sum(r['result'] == 'skip' for r in rows)}개는 분모에서 뺌\n",
           table(rows, "전체")]
    if a.by_condition:
        for c in sorted({r.get("condition", "") for r in rows}):
            out.append(table([r for r in rows if r.get("condition", "") == c], f"조건: {c or '(없음)'}"))
    pt = perf_table(paths, rows)
    if pt:
        out.append(pt)
    text = "\n".join(out)
    print(text)
    if a.md:
        Path(a.md).write_text(text, encoding="utf-8")


if __name__ == "__main__":
    main()
