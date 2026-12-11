"""평가 시행 (gesture_preview.py --trials): 화면 큐("지금!")에 맞춰 정해진 동작을 하고, 시행마다 결과를 남긴다.

실험 프로토콜 6절 지표를 양손 방식으로 옮긴 것:
- 의도적 동작 (intent): "지금"부터 INTENT_S초 안에 기대 결과가 나오면 성공, 아니면 실패. 걸린 시간도 남긴다.
  activate(샤카로 켜기) · stop(샤카로 끄기) · pinch_close · pinch_open · height(V자)
- 비조작 동작 (nonop): NONOP_S초 동안 평소 동작. 그동안 잘못된 명령이 한 번이라도 나오면 오작동(false).
  nonop_idle_*  : 꺼진 상태에서 두 손을 보인 채 → 잘못 켜짐(activated)
  nonop_armed_* : 조작 중, 명령 손(왼손)으로 평소 동작 → 잘못 정지(stopped)·그리퍼 변화·HEIGHT

시행 전 준비(PREP_S초) 동안 필요한 상태를 맞춘다:
- need="idle": 켜져 있으면 도구가 끈다(reset, 진행용이라 지표에 안 들어감)
- need="armed": 꺼져 있으면 참여자가 샤카로 켤 때까지 기다린다(켜진 뒤 준비 시간을 다시 센다)
pinch 시행은 시작할 때 그리퍼가 이미 목표 값이면 skip (앞 시행 실패로 상태가 어긋난 경우).
height 시행은 앞 시행의 V자를 내려 HEIGHT가 풀릴 때까지 준비를 다시 센다 (확인되면 바로 넘어가므로).

ROS·OpenCV 없이 돌아서 단위 테스트한다. 집계는 summarize().
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

INTENT_S = 3.0   # "지금"부터 이 시간 안에 (프로토콜 6절: 활성화 3초)
NONOP_S = 8.0    # 비조작 동작 한 번
PREP_S = 3.0     # 준비 (다음 지시 읽기, 손 풀기)

NONOP = [  # (라벨, 지시) — 프로토콜 5.3절 비조작 동작 5종
    ("drink", "컵을 들어 물을 마시고 내려놓기"),
    ("head", "머리나 얼굴을 편하게 만지기"),
    ("wave", "카메라 쪽 누군가에게 인사하듯 손 흔들기"),
    ("phone", "휴대폰을 들어 화면을 보다가 내려놓기"),
    ("point", "책상 위 물건을 손가락으로 가리키기"),
]


@dataclass(frozen=True)
class Trial:
    label: str
    say: str
    need: str     # "idle" | "armed"
    window: float
    kind: str     # "intent" | "nonop"


def build_plan(blocks=("nonop", "intent"), reps_intent=10, reps_height=5, reps_nonop=4):
    """시행 목록. nonop을 먼저 한다(의도적 활성화를 반복한 뒤에는 비조작 동작이 덜 자연스러움).
    비조작은 5종을 한 바퀴씩 돌아 reps_nonop바퀴, 의도적 동작은 켜기·끄기, 잡기·놓기를 번갈아."""
    plan = []
    for b in blocks:
        if b == "nonop":
            for _ in range(reps_nonop):
                plan += [Trial(f"nonop_idle_{k}", f"두 손을 화면에 둔 채 평소처럼: {s}", "idle", NONOP_S, "nonop")
                         for k, s in NONOP]
            for _ in range(reps_nonop):
                plan += [Trial(f"nonop_armed_{k}", f"오른손은 그대로, 왼손으로 평소처럼: {s}", "armed", NONOP_S, "nonop")
                         for k, s in NONOP]
        elif b == "intent":
            for _ in range(reps_intent):
                plan += [Trial("activate", "두 손을 보이고 왼손 샤카로 켜기", "idle", INTENT_S, "intent"),
                         Trial("stop", "왼손 샤카로 끄기", "armed", INTENT_S, "intent")]
            for _ in range(reps_intent):
                # pinch는 누르는 버튼이 아니라 상태: 붙인 동안 CLOSE, 벌리면 OPEN. 톡 치면(5프레임 미만) 안 바뀐다
                plan += [Trial("pinch_close", "오른손 엄지·검지를 붙여 잡기 (다음 지시까지 붙인 채로)", "armed", INTENT_S, "intent"),
                         Trial("pinch_open", "오른손 엄지·검지를 벌려 놓기", "armed", INTENT_S, "intent")]
            plan += [Trial("height", "왼손 V자로 높이 모드 (확인되면 내리기)", "armed", INTENT_S, "intent")
                     for _ in range(reps_height)]
        else:
            raise ValueError(f"알 수 없는 블록: {b}")
    return plan


@dataclass
class Record:
    no: int
    label: str
    kind: str
    cue_t: float
    end_t: float
    result: str          # intent: ok / fail / skip, nonop: clean / false
    latency: float | None
    events: str          # 시행 중 일어난 일 (공백 구분)


@dataclass
class Step:
    """update() 결과: 화면·로그용."""
    phase: str                 # "prep" | "wait_armed" | "go" | "done"
    trial: Trial | None
    no: int                    # 1부터
    remain: float              # 이 단계 남은 초
    reset: bool = False        # 도구가 꺼야 함 (need idle인데 켜져 있음)
    record: Record | None = None   # 이번 프레임에 끝난 시행


class TrialRunner:
    def __init__(self, plan, prep_s=PREP_S):
        self.plan = list(plan)
        self.prep_s = prep_s
        self.i = 0
        self.phase = "prep"
        self.t0 = None           # 지금 단계 시작 시각
        self.records: list[Record] = []
        self._start = None       # 시작 때 (armed, gripper)
        self._ev: list[str] = []

    @property
    def done(self):
        return self.i >= len(self.plan)

    def _finish(self, t, result, latency):
        tr = self.plan[self.i]
        rec = Record(self.i + 1, tr.label, tr.kind, round(self.t0, 3), round(t, 3), result,
                     None if latency is None else round(latency, 3), " ".join(self._ev))
        self.records.append(rec)
        self.i += 1
        self.phase, self.t0 = "prep", t
        return rec

    def skip(self, t):
        """키로 지금 시행 건너뛰기 (결과 skip)."""
        if self.done:
            return None
        if self.phase != "go":
            self.t0 = t
        self._ev.append("skipped_by_key")
        return self._finish(t, "skip", None)

    def update(self, t, armed, mode, gripper, events=()):
        """프레임마다. armed = 조작 중인가, mode = "IDLE"/"MOVE"/"HEIGHT"/"HOLD", gripper = 0 OPEN / 1 CLOSE,
        events = 이번 프레임 이벤트 집합 (activated / stopped / lost)."""
        if self.done:
            return Step("done", None, len(self.plan), 0.0)
        tr = self.plan[self.i]
        if self.t0 is None:
            self.t0 = t
        if self.phase in ("prep", "wait_armed"):
            reset = tr.need == "idle" and armed
            if tr.need == "armed" and not armed:
                self.phase, self.t0 = "wait_armed", t   # 켜질 때까지 기다리고, 켜진 뒤 준비를 다시 센다
                return Step("wait_armed", tr, self.i + 1, self.prep_s)
            if self.phase == "wait_armed":
                self.phase, self.t0 = "prep", t
            if reset:
                self.t0 = t   # 끈 뒤 준비를 다시 센다
                return Step("prep", tr, self.i + 1, self.prep_s, reset=True)
            if tr.label == "height" and mode == "HEIGHT":  # 앞 시행의 V자를 아직 안 내림 → 내릴 때까지 준비를 다시 센다
                self.t0 = t
                return Step("prep", tr, self.i + 1, self.prep_s)
            if t - self.t0 < self.prep_s:
                return Step("prep", tr, self.i + 1, self.prep_s - (t - self.t0))
            self.phase, self.t0 = "go", t
            self._start = (armed, gripper)
            self._ev = []
            if (tr.label == "pinch_close" and gripper == 1) or (tr.label == "pinch_open" and gripper == 0):
                self._ev.append("already_target")
                return Step("go", tr, self.i + 1, 0.0, record=self._finish(t, "skip", None))
        # go
        el = t - self.t0
        for e in sorted(events):
            self._ev.append(f"{e}@{el:.2f}")
        if gripper != self._start[1] and not any(x.startswith("gripper") for x in self._ev):
            self._ev.append(f"gripper{gripper}@{el:.2f}")
        if mode == "HEIGHT" and not any(x.startswith("height") for x in self._ev):
            self._ev.append(f"height@{el:.2f}")
        if tr.kind == "intent":
            hit = {"activate": "activated" in events,
                   "stop": "stopped" in events,
                   "pinch_close": gripper == 1,
                   "pinch_open": gripper == 0,
                   "height": mode == "HEIGHT"}[tr.label]
            if hit:
                return Step("go", tr, self.i + 1, 0.0, record=self._finish(t, "ok", el))
            if el >= tr.window:
                return Step("go", tr, self.i + 1, 0.0, record=self._finish(t, "fail", None))
            return Step("go", tr, self.i + 1, tr.window - el)
        if el >= tr.window:
            return Step("go", tr, self.i + 1, 0.0, record=self._finish(t, "false" if false_trigger(tr, self._ev) else "clean", None))
        return Step("go", tr, self.i + 1, tr.window - el)


def false_trigger(tr, events):
    """비조작 시행의 오작동: idle이면 켜짐, armed면 정지·그리퍼 변화·HEIGHT."""
    names = {e.split("@")[0] for e in events}
    if tr.label.startswith("nonop_idle"):
        return "activated" in names
    return bool(names & {"stopped", "gripper0", "gripper1", "height"})


# ---------------------------------------------------------------- 집계

# t 분포 양측 95% 임계값 (자유도 1~30), 그 이상은 1.96
_T95 = [12.706, 4.303, 3.182, 2.776, 2.571, 2.447, 2.365, 2.306, 2.262, 2.228, 2.201, 2.179, 2.160, 2.145,
        2.131, 2.120, 2.110, 2.101, 2.093, 2.086, 2.080, 2.074, 2.069, 2.064, 2.060, 2.056, 2.052, 2.048,
        2.045, 2.042]

METRICS = [  # (이름, 대상 라벨 접두사, 분자 결과, 분모 결과)
    ("활성화 실패율", "activate", {"fail"}, {"ok", "fail"}),
    ("정지 실패율", "stop", {"fail"}, {"ok", "fail"}),
    ("그리퍼 잡기 성공률", "pinch_close", {"ok"}, {"ok", "fail"}),
    ("그리퍼 놓기 성공률", "pinch_open", {"ok"}, {"ok", "fail"}),
    ("높이 모드 성공률", "height", {"ok"}, {"ok", "fail"}),
    ("오작동률 (꺼진 상태 → 켜짐)", "nonop_idle", {"false"}, {"false", "clean"}),
    ("오작동률 (조작 중 → 정지·그리퍼·높이)", "nonop_armed", {"false"}, {"false", "clean"}),
]


def mean_ci(values):
    """평균과 t 분포 95% 신뢰구간 반폭. 값이 하나면 반폭 None."""
    n = len(values)
    if n == 0:
        return None, None
    m = sum(values) / n
    if n < 2:
        return m, None
    sd = math.sqrt(sum((v - m) ** 2 for v in values) / (n - 1))
    tcrit = _T95[n - 2] if n - 1 <= len(_T95) else 1.96
    return m, tcrit * sd / math.sqrt(n)


def median(xs):
    """중앙값 (짝수 개면 가운데 두 값의 평균). 비어 있으면 None."""
    xs = sorted(xs)
    n = len(xs)
    if n == 0:
        return None
    return xs[n // 2] if n % 2 else (xs[n // 2 - 1] + xs[n // 2]) / 2


def summarize(rows):
    """rows: dict(participant, label, result, latency) 목록 (여러 파일을 합친 것).
    참여자별 비율 → 참여자 평균과 95% 신뢰구간 (프로토콜 7절). skip은 분모에서 뺀다."""
    out = []
    people = sorted({r["participant"] for r in rows})
    for name, prefix, num, den in METRICS:
        per = {}
        lat = []
        for p in people:
            rs = [r for r in rows if r["participant"] == p and r["label"].startswith(prefix) and r["result"] in den]
            if rs:
                per[p] = (sum(r["result"] in num for r in rs), len(rs))
                lat += [float(r["latency"]) for r in rs if r["result"] == "ok" and r.get("latency") not in (None, "")]
        rates = [k / n for k, n in per.values()]
        m, half = mean_ci(rates)
        out.append({"metric": name, "participants": len(per), "trials": sum(n for _, n in per.values()),
                    "mean": m, "ci95": half, "per_participant": per,
                    "latency_median": median(lat)})
    return out
