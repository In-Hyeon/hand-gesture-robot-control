"""평가 시행 진행·판정·집계 (gesture_preview.py --trials)."""
import pytest

from hand_teleop.gesture.trials import (INTENT_S, NONOP_S, PREP_S, Trial, TrialRunner, build_plan, mean_ci,
                                        median, summarize)

DT = 1 / 30


class Sim:
    """30 FPS로 시간을 흘리며 runner.update()를 부른다."""

    def __init__(self, plan):
        self.r = TrialRunner(plan)
        self.t = 0.0
        self.armed, self.mode, self.grip = False, "IDLE", 0
        self.resets = 0

    def run(self, secs, events_at=None):
        """secs초 동안. events_at = {경과초: 이벤트 집합} (그 시각 이후 첫 프레임에 한 번)."""
        pending = dict(events_at or {})
        start = self.t
        recs = []
        while self.t - start < secs - 1e-9:
            ev = set()
            for k in [k for k in pending if self.t - start >= k]:
                ev |= pending.pop(k)
            if "activated" in ev:
                self.armed, self.mode = True, "MOVE"
            if "stopped" in ev:
                self.armed, self.mode = False, "IDLE"
            s = self.r.update(self.t, self.armed, self.mode, self.grip, ev)
            if s.reset:
                self.armed, self.mode = False, "IDLE"
                self.resets += 1
            if s.record:
                recs.append(s.record)
            self.t += DT
        return recs


def test_plan_counts():
    plan = build_plan()
    labels = [p.label for p in plan]
    assert labels.count("activate") == 10 and labels.count("stop") == 10
    assert labels.count("pinch_close") == 10 and labels.count("pinch_open") == 10
    assert labels.count("height") == 5
    assert sum(lbl.startswith("nonop_idle") for lbl in labels) == 20
    assert sum(lbl.startswith("nonop_armed") for lbl in labels) == 20
    assert labels[0].startswith("nonop")  # 비조작 먼저
    with pytest.raises(ValueError):
        build_plan(("x",))


def test_activate_ok_with_latency_then_stop_fail():
    sim = Sim([Trial("activate", "", "idle", INTENT_S, "intent"), Trial("stop", "", "armed", INTENT_S, "intent")])
    recs = sim.run(PREP_S + 1.5, {PREP_S + 1.2: {"activated"}})
    assert [(r.label, r.result) for r in recs] == [("activate", "ok")]
    assert recs[0].latency == pytest.approx(1.2, abs=0.05)
    recs = sim.run(PREP_S + INTENT_S + 0.5)  # 끄지 않음 → 실패
    assert [(r.label, r.result) for r in recs] == [("stop", "fail")]
    assert sim.r.done


def test_idle_trial_resets_when_armed():
    sim = Sim([Trial("activate", "", "idle", INTENT_S, "intent")])
    sim.armed, sim.mode = True, "MOVE"
    sim.run(0.1)
    assert sim.resets == 1 and not sim.armed
    # 끈 뒤 준비를 다시 세므로 아직 "지금" 전
    assert sim.r.phase == "prep"


def test_armed_trial_waits_until_armed():
    sim = Sim([Trial("pinch_close", "", "armed", INTENT_S, "intent")])
    assert sim.run(10) == []  # 꺼져 있으면 무한정 기다림
    assert sim.r.phase == "wait_armed"
    sim.armed, sim.mode = True, "MOVE"
    assert sim.run(PREP_S - 0.2) == []  # 켜진 뒤 준비를 다시 셈
    assert sim.run(0.3) == [] and sim.r.phase == "go"
    sim.grip = 1
    recs = sim.run(1.0)
    assert recs[0].result == "ok"


def test_pinch_skip_when_already_target():
    sim = Sim([Trial("pinch_close", "", "armed", INTENT_S, "intent")])
    sim.armed, sim.mode, sim.grip = True, "MOVE", 1
    recs = sim.run(PREP_S + 0.2)
    assert recs[0].result == "skip" and "already_target" in recs[0].events


def test_nonop_idle_false_and_clean():
    plan = [Trial("nonop_idle_wave", "", "idle", NONOP_S, "nonop")] * 2
    sim = Sim(plan)
    recs = sim.run(PREP_S + NONOP_S + 0.2, {PREP_S + 2.0: {"activated"}})
    assert recs[0].result == "false"
    recs = sim.run(PREP_S + NONOP_S + 0.5)  # 다음 시행은 준비 때 꺼 주고 깨끗하게
    assert recs[0].result == "clean"


def test_nonop_armed_gripper_change_is_false_but_lost_is_not():
    plan = [Trial("nonop_armed_drink", "", "armed", NONOP_S, "nonop")] * 2
    sim = Sim(plan)
    sim.armed, sim.mode = True, "MOVE"
    sim.run(PREP_S + 1.0)
    sim.grip = 1  # 컵을 들다 pinch로 잘못 잡힘
    recs = sim.run(NONOP_S)
    assert recs[0].result == "false" and "gripper1" in recs[0].events
    sim.armed, sim.mode = True, "MOVE"
    recs = sim.run(PREP_S + 1.0, {PREP_S + 0.5: {"lost"}})
    sim.armed, sim.mode = False, "IDLE"  # 손 놓침 해제는 제스처 오작동이 아님
    recs += sim.run(NONOP_S)
    assert recs[-1].result == "clean" and "lost" in recs[-1].events


def test_skip_key():
    sim = Sim([Trial("height", "", "armed", INTENT_S, "intent")])
    rec = sim.r.skip(0.0)
    assert rec.result == "skip" and sim.r.done
    assert sim.r.skip(0.1) is None


def test_mean_ci():
    assert mean_ci([]) == (None, None)
    assert mean_ci([0.5]) == (0.5, None)
    m, h = mean_ci([0.0, 0.1, 0.2])
    assert m == pytest.approx(0.1) and h == pytest.approx(4.303 * 0.1 / 3 ** 0.5)


def test_summarize_per_participant_rates_and_skip_excluded():
    rows = ([{"participant": "T01", "label": "activate", "result": "ok", "latency": "1.0"}] * 9
            + [{"participant": "T01", "label": "activate", "result": "fail", "latency": ""}]
            + [{"participant": "T02", "label": "activate", "result": "ok", "latency": "2.0"}] * 10
            + [{"participant": "T02", "label": "activate", "result": "skip", "latency": ""}] * 3)
    m = {x["metric"]: x for x in summarize(rows)}["활성화 실패율"]
    assert m["per_participant"] == {"T01": (1, 10), "T02": (0, 10)}
    assert m["mean"] == pytest.approx(0.05) and m["trials"] == 20
    assert m["latency_median"] == pytest.approx(2.0)  # 1.0 아홉 개 + 2.0 열 개
    assert median([0.9, 1.1]) == pytest.approx(1.0) and median([]) is None


def test_height_waits_until_v_lowered():
    sim = Sim([Trial("height", "", "armed", INTENT_S, "intent")] * 2)
    sim.armed, sim.mode = True, "MOVE"
    sim.run(PREP_S + 0.2)
    sim.mode = "HEIGHT"
    recs = sim.run(PREP_S + 1.0)  # V자를 계속 유지: 첫 시행 성공, 둘째는 준비에 머묾
    assert [r.result for r in recs] == ["ok"] and sim.r.phase == "prep"
    sim.mode = "MOVE"
    assert sim.run(PREP_S + 0.2) == [] and sim.r.phase == "go"
