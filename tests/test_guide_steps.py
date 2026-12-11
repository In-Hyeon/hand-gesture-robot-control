"""미리보기 가이드·평가 시행 문구가 조작 손(오른손) pinch 기준인지 (12/8 팀 합의)."""
import importlib.util
import math
import unittest
from pathlib import Path

try:
    import cv2  # noqa: F401
    _spec = importlib.util.spec_from_file_location(
        "gesture_preview", Path(__file__).resolve().parent.parent / "tools" / "gesture_preview.py")
    gp = importlib.util.module_from_spec(_spec)
    _spec.loader.exec_module(gp)
except ModuleNotFoundError:
    gp = None

from hand_teleop.gesture.trials import build_plan


def _st(cmd_pinch, grips=(0,), grip0=0):
    return {"seg_cmd_pinch": cmd_pinch, "seg_grips": set(grips), "seg_grip0": grip0, "seg_ctrl": set()}


_FR = {"armed": True, "mode": "MOVE"}


class TrialCueTest(unittest.TestCase):
    def test_pinch_cues_use_right_hand(self):
        plan = build_plan(("intent",), reps_intent=1, reps_height=1)
        for tr in plan:
            if tr.label.startswith("pinch"):
                self.assertIn("오른손", tr.say)
                self.assertNotIn("왼손", tr.say)


@unittest.skipUnless(gp is not None, "opencv 필요")
class GuideStepsTest(unittest.TestCase):
    def test_pinch_steps_use_right_hand(self):
        self.assertTrue(gp.GUIDE[6][0].startswith("오른손"))
        self.assertTrue(gp.GUIDE[7][0].startswith("오른손"))

    def test_step9_left_pinch_keeps_gripper(self):
        check = gp.GUIDE[8][2]
        self.assertTrue(check(_st(0.15), _FR))                   # 왼손 pinch, 그리퍼 그대로 → 통과
        self.assertFalse(check(_st(math.inf), _FR))              # 왼손 pinch를 안 함
        self.assertFalse(check(_st(0.15, grips=(0, 1)), _FR))    # 그리퍼가 바뀜 → 실패
        self.assertFalse(check(_st(0.15), {"armed": True, "mode": "HOLD"}))

    def test_fist_palm_step9_is_separate(self):
        self.assertIn("주먹", gp.FIST_PALM_STEP9[0])
        self.assertNotEqual(gp.GUIDE[8][0], gp.FIST_PALM_STEP9[0])


if __name__ == "__main__":
    unittest.main()
