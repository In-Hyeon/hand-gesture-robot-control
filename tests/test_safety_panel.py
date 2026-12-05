import re
import unittest

try:
    import tkinter as tk
    from hand_teleop.safety_panel import build_panel
except ModuleNotFoundError:
    tk = None


@unittest.skipUnless(tk is not None, "Tk and ROS 2 must be available")
class SafetyPanelTest(unittest.TestCase):
    def test_space_stop_binding_precedes_reset_button_binding(self):
        try:
            window = tk.Tk()
        except tk.TclError as exc:
            self.skipTest(f"Display unavailable: {exc}")
        self.addCleanup(window.destroy)
        window.withdraw()
        events = []
        build_panel(window, lambda: events.append("STOP"), lambda: events.append("RESET"),
                    tk.StringVar(value="READY"), tk.StringVar(), start=lambda: events.append("START"))
        stop, reset, start = [child for child in window.winfo_children() if isinstance(child, tk.Button)]
        self.assertEqual(window.title(), "가제보 안전 제어")
        self.assertEqual((stop.cget("text"), stop.cget("bg")), ("정지 [스페이스바]", "#b91c1c"))
        self.assertEqual(reset.cget("text"), "정지 해제")
        self.assertEqual((start.cget("text"), start.cget("bg")), ("조종 시작", "#15803d"))
        stop.invoke()
        tag = reset.bindtags()[0]
        self.assertEqual(tag, "SafetyStopShortcut")
        self.assertEqual(start.bindtags()[0], tag)
        # Tk interprets return code 3 (break) as "skip later bindtags". Evaluate
        # the actual scripts with dummy X-event fields, without taking focus.
        for event in ("<KeyPress-space>", "<KeyRelease-space>"):
            binding = window.bind_class(tag, event)
            binding = re.sub(r"%[A-Za-z#]", "0", binding)
            self.assertEqual(window.tk.call("catch", binding), 3, event)
        self.assertEqual(events, ["STOP", "STOP"])
        reset.invoke()
        self.assertEqual(events[-1], "RESET")
        start.invoke()
        self.assertEqual(events[-1], "START")
