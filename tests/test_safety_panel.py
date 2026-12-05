import re
import unittest

try:
    import tkinter as tk
    from hand_teleop.safety_panel import build_panel
except ModuleNotFoundError:
    tk = None


@unittest.skipUnless(tk is not None, "Tk and ROS 2 must be available")
class SafetyPanelTest(unittest.TestCase):
    def setUp(self):
        try:
            self.window = tk.Tk()
        except tk.TclError as exc:
            self.skipTest(f"Display unavailable: {exc}")
        self.addCleanup(self.window.destroy)
        self.window.withdraw()

    def test_space_stop_binding_precedes_reset_button_binding(self):
        window = self.window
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

    def test_size_and_button_positions_stay_fixed_when_status_changes(self):
        window = self.window
        status, feedback = tk.StringVar(value="조종 대기"), tk.StringVar()
        build_panel(window, lambda: None, lambda: None, status, feedback, start=lambda: None)
        window.deiconify()
        window.update()
        buttons = [child for child in window.winfo_children() if isinstance(child, tk.Button)]
        size = window.winfo_width(), window.winfo_height()
        positions = [button.winfo_y() for button in buttons]
        self.assertEqual(size[0], 360)
        self.assertEqual(window.resizable(), (0, 0))

        status.set("정지됨\n카메라 입력 연결이 끊김\n제어기 정지 미확인")
        feedback.set("정지가 해제되지 않았습니다. 위의 상태와 카메라 연결을 확인하세요.")
        window.update()
        self.assertEqual((window.winfo_width(), window.winfo_height()), size)
        self.assertEqual([button.winfo_y() for button in buttons], positions)
