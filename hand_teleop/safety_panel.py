"""Operator STOP/RESET panel. Space acts only while this window has focus."""

import json
import tkinter as tk

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger


def build_panel(window, stop, reset, status, feedback, start=None):
    window.title("Gazebo Safety" if start is not None else "Robot Safety")
    state = tk.Label(window, textvariable=status, padx=18, pady=12)
    state.pack(fill="x")
    stop_button = tk.Button(window, text="STOP  [Space]", command=stop,
                            bg="#b91c1c", activebackground="#991b1b",
                            fg="white", activeforeground="white", padx=24, pady=14)
    stop_button.pack(fill="x", padx=14)
    reset_button = tk.Button(window, text="RESET", command=reset)
    reset_button.pack(pady=10)
    buttons = [stop_button, reset_button]
    if start is not None:
        start_button = tk.Button(window, text="START CONTROL", command=start)
        start_button.pack(pady=(0, 10))
        buttons.append(start_button)
    result = tk.Label(window, textvariable=feedback, wraplength=320, padx=18, pady=8)
    result.pack(fill="x")

    def space(event):
        stop()
        return "break"

    # Handle Space before Tk's button bindings, including when RESET has focus.
    tag = "SafetyStopShortcut"
    window.bind_class(tag, "<KeyPress-space>", space)
    window.bind_class(tag, "<KeyRelease-space>", lambda event: "break")
    for widget in (window, state, *buttons, result):
        widget.bindtags((tag, *widget.bindtags()))


def main():
    rclpy.init()
    node = Node("robot_safety_panel")
    window = None
    try:
        window = tk.Tk()
        window.protocol("WM_DELETE_WINDOW", window.quit)
        status = tk.StringVar(value="Waiting for controller status")
        feedback = tk.StringVar()
        namespace = node.declare_parameter("safety_namespace", "/robot_safety").value
        stop_client = node.create_client(Trigger, namespace + "/stop")
        reset_client = node.create_client(Trigger, namespace + "/reset")
        gazebo_demo = node.declare_parameter("gazebo_demo", False).value
        if gazebo_demo:
            hand_client = node.create_client(Trigger, "/hand/activate")
            control_client = node.create_client(Trigger, "/safety_mock/activate")
        controller_state = None
        start_request = 0

        def update(message):
            nonlocal controller_state
            try:
                data = json.loads(message.data)
                state = data["state"]
            except (ValueError, TypeError, KeyError):
                controller_state = None
                status.set("Invalid controller status")
                return
            controller_state = state
            fault = data.get("fault")
            text = f"{state}: {fault.get('reason', 'unknown')}" if isinstance(fault, dict) else state
            if data.get("halt_error"):
                text += " (backend stop unconfirmed)"
            status.set(text)

        node.create_subscription(String, namespace + "/status", update, 1)

        def request(client, label, on_response=None):
            if not client.service_is_ready():
                feedback.set(f"{label} service unavailable")
                return

            def complete(future):
                try:
                    response = future.result()
                except Exception as exc:
                    feedback.set(f"{label} request failed: {exc}")
                    return
                if on_response is None:
                    feedback.set(response.message)
                else:
                    on_response(response)

            try:
                client.call_async(Trigger.Request()).add_done_callback(complete)
            except Exception as exc:
                feedback.set(f"{label} request failed: {exc}")

        def safety_action(client, label):
            nonlocal start_request
            start_request += 1
            request(client, label)

        def start():
            nonlocal start_request
            if controller_state not in ("READY", "RUNNING"):
                feedback.set("Press RESET first" if controller_state == "STOPPED"
                             else "Waiting for controller status")
                return
            if not control_client.service_is_ready():
                feedback.set("Gazebo controller service unavailable")
                return
            start_request += 1
            request_id = start_request

            def hand_ready(response):
                if request_id != start_request:
                    return
                if not response.success:
                    feedback.set("Show one hand, then press START CONTROL")
                elif controller_state == "RUNNING":
                    feedback.set("Hand ready. Move it slowly to steer the simulated arm.")
                elif controller_state == "READY":
                    request(control_client, "START CONTROL")

            request(hand_client, "Camera activation", hand_ready)

        build_panel(window, lambda: safety_action(stop_client, "STOP"),
                    lambda: safety_action(reset_client, "RESET"), status, feedback,
                    start=start if gazebo_demo else None)

        def spin():
            if rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0)
                window.after(15, spin)
            else:
                window.quit()

        window.after(0, spin)
        window.mainloop()
    finally:
        if window is not None:
            window.destroy()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
