"""Operator STOP/RESET panel. Space acts only while this window has focus."""

import json
import tkinter as tk

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger


STATE_LABELS = {"WAITING_FOR_MODEL": "로봇 모델 수신 대기", "READY": "조종 대기",
                "RUNNING": "조종 활성화됨", "STOPPED": "정지됨"}
FAULT_LABELS = {
    "OPERATOR_STOP": "사용자가 정지함",
    "HAND_INPUT_TIMEOUT": "카메라 입력 연결이 끊김",
    "COMMAND_INPUT_TIMEOUT": "새 프레임의 로봇 명령 수신이 끊김",
    "ROS_CLOCK_RESET": "ROS 시계가 이전 시각으로 돌아감",
    "HAND_CLOCK_RESET": "손 인식 메시지 시각이 초기화됨",
    "HOLD_DISPATCH_FAILED": "자세 유지 명령을 보내지 못함",
    "JOINT_FEEDBACK_TIMEOUT": "관절 상태 수신이 끊김",
    "JOINT_CLOCK_RESET": "관절 상태 시각이 초기화됨",
    "STALE_JOINT_FEEDBACK": "오래된 관절 상태가 들어옴",
    "INVALID_JOINT_FEEDBACK": "잘못된 관절 상태가 들어옴",
    "INVALID_HAND_STATE": "잘못된 손 인식 상태가 들어옴",
    "INVALID_INPUT": "손 좌표 또는 로봇 목표 좌표가 잘못됨",
    "INVALID_COMMAND": "잘못된 이동 명령이 들어옴",
    "JOINT_JUMP": "관절 각도가 급격히 변함",
    "JOINT_LIMIT_EXCEEDED": "관절이 허용 각도를 벗어남",
    "JOINT_VELOCITY_LIMIT": "이동 명령이 관절 속도 한계를 넘음",
    "COMMAND_JOINT_LIMIT": "이동 명령이 관절 각도 한계를 넘음",
    "COMMAND_DISPATCH_FAILED": "이동 명령 전송에 실패함",
}


def build_panel(window, stop, reset, status, feedback, start=None):
    window.title("가제보 안전 제어" if start is not None else "로봇 안전 제어")
    state = tk.Label(window, textvariable=status, height=3, padx=18, pady=12, wraplength=320)
    state.pack(fill="x")
    stop_button = tk.Button(window, text="정지 [스페이스바]", command=stop,
                            bg="#b91c1c", activebackground="#991b1b",
                            fg="white", activeforeground="white", padx=24, pady=14)
    stop_button.pack(fill="x", padx=14)
    reset_button = tk.Button(window, text="정지 해제", command=reset)
    reset_button.pack(pady=10)
    buttons = [stop_button, reset_button]
    if start is not None:
        start_button = tk.Button(window, text="조종 시작", command=start,
                                 bg="#15803d", activebackground="#166534",
                                 fg="white", activeforeground="white", padx=24, pady=14)
        start_button.pack(fill="x", padx=14, pady=(0, 10))
        buttons.append(start_button)
    result = tk.Label(window, textvariable=feedback, height=3, wraplength=320, padx=18, pady=8)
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

    window.update_idletasks()
    window.geometry(f"360x{window.winfo_reqheight()}")
    window.resizable(False, False)


def main():
    rclpy.init()
    node = Node("robot_safety_panel")
    window = None
    try:
        window = tk.Tk()
        window.protocol("WM_DELETE_WINDOW", window.quit)
        status = tk.StringVar(value="제어기 연결 대기 중")
        feedback = tk.StringVar()
        namespace = node.declare_parameter("safety_namespace", "/robot_safety").value
        stop_client = node.create_client(Trigger, namespace + "/stop")
        reset_client = node.create_client(Trigger, namespace + "/reset")
        gazebo_demo = node.declare_parameter("gazebo_demo", False).value
        hand_start = node.declare_parameter("hand_start", False).value
        if gazebo_demo or hand_start:
            hand_client = node.create_client(Trigger, "/hand/activate")
            feedback.set("카메라에 한 손을 보여준 뒤 ‘조종 시작’을 누르세요.")
        if gazebo_demo:
            control_client = node.create_client(Trigger, "/safety_mock/activate")
        controller_state = None
        start_request = 0

        def update(message):
            nonlocal controller_state
            try:
                data = json.loads(message.data)
                state = data["state"]
                if not isinstance(state, str):
                    raise TypeError("Controller state must be a string")
            except (ValueError, TypeError, KeyError):
                controller_state = None
                status.set("제어기 상태를 확인할 수 없습니다.")
                return
            controller_state = state
            fault = data.get("fault")
            text = STATE_LABELS.get(state, "알 수 없는 상태")
            if isinstance(fault, dict):
                reason = FAULT_LABELS.get(str(fault.get("reason")), "정지 원인 확인 필요")
                text += f"\n{reason}"
            if data.get("halt_error"):
                text += "\n제어기 정지 미확인"
            status.set(text)

        node.create_subscription(String, namespace + "/status", update, 1)

        def request(client, label, on_response):
            if not client.service_is_ready():
                feedback.set(f"‘{label}’ 요청을 보낼 수 없습니다. 연결을 확인하세요.")
                return

            def failed(exc):
                node.get_logger().warning(f"{label}: {exc}")
                feedback.set(f"‘{label}’ 요청에 실패했습니다.")

            def complete(future):
                try:
                    response = future.result()
                except Exception as exc:
                    failed(exc)
                    return
                on_response(response)

            try:
                client.call_async(Trigger.Request()).add_done_callback(complete)
            except Exception as exc:
                failed(exc)

        def safety_action(client, label, success, failure):
            nonlocal start_request
            start_request += 1
            request(client, label, lambda response: feedback.set(success if response.success else failure))

        def start():
            nonlocal start_request
            if controller_state not in ("READY", "RUNNING"):
                feedback.set("먼저 ‘정지 해제’를 누르세요." if controller_state == "STOPPED"
                             else "제어기 연결을 기다리는 중입니다.")
                return
            if gazebo_demo and not control_client.service_is_ready():
                feedback.set("가제보 제어기에 연결할 수 없습니다.")
                return
            start_request += 1
            request_id = start_request
            started = "카메라에 손을 보인 채 천천히 움직이세요."

            def control_ready(response):
                if request_id == start_request:
                    feedback.set(started if response.success else "조종을 시작할 수 없습니다. 위의 상태를 확인하세요.")

            def hand_ready(response):
                if request_id != start_request:
                    return
                if not response.success:
                    feedback.set("카메라에 한 손을 보여준 뒤 ‘조종 시작’을 누르세요.")
                elif not gazebo_demo:
                    feedback.set("손 인식이 활성화됐습니다. 제어기 상태를 확인하세요.")
                elif controller_state == "RUNNING":
                    feedback.set(started)
                elif controller_state == "READY":
                    request(control_client, "조종 시작", control_ready)

            request(hand_client, "손 인식 시작", hand_ready)

        def stop():
            safety_action(stop_client, "정지", "정지 요청을 보냈습니다.", "제어기 정지 미확인. 위의 상태를 확인하세요.")

        def reset():
            safety_action(reset_client, "정지 해제", "정지가 해제됐습니다. 다시 시작할 수 있습니다.",
                          "정지가 해제되지 않았습니다. 위의 상태와 카메라 연결을 확인하세요.")

        build_panel(window, stop, reset, status, feedback,
                    start=start if gazebo_demo or hand_start else None)
        if hand_start and not gazebo_demo:
            window.title("로봇 안전 제어")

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
