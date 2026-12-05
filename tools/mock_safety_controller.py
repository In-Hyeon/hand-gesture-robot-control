"""ROS test controller. Its command topic has no robot driver."""

import json
from pathlib import Path
import time

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger

from hand_teleop.safety import JointCommand, SafetyConfig, SafetyGate
from hand_teleop.safety_ros import SafetyROS


ROOT = Path(__file__).resolve().parents[1]
NAMES = ("joint1", "joint2")


class MockSafetyController(Node):
    def __init__(self, *, hand_input_ready=None):
        super().__init__("safety_mock")
        self.output = self.create_publisher(String, "~/output", 10)
        self.halted = True
        self.activated_at = 0
        config = SafetyConfig.from_file(
            (ROOT / "tests/fixtures/mock_arm.urdf").read_text(encoding="utf-8"),
            ROOT / "config/safety_mock.json",
        )
        self.gate = SafetyGate(config, self.halt, lambda: self.halted,
                               hand_input_ready=hand_input_ready)
        self.safety = SafetyROS(self, self.gate)
        self.create_service(Trigger, "~/activate", self.activate)
        self.create_subscription(JointState, "~/command", self.command, 10)
        self.create_subscription(JointState, "~/joint_states", self.safety.observe_joint_state, 10)
        if self.declare_parameter("generate_feedback", True).value:
            self.create_timer(1.0 / 30.0, self.mock_feedback)

    def mock_feedback(self):
        message = JointState()
        message.header.stamp = self.get_clock().now().to_msg()
        message.name = list(NAMES)
        message.position = [0.0] * len(NAMES)
        self.safety.observe_joint_state(message)

    def emit(self, event, velocities):
        self.output.publish(String(data=json.dumps({
            "event": event, "velocities": velocities, "monotonic_ns": time.monotonic_ns(),
        })))

    def halt(self):
        self.halted = True
        self.emit("HALT", dict.fromkeys(NAMES, 0.0))

    def activate(self, request, response):
        response.success = self.gate.activate()
        if response.success:
            self.activated_at = self.get_clock().now().nanoseconds
        response.message = self.gate.state.value
        self.safety.publish_status()
        return response

    def command(self, message):
        stamp = Time.from_msg(message.header.stamp).nanoseconds
        if not 0 < stamp <= self.get_clock().now().nanoseconds:
            return
        if self.gate.check_input(message.velocity) and stamp > self.activated_at:
            velocities = dict(zip(message.name, message.velocity))
            if len(message.name) != len(message.velocity) or len(velocities) != len(message.name):
                velocities = {}
            self.gate.submit([JointCommand(velocities=velocities)], self.send)
        self.safety.publish_status()

    def send(self, points):
        self.halted = False
        self.emit("MOVE", points[0].velocities)


def main():
    rclpy.init()
    node = MockSafetyController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
