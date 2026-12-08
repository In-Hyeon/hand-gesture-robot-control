"""ROS test controller. Its command topic has no robot driver."""

import json
from pathlib import Path
import time

import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, String
from std_srvs.srv import Trigger

from hand_teleop.safety import JointCommand, SafetyConfig, SafetyGate, State
from hand_teleop.safety_ros import SafetyROS


ROOT = Path(__file__).resolve().parents[1]
NAMES = ("joint1", "joint2")
HAND_TIMEOUT_NS = 200_000_000  # The HandState contract, used only in the mock.
MOCK_SPEED = 0.1


class MockSafetyController(Node):
    def __init__(self, *, hand_input_ready=None):
        super().__init__("safety_mock")
        self.output = self.create_publisher(String, "~/output", 10)
        self.halted = True
        self.activated_at = 0
        self.hand_deadline = 0
        self.command_deadline = self.command_stamp = 0
        self.hand_stamp = 0
        self.hand_anchor = None
        self.sim_stationary = False
        self.halt_stamp = 0
        self.input_source = self.declare_parameter(
            "input_source", "joint_command", ParameterDescriptor(read_only=True)).value
        if self.input_source not in ("joint_command", "hand_state"):
            raise ValueError("input_source must be joint_command or hand_state")
        gazebo = self.declare_parameter("gazebo", False, ParameterDescriptor(read_only=True)).value
        self.sim_output = {name: self.create_publisher(
            Float64, f"/safety_sim/{name}/cmd_vel", 10) for name in NAMES} if gazebo else {}
        if self.input_source == "hand_state":
            hand_input_ready = self.hand_stream_ready
        config = SafetyConfig.from_file(
            (ROOT / "tests/fixtures/mock_arm.urdf").read_text(encoding="utf-8"),
            ROOT / "config/safety_mock.json",
        )
        self.gate = SafetyGate(config, self.halt, self.halt_confirmed,
                               hand_input_ready=hand_input_ready)
        self.safety = SafetyROS(self, self.gate, poll=self.poll_safety)
        self.create_service(Trigger, "~/activate", self.activate)
        if self.input_source == "hand_state":
            from hand_teleop_msgs.msg import HandState

            self.create_subscription(HandState, "/hand/state", self.hand_state, 1)
        else:
            self.create_subscription(JointState, "~/command", self.command, 10)
        self.create_subscription(JointState, "~/joint_states", self.observe_joint_state, 10)
        generate_feedback = self.declare_parameter("generate_feedback", not gazebo).value
        if gazebo and generate_feedback:
            raise ValueError("Gazebo mode requires actual simulator joint feedback")
        if generate_feedback:
            self.create_timer(1.0 / 30.0, self.mock_feedback)

    def mock_feedback(self):
        message = JointState()
        message.header.stamp = self.get_clock().now().to_msg()
        message.name = list(NAMES)
        message.position = [0.0] * len(NAMES)
        self.safety.observe_joint_state(message)

    def emit(self, event, velocities):
        for name, publisher in self.sim_output.items():
            publisher.publish(Float64(data=velocities[name]))
        self.output.publish(String(data=json.dumps({
            "event": event, "velocities": velocities, "monotonic_ns": time.monotonic_ns(),
        })))

    def halt(self):
        self.hand_anchor = None
        self.halted = True
        self.sim_stationary = False
        self.halt_stamp = self.get_clock().now().nanoseconds
        self.emit("HALT", dict.fromkeys(NAMES, 0.0))

    def observe_joint_state(self, message):
        if self.safety.observe_joint_state(message) and self.sim_output:
            velocities = dict(zip(message.name, message.velocity))
            stamp = message.header.stamp.sec * 10**9 + message.header.stamp.nanosec
            if self.halt_stamp > self.get_clock().now().nanoseconds + 50_000_000:
                self.halt()
            self.sim_stationary = (stamp > self.halt_stamp
                                   and all(abs(velocities.get(name, float("inf"))) < 0.01 for name in NAMES))

    def halt_confirmed(self):
        if (self.gate.fault is not None and self.gate.fault.reason == "COMMAND_INPUT_TIMEOUT"
                and time.monotonic_ns() >= self.command_deadline):
            return False
        return self.halted and (not self.sim_output or self.sim_stationary)

    def poll_safety(self):
        if (self.input_source == "joint_command" and self.gate.state is State.RUNNING
                and not self.halted and time.monotonic_ns() >= self.command_deadline):
            self.gate.stop("COMMAND_INPUT_TIMEOUT")
        self.gate.poll()

    def activate(self, request, response):
        response.success = self.gate.activate()
        if response.success:
            self.activated_at = self.get_clock().now().nanoseconds
            self.command_stamp = self.activated_at
            self.hand_anchor = None
        response.message = self.gate.state.value
        self.safety.publish_status()
        return response

    def command(self, message):
        self.poll_safety()
        stamp = message.header.stamp.sec * 10**9 + message.header.stamp.nanosec
        age = self.get_clock().now().nanoseconds - stamp
        if stamp <= self.command_stamp or not 0 <= age < HAND_TIMEOUT_NS:
            return
        self.command_stamp = stamp
        self.gate.check_input(message.velocity)
        velocities = dict(zip(message.name, message.velocity))
        if len(message.name) != len(message.velocity) or len(velocities) != len(message.name):
            velocities = {}
        points = self.gate.checked_points([JointCommand(velocities=velocities)])
        if points is not None:
            self.command_deadline = time.monotonic_ns() + HAND_TIMEOUT_NS - age
            self.gate.submit(points, self.send)
        else:
            self.command_deadline = 0
        self.safety.publish_status()

    def hand_stream_ready(self):
        return time.monotonic_ns() < self.hand_deadline

    def hand_state(self, message):
        received_at = time.monotonic_ns()
        self.gate.poll()  # A packet arriving after a gap cannot bypass a stop.
        source_now = self.get_clock().now().nanoseconds
        if self.hand_stamp > source_now + 50_000_000:
            self.hand_stamp = self.hand_deadline = 0
            self.gate.poll()
            return
        stamp = message.header.stamp.sec * 10**9 + message.header.stamp.nanosec
        age = source_now - stamp
        if stamp <= self.hand_stamp or not 0 <= age < HAND_TIMEOUT_NS:
            return

        mode = message.mode
        active = mode in (message.MODE_MOVE, message.MODE_HEIGHT)
        if (not active and mode not in (message.MODE_IDLE, message.MODE_HOLD)
                or active and not message.hand_detected):
            self.hand_stamp = stamp
            self.hand_deadline = 0
            self.gate.stop("INVALID_HAND_STATE")
            return
        self.hand_stamp = stamp
        self.hand_deadline = received_at + HAND_TIMEOUT_NS - age
        if not active or stamp <= self.activated_at:
            self.hold()
            return
        coordinates = (message.x, message.y)
        if not self.gate.check_input(coordinates):
            return
        if self.hand_anchor is None or self.hand_anchor[0] != mode:
            self.hold()
            self.hand_anchor = (mode, *coordinates)
            return
        _, x, y = self.hand_anchor
        offsets = (message.x - x, message.y - y) if mode == message.MODE_MOVE else (0.0, message.y - y)
        velocities = {name: max(-MOCK_SPEED, min(MOCK_SPEED, 0.5 * offset))
                      for name, offset in zip(NAMES, offsets)}
        if not any(velocities.values()):
            self.hold(rebase=False)
            return
        self.gate.submit([JointCommand(velocities=velocities)], self.send)

    def hold(self, *, rebase=True):
        if rebase:
            self.hand_anchor = None
        if not self.halted:
            self.halted = True
            self.emit("HOLD", dict.fromkeys(NAMES, 0.0))

    def send(self, points):
        self.halted = not any(points[0].velocities.values())
        self.emit("MOVE", points[0].velocities)


def main():
    rclpy.init()
    node = MockSafetyController()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RCLError:
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
