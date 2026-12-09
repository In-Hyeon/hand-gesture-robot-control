"""ROS interfaces installed on the existing controller node."""

from dataclasses import asdict
import json
import time

from rclpy.clock import Clock, ClockType
from std_msgs.msg import String
from std_srvs.srv import Trigger


class SafetyROS:
    def __init__(self, node, gate, namespace="/robot_safety", *, callback_group=None, poll=None, on_reset=None):
        self.node = node
        self.gate = gate
        self._poll = gate.poll if poll is None else poll
        self._on_reset = on_reset
        self._last_logged = None
        self._early_stop_at = None
        self.publisher = node.create_publisher(String, namespace + "/status", 1)
        self.stop_service = node.create_service(
            Trigger, namespace + "/stop", self._stop, callback_group=callback_group)
        self.reset_service = node.create_service(
            Trigger, namespace + "/reset", self._reset, callback_group=callback_group)
        self.timer = node.create_timer(0.02, self.tick, callback_group=callback_group,
                                       clock=Clock(clock_type=ClockType.STEADY_TIME))

    def attach_gate(self, gate):
        self.gate = gate
        if self._early_stop_at is not None:
            gate.stop(detected_at=self._early_stop_at)
        self.publish_status()

    def observe_joint_state(self, message):
        # Gripper-only reports do not count as arm feedback.
        required = self.gate.config.joints.keys()
        if not required <= set(message.name):
            return False
        positions = dict(zip(message.name, message.position))
        valid = len(message.name) == len(message.position) == len(positions)
        stamp = message.header.stamp
        accepted = self.gate.observe_feedback(
            {name: positions[name] for name in required} if valid else {},
            stamp=stamp.sec + stamp.nanosec * 1e-9,
            source_now=self.node.get_clock().now().nanoseconds * 1e-9,
        )
        if self.gate.fault is not None:
            self.publish_status()
        return accepted

    def _stop(self, request, response):
        if self.gate is None:
            if self._early_stop_at is None:
                self._early_stop_at = time.monotonic()
            response.success = False
            response.message = "Motion locked; awaiting robot model and feedback to dispatch halt"
            self.publish_status()
            return response
        response.success = self.gate.stop()
        response.message = ("Motion locked; backend stop requested" if response.success
                            else "Motion locked; backend stop dispatch failed")
        self.publish_status()
        return response

    def _reset(self, request, response):
        if self.gate is None:
            response.success = False
            response.message = "RESET refused: waiting for robot description"
            return response
        self._poll()
        response.success = self.gate.reset()
        if response.success and self._on_reset is not None:
            self._on_reset()
        response.message = ("READY; a new activation is required" if response.success else
                            "RESET refused: require STOPPED, healthy hand input, fresh joint feedback and confirmed halt")
        self.publish_status()
        return response

    def publish_status(self):
        if self.gate is None:
            stopped = self._early_stop_at is not None
            self.publisher.publish(String(data=json.dumps({
                "state": "STOPPED" if stopped else "WAITING_FOR_MODEL",
                "fault": {"reason": "OPERATOR_STOP", "detected_at": self._early_stop_at,
                          "detail": ""} if stopped else None,
                "feedback_ready": False, "halt_sent": False,
                "halt_error": "Waiting for robot description" if stopped else None,
            })))
            return
        fault = self.gate.fault
        if fault is not self._last_logged:
            self._last_logged = fault
            if fault is not None:
                self.node.get_logger().error(f"Safety STOPPED [{fault.reason}] {fault.detail}")
        self.publisher.publish(String(data=json.dumps({
            "state": self.gate.state.value,
            "fault": asdict(fault) if fault is not None else None,
            "feedback_ready": self.gate.feedback_ready,
            "halt_sent": self.gate.halt_sent,
            "halt_error": self.gate.halt_error,
        })))

    def tick(self):
        if self.gate is not None:
            self._poll()
        self.publish_status()
