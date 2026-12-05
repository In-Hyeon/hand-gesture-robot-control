"""Run with ROS 2 sourced. Use an isolated ROS domain since test topics are fixed."""

import json
import math
import statistics
import time
import unittest

try:
    import rclpy
except ModuleNotFoundError:
    rclpy = None

if rclpy is not None:
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String
    from std_srvs.srv import Trigger

    from tools.mock_safety_controller import MockSafetyController, NAMES


@unittest.skipUnless(rclpy is not None, "ROS 2 must be sourced")
class SafetyROSTest(unittest.TestCase):
    def setUp(self):
        rclpy.init(args=["--ros-args", "-p", "generate_feedback:=false"])
        self.addCleanup(rclpy.try_shutdown)
        self.controller = MockSafetyController()
        self.addCleanup(self.controller.destroy_node)
        self.probe = Node("safety_test_probe")
        self.addCleanup(self.probe.destroy_node)
        self.executor = SingleThreadedExecutor()
        self.addCleanup(self.executor.shutdown)
        self.executor.add_node(self.controller)
        self.executor.add_node(self.probe)
        self.output = []
        self.status = []
        self.probe.create_subscription(String, "/safety_mock/output",
                                       lambda msg: self.output.append(json.loads(msg.data)), 10)
        self.probe.create_subscription(String, "/robot_safety/status",
                                       lambda msg: self.status.append(json.loads(msg.data)), 10)
        self.joints = self.probe.create_publisher(JointState, "/safety_mock/joint_states", 10)
        self.motion = self.probe.create_publisher(JointState, "/safety_mock/command", 10)
        self.activate = self.probe.create_client(Trigger, "/safety_mock/activate")
        self.stop = self.probe.create_client(Trigger, "/robot_safety/stop")
        self.reset = self.probe.create_client(Trigger, "/robot_safety/reset")
        self.wait(lambda: self.joints.get_subscription_count() and self.motion.get_subscription_count()
                  and self.controller.output.get_subscription_count()
                  and all(client.service_is_ready() for client in (self.activate, self.stop, self.reset)))

    def wait(self, predicate, timeout=2.0):
        deadline = time.monotonic() + timeout
        while not predicate():
            self.assertLess(time.monotonic(), deadline, "ROS transition timed out")
            self.executor.spin_once(timeout_sec=0.02)

    def call(self, client):
        future = client.call_async(Trigger.Request())
        self.wait(future.done)
        return future.result().success

    def feed(self, angle=0.0):
        message = JointState()
        message.header.stamp = self.probe.get_clock().now().to_msg()
        message.name = list(NAMES)
        message.position = [angle, 0.0]
        self.joints.publish(message)
        self.executor.spin_once(timeout_sec=0.02)

    def command(self, stamp=None):
        message = JointState()
        message.header.stamp = stamp or self.probe.get_clock().now().to_msg()
        message.name = list(NAMES)
        message.velocity = [0.1, 0.1]
        self.motion.publish(message)

    def test_stop_latency_and_new_activation_required(self):
        latencies = []
        self.feed()
        self.wait(lambda: self.controller.gate.feedback_ready)
        self.assertTrue(self.call(self.activate))
        for _ in range(20):
            self.feed()
            next_message = len(self.output)
            self.command()
            self.wait(lambda: len(self.output) > next_message)
            self.assertEqual(self.output[-1]["event"], "MOVE")
            requested = time.monotonic_ns()
            self.assertTrue(self.call(self.stop))
            self.wait(lambda: self.output[-1]["event"] == "HALT")
            self.assertTrue(all(value == 0.0 for value in self.output[-1]["velocities"].values()))
            latencies.append((self.output[-1]["monotonic_ns"] - requested) / 1e6)
            self.assertFalse(self.call(self.activate))
            stopped_count = len(self.output)
            self.command()
            self.assertTrue(self.call(self.reset))
            before_activation = self.probe.get_clock().now().to_msg()
            self.command(before_activation)  # READY still rejects a movement command.
            self.wait(lambda: self.status and self.status[-1]["state"] == "READY")
            self.assertEqual(len(self.output), stopped_count)
            self.assertTrue(self.call(self.activate))
            self.command(before_activation)  # A delayed pre-activation command must not move.
            self.call(self.reset)  # Service round-trip to spin the controller.
            self.assertEqual(len(self.output), stopped_count)
        self.assertTrue(all(ms >= 0.0 for ms in latencies))
        p95 = sorted(latencies)[math.ceil(0.95 * len(latencies)) - 1]
        print(f"\nMock STOP ({len(latencies)} calls), median={statistics.median(latencies):.3f} ms, "
              f"p95={p95:.3f} ms, max={max(latencies):.3f} ms")

    def test_joint_limit_and_feedback_timeout_reach_backend(self):
        self.feed()
        self.wait(lambda: self.controller.gate.feedback_ready)
        self.assertTrue(self.call(self.activate))
        self.feed(angle=1.1)
        self.wait(lambda: self.status and self.status[-1]["fault"] is not None)
        self.assertEqual(self.status[-1]["fault"]["reason"], "JOINT_LIMIT_EXCEEDED")
        self.wait(lambda: len(self.output) == 1)
        self.assertEqual(self.output[-1]["event"], "HALT")
        self.assertFalse(self.call(self.reset))
        self.feed()
        self.wait(lambda: self.controller.gate.feedback_ready)
        self.assertTrue(self.call(self.reset))
        self.assertTrue(self.call(self.activate))
        self.wait(lambda: len(self.output) == 2)
        self.wait(lambda: self.status[-1]["fault"] is not None)
        self.assertEqual(self.status[-1]["fault"]["reason"], "JOINT_FEEDBACK_TIMEOUT")


if __name__ == "__main__":
    unittest.main()
