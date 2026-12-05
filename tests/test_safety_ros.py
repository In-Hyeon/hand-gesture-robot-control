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
    from rclpy.qos import QoSProfile
    from rclpy.time import Time
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String
    from std_srvs.srv import Trigger

    from tools.mock_safety_controller import MockSafetyController, NAMES


@unittest.skipUnless(rclpy is not None, "ROS 2 must be sourced")
class SafetyROSTest(unittest.TestCase):
    def setUp(self):
        rclpy.init(args=["--ros-args", "-p", "generate_feedback:=false", "-p", "use_sim_time:=true"])
        self.addCleanup(rclpy.try_shutdown)
        self.hand_ready = True
        self.controller = MockSafetyController(hand_input_ready=lambda: self.hand_ready)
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
        self.clock = self.probe.create_publisher(Clock, "/clock", QoSProfile(depth=1))
        self.activate = self.probe.create_client(Trigger, "/safety_mock/activate")
        self.stop = self.probe.create_client(Trigger, "/robot_safety/stop")
        self.reset = self.probe.create_client(Trigger, "/robot_safety/reset")
        self.wait(lambda: self.joints.get_subscription_count() and self.motion.get_subscription_count()
                  and self.clock.get_subscription_count() >= 2
                  and self.controller.output.get_subscription_count()
                  and all(client.service_is_ready() for client in (self.activate, self.stop, self.reset)))
        self.set_clock(10_000_000_000)

    def wait(self, predicate, timeout=2.0):
        deadline = time.monotonic() + timeout
        while not predicate():
            self.assertLess(time.monotonic(), deadline, "ROS transition timed out")
            self.executor.spin_once(timeout_sec=0.02)

    def call(self, client):
        future = client.call_async(Trigger.Request())
        self.wait(future.done)
        return future.result().success

    def set_clock(self, nanoseconds):
        self.ros_now = nanoseconds
        self.clock.publish(Clock(clock=Time(nanoseconds=nanoseconds).to_msg()))
        self.wait(lambda: all(node.get_clock().now().nanoseconds == nanoseconds
                              for node in (self.probe, self.controller)))

    def feed(self, angle=0.0):
        self.set_clock(self.ros_now + 20_000_000)
        message = JointState()
        message.header.stamp = self.probe.get_clock().now().to_msg()
        message.name = list(NAMES)
        message.position = [angle, 0.0]
        self.joints.publish(message)
        self.executor.spin_once(timeout_sec=0.02)

    def command(self, stamp=None, velocity=0.1):
        if stamp is None:
            self.set_clock(self.ros_now + 1_000_000)
        message = JointState()
        message.header.stamp = stamp or self.probe.get_clock().now().to_msg()
        message.name = list(NAMES)
        message.velocity = [velocity] * len(NAMES)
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
            self.command(before_activation, velocity=0.2)  # Delayed pre-activation command.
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

    def test_clock_rewind_latches_until_recovery_and_blocks_old_epoch_commands(self):
        self.feed()
        self.wait(lambda: self.controller.gate.feedback_ready)
        self.assertTrue(self.call(self.activate))
        self.command()
        self.wait(lambda: len(self.output) == 1)
        old_stamp = self.probe.get_clock().now().to_msg()
        self.set_clock(5_000_000_000)
        self.feed()
        self.wait(lambda: self.status and self.status[-1]["fault"] is not None)
        self.assertEqual(self.status[-1]["fault"]["reason"], "JOINT_CLOCK_RESET")
        self.wait(lambda: len(self.output) == 2)
        self.assertEqual(self.output[-1]["event"], "HALT")
        self.assertFalse(self.call(self.reset))
        self.feed()
        self.wait(lambda: self.controller.gate.feedback_ready)
        self.assertTrue(self.call(self.reset))
        self.assertEqual(self.controller.gate.state.value, "READY")
        self.assertTrue(self.call(self.activate))
        self.command(old_stamp, velocity=0.2)
        self.command()
        self.wait(lambda: len(self.output) > 2)
        self.call(self.reset)  # A RESET in RUNNING is refused; pump queued callbacks.
        self.assertEqual([event["event"] for event in self.output], ["MOVE", "HALT", "MOVE"])
        self.assertEqual(self.output[-1]["velocities"], dict.fromkeys(NAMES, 0.1))

    def test_reset_service_requires_hand_watchdog_recovery(self):
        self.feed()
        self.wait(lambda: self.controller.gate.feedback_ready)
        self.assertTrue(self.call(self.activate))
        self.command()
        self.wait(lambda: len(self.output) == 1)
        self.hand_ready = False
        self.wait(lambda: self.status and self.status[-1]["fault"] is not None)
        self.assertEqual(self.status[-1]["fault"]["reason"], "HAND_INPUT_TIMEOUT")
        self.wait(lambda: len(self.output) == 2)
        self.assertEqual(self.output[-1]["event"], "HALT")
        self.feed()  # Arm feedback remains valid while the hand link is down.
        self.assertFalse(self.call(self.reset))
        self.assertFalse(self.call(self.activate))
        self.hand_ready = True
        self.assertTrue(self.call(self.reset))
        self.assertEqual(self.controller.gate.state.value, "READY")
        self.command(velocity=0.2)  # Queued while still READY.
        self.assertTrue(self.call(self.activate))
        self.command()
        self.wait(lambda: len(self.output) > 2)
        self.assertEqual([event["event"] for event in self.output], ["MOVE", "HALT", "MOVE"])
        self.assertEqual(self.output[-1]["velocities"], dict.fromkeys(NAMES, 0.1))


if __name__ == "__main__":
    unittest.main()
