"""Exercise the installed bridge over ROS topics and services with a simulated receiver."""

import math
import time
import unittest

try:
    import rclpy
    from hand_teleop_msgs.msg import HandState
    from hand_to_robot.bridge_node import BridgeNode
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from robot_cmd_msgs.msg import RobotCmd
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Header
    from std_srvs.srv import Trigger
    from trajectory_msgs.msg import JointTrajectory
except ModuleNotFoundError:
    rclpy = None


NAMES = ['joint1', 'joint2']
URDF = '<robot name="test">' + ''.join(
    f'<joint name="{name}" type="revolute"><limit lower="-1" upper="1" velocity="3"/></joint>'
    for name in NAMES) + '</robot>'


@unittest.skipUnless(rclpy is not None, 'Build and source the Jazzy hand_to_robot workspace')
class BridgeIntegrationTest(unittest.TestCase):
    def setUp(self):
        rclpy.init(args=[])
        self.addCleanup(rclpy.try_shutdown)
        self.bridge = BridgeNode(parameter_overrides=[
            Parameter('joint_names', value=NAMES),
            Parameter('robot_description', value=URDF),
            Parameter('feedback_timeout_s', value=0.14),
            Parameter('time_from_start_s', value=0.05),
        ])
        self.addCleanup(self.bridge.destroy_node)
        self.probe = Node('bridge_integration_test')
        self.addCleanup(self.probe.destroy_node)
        self.executor = SingleThreadedExecutor()
        self.addCleanup(self.executor.shutdown)
        self.executor.add_node(self.bridge)
        self.executor.add_node(self.probe)
        self.hand_pub = self.probe.create_publisher(HandState, '/hand/state', 1)
        self.activation_pub = self.probe.create_publisher(Header, '/hand/activated', 1)
        self.cmd_pub = self.probe.create_publisher(RobotCmd, '/robot/cmd_raw', 1)
        self.joint_pub = self.probe.create_publisher(JointState, '/joint_states', 1)
        self.stop = self.probe.create_client(Trigger, '/robot_safety/stop')
        self.reset = self.probe.create_client(Trigger, '/robot_safety/reset')
        self.trajectories = []
        self.probe.create_subscription(JointTrajectory, '/arm_controller/joint_trajectory',
                                       self.trajectories.append, 10)
        self.wait_for(lambda: all(pub.get_subscription_count() for pub in
                                  (self.hand_pub, self.activation_pub, self.cmd_pub, self.joint_pub))
                      and self.bridge.pub.get_subscription_count() and self.stop.service_is_ready()
                      and self.reset.service_is_ready())
        self.feed()

    def spin(self, seconds=0.018):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            self.executor.spin_once(timeout_sec=0.004)

    def wait_for(self, predicate, pump=None):
        deadline = time.monotonic() + 3.0
        while not predicate():
            self.assertLess(time.monotonic(), deadline, self.bridge.gate.fault)
            if pump is None:
                self.spin()
            else:
                pump()

    def stamp(self):
        return self.probe.get_clock().now().to_msg()

    def feed(self, mode=None, *, hold=True, camera=True, commands=True, joints=True, target=0.3):
        if mode is None:
            mode = HandState.MODE_IDLE
        stamp = self.stamp()
        if joints:
            self.joint_pub.publish(JointState(header=Header(stamp=stamp), name=NAMES,
                                              position=[0.12, -0.18]))
        if camera:
            self.hand_pub.publish(HandState(header=Header(stamp=stamp), mode=mode,
                                            hand_detected=mode in (HandState.MODE_MOVE, HandState.MODE_HEIGHT),
                                            x=0.45, y=0.40))
        self.spin()
        if commands:
            self.cmd_pub.publish(RobotCmd(header=Header(stamp=stamp), hold=hold,
                                           joint_positions=[] if hold else [target, 0.1]))
        self.spin()

    def activate_and_move(self):
        self.activation_pub.publish(Header(stamp=self.stamp()))
        self.wait_for(lambda: self.bridge.gate.state.value == 'RUNNING')
        self.feed(HandState.MODE_MOVE, hold=False)
        self.wait_for(lambda: bool(self.trajectories))
        self.assertEqual(list(self.trajectories[-1].points[0].positions), [0.3, 0.1])

    def call(self, service):
        future = service.call_async(Trigger.Request())
        self.wait_for(future.done)
        return future.result().success

    def assert_hold(self):
        point = self.trajectories[-1].points[0]
        self.assertEqual(list(point.positions), [0.12, -0.18])
        self.assertEqual(list(point.velocities), [0.0, 0.0])

    def test_hold_replaces_previous_trajectory_once_and_idle_requires_new_activation(self):
        self.feed(HandState.MODE_MOVE, hold=False)
        self.assertFalse(self.trajectories)
        self.feed()
        self.activate_and_move()
        self.feed(HandState.MODE_MOVE, hold=True)
        self.assert_hold()
        for _ in range(3):
            self.feed(HandState.MODE_HOLD)
        self.assertEqual(len(self.trajectories), 2)
        self.assertEqual(self.bridge.gate.state.value, 'RUNNING')
        self.feed(HandState.MODE_MOVE, hold=False)
        self.assertEqual(len(self.trajectories), 3)
        self.feed()
        self.assert_hold()
        self.assertEqual(self.bridge.gate.state.value, 'READY')
        self.feed(HandState.MODE_MOVE, hold=False)
        self.assertEqual(len(self.trajectories), 4)

    def test_camera_loss_stops_even_when_raw_hold_messages_continue(self):
        self.activate_and_move()
        self.wait_for(lambda: self.bridge.gate.fault is not None, lambda: self.feed(camera=False))
        self.assertEqual(self.bridge.gate.fault.reason, 'HAND_INPUT_TIMEOUT')
        self.wait_for(lambda: len(self.trajectories) == 3)
        # The incoming HOLD replaces movement first; the watchdog then sends
        # its own hold when it latches STOPPED.
        self.assert_hold()

    def test_command_loss_stops_despite_fresh_camera(self):
        self.activate_and_move()
        self.wait_for(lambda: self.bridge.gate.fault is not None,
                      lambda: self.feed(HandState.MODE_MOVE, commands=False))
        self.assertEqual(self.bridge.gate.fault.reason, 'COMMAND_INPUT_TIMEOUT')
        self.wait_for(lambda: len(self.trajectories) == 2)
        self.assert_hold()

    def test_stop_reset_and_new_activation_reject_queued_events(self):
        self.activate_and_move()
        old_activation = self.stamp()
        self.assertTrue(self.call(self.stop))
        self.wait_for(lambda: len(self.trajectories) == 2)
        self.assert_hold()
        self.assertFalse(self.call(self.reset))
        self.wait_for(self.bridge.halt_confirmed, self.feed)
        self.assertTrue(self.call(self.reset))
        self.activation_pub.publish(Header(stamp=old_activation))
        self.feed(HandState.MODE_MOVE, hold=False)
        self.assertEqual(len(self.trajectories), 2)
        self.assertEqual(self.bridge.gate.state.value, 'READY')
        self.feed()
        self.activate_and_move()

    def test_lost_feedback_blocks_motion_and_retries_hold_after_feedback_recovers(self):
        self.activate_and_move()
        self.wait_for(lambda: self.bridge.gate.fault is not None,
                      lambda: self.feed(HandState.MODE_MOVE, hold=False, joints=False))
        self.assertEqual(self.bridge.gate.fault.reason, 'JOINT_FEEDBACK_TIMEOUT')
        self.assertFalse(self.bridge.gate.halt_sent)
        self.assertFalse(self.call(self.reset))
        self.wait_for(lambda: self.bridge.gate.halt_sent, self.feed)
        self.assert_hold()
        self.assertEqual(self.bridge.gate.state.value, 'STOPPED')

    def test_invalid_joint_target_stops_instead_of_publishing_it(self):
        self.activate_and_move()
        self.feed(HandState.MODE_MOVE, hold=False, target=math.nan)
        self.wait_for(lambda: len(self.trajectories) == 2)
        self.assertEqual(self.bridge.gate.fault.reason, 'INVALID_COMMAND')
        self.assert_hold()
