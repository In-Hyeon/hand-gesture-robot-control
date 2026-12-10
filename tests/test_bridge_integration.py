"""Exercise the installed bridge over ROS topics and services with a simulated receiver."""

import math
import time
import unittest

try:
    import rclpy
except ModuleNotFoundError:
    rclpy = None

if rclpy is not None:
    from hand_teleop_msgs.msg import HandState
    from hand_to_robot.bridge_node import BridgeNode
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.time import Time
    from robot_cmd_msgs.msg import RobotCmd
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Header, String
    from std_srvs.srv import Trigger
    from trajectory_msgs.msg import JointTrajectory


NAMES = ['joint1', 'joint2']
URDF = ('<robot name="test">'
        '<joint name="joint1" type="revolute"><limit lower="-1" upper="1" velocity="3"/></joint>'
        '<joint name="joint2" type="continuous"><limit velocity="3"/></joint></robot>')


@unittest.skipUnless(rclpy is not None, 'Build and source the Jazzy hand_to_robot workspace')
class BridgeStartupTest(unittest.TestCase):
    def test_stop_before_robot_description_survives_model_arrival(self):
        rclpy.init(args=[])
        self.addCleanup(rclpy.try_shutdown)
        node = BridgeNode(parameter_overrides=[Parameter('joint_names', value=NAMES)])
        self.addCleanup(node.destroy_node)
        stop = node.create_client(Trigger, '/robot_safety/stop')
        reset = node.create_client(Trigger, '/robot_safety/reset')
        for client in (stop, reset):
            self.assertTrue(client.wait_for_service(timeout_sec=2))
            result = client.call_async(Trigger.Request())
            rclpy.spin_until_future_complete(node, result, timeout_sec=2)
            self.assertFalse(result.result().success)
        node.on_description(String(data=URDF))
        self.assertEqual(node.gate.state.value, 'STOPPED')
        self.assertEqual(node.gate.fault.reason, 'OPERATOR_STOP')
        self.assertFalse(node.gate.activate())


@unittest.skipUnless(rclpy is not None, 'Build and source the Jazzy hand_to_robot workspace')
class BridgeSimClockStartTest(unittest.TestCase):
    def test_feedback_before_first_sim_clock_does_not_latch_a_stop(self):
        # Gazebo: joint_states (sim time ~300s) can arrive before the bridge has received /clock (time 0)
        rclpy.init(args=[])
        self.addCleanup(rclpy.try_shutdown)
        node = BridgeNode(parameter_overrides=[Parameter('joint_names', value=NAMES),
                                               Parameter('robot_description', value=URDF),
                                               Parameter('use_sim_time', value=True)])
        self.addCleanup(node.destroy_node)
        self.assertEqual(node.get_clock().now().nanoseconds, 0)
        sim = Time(nanoseconds=300_000_000_000).to_msg()
        node.on_feedback(JointState(header=Header(stamp=sim), name=NAMES, position=[0.0, 0.0]))
        self.assertIsNone(node.gate.fault)
        self.assertEqual(node.gate.state.value, 'READY')


@unittest.skipUnless(rclpy is not None, 'Build and source the Jazzy hand_to_robot workspace')
class BridgeIntegrationTest(unittest.TestCase):
    PARAMS = []

    def setUp(self):
        rclpy.init(args=[])
        self.addCleanup(rclpy.try_shutdown)
        self.bridge = BridgeNode(parameter_overrides=[
            Parameter('joint_names', value=NAMES),
            Parameter('robot_description', value=URDF),
            Parameter('feedback_timeout_s', value=0.14),
            Parameter('time_from_start_s', value=0.05),
            *self.PARAMS,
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
        self.positions = [0.12, -0.18]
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

    def feed(self, mode=None, *, hold=True, camera=True, commands=True, joints=True, target=0.22, gripper=0.0):
        if mode is None:
            mode = HandState.MODE_IDLE
        stamp = self.stamp()
        if joints:
            self.joint_pub.publish(JointState(header=Header(stamp=stamp), name=NAMES,
                                              position=self.positions))
        if camera:
            self.hand_pub.publish(HandState(header=Header(stamp=stamp), mode=mode,
                                            hand_detected=mode in (HandState.MODE_MOVE, HandState.MODE_HEIGHT),
                                            x=0.45, y=0.40))
        self.spin()
        if commands:
            self.cmd_pub.publish(RobotCmd(header=Header(stamp=stamp), hold=hold, gripper_cmd=gripper,
                                           joint_positions=[] if hold else [target, -0.08]))
        self.spin()

    def activate_and_move(self):
        self.activation_pub.publish(Header(stamp=self.stamp()))
        self.wait_for(lambda: self.bridge.gate.state.value == 'RUNNING')
        self.feed(HandState.MODE_MOVE, hold=False)
        self.wait_for(lambda: bool(self.trajectories))
        self.assertEqual(list(self.trajectories[-1].points[0].positions), [0.22, -0.08])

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

    def assert_gap_holds_then_new_activation_resumes(self, old_activation):
        # An input gap holds the arm and returns to READY: no latched fault, no panel reset,
        # an activation from before the gap cannot resume, a new one (shaka) does.
        self.assertIsNone(self.bridge.gate.fault)
        self.assert_hold()
        self.activation_pub.publish(Header(stamp=old_activation))
        self.feed()
        self.assertEqual(self.bridge.gate.state.value, 'READY')
        self.activate_and_move()

    def test_camera_loss_holds_and_waits_for_new_activation(self):
        self.activate_and_move()
        old_activation = self.stamp()
        self.wait_for(lambda: self.bridge.gate.state.value == 'READY', lambda: self.feed(camera=False))
        self.assert_gap_holds_then_new_activation_resumes(old_activation)

    def test_command_loss_holds_despite_fresh_camera(self):
        self.activate_and_move()
        old_activation = self.stamp()
        self.wait_for(lambda: self.bridge.gate.state.value == 'READY',
                      lambda: self.feed(HandState.MODE_MOVE, commands=False))
        self.wait_for(lambda: len(self.trajectories) == 2)
        self.assert_gap_holds_then_new_activation_resumes(old_activation)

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

    def test_replayed_raw_hold_does_not_feed_command_watchdog(self):
        self.activate_and_move()
        repeated = RobotCmd(header=Header(stamp=self.stamp()), hold=True)

        def replay():
            self.cmd_pub.publish(repeated)
            self.feed(HandState.MODE_HOLD, commands=False)

        self.wait_for(lambda: self.bridge.gate.state.value == 'READY', replay)
        self.assertIsNone(self.bridge.gate.fault)
        self.assert_hold()

    def test_idle_cancels_an_earlier_activation_delivered_late(self):
        old_activation = Header(stamp=self.stamp())
        self.feed()
        self.activation_pub.publish(old_activation)
        self.feed(HandState.MODE_MOVE, hold=False)
        self.assertEqual(self.bridge.gate.state.value, 'READY')
        self.assertFalse(self.trajectories)
        self.activate_and_move()

    def test_early_command_requires_its_own_move_frame(self):
        self.activate_and_move()
        for matching in (False, True):
            stamp = self.stamp()
            self.cmd_pub.publish(RobotCmd(header=Header(stamp=stamp), hold=False,
                                         joint_positions=[0.16, -0.16]))
            self.spin()
            self.assertEqual(len(self.trajectories), 1)
            self.hand_pub.publish(HandState(header=Header(stamp=stamp if matching else self.stamp()),
                                            mode=HandState.MODE_MOVE, hand_detected=True))
            self.spin()
        self.assertEqual(len(self.trajectories), 2)
        self.assertEqual(list(self.trajectories[-1].points[0].positions), [0.16, -0.16])

    def test_excessive_requested_speed_blocks_move_and_reset_until_healthy_command(self):
        self.activate_and_move()
        self.feed(HandState.MODE_MOVE, hold=False, target=0.9)  # In bounds but too far in 50 ms.
        self.assertEqual(self.bridge.gate.fault.reason, 'JOINT_VELOCITY_LIMIT')
        self.assert_hold()
        self.wait_for(self.bridge.halt_confirmed,
                      lambda: self.feed(HandState.MODE_MOVE, hold=False, target=0.9))
        self.assertFalse(self.call(self.reset))
        self.feed(HandState.MODE_HOLD)
        self.assertTrue(self.call(self.reset))
        self.assertEqual(len(self.trajectories), 2)

    def test_continuous_joint_crosses_pi_on_the_checked_short_path(self):
        self.wait_for(lambda: not self.bridge.gate.feedback_ready, lambda: self.feed(joints=False))
        self.positions[1] = math.pi - 0.03
        self.feed()
        self.activation_pub.publish(Header(stamp=self.stamp()))
        self.wait_for(lambda: self.bridge.gate.state.value == 'RUNNING')
        stamp = self.stamp()
        self.hand_pub.publish(HandState(header=Header(stamp=stamp), mode=HandState.MODE_MOVE,
                                        hand_detected=True))
        self.cmd_pub.publish(RobotCmd(header=Header(stamp=stamp), hold=False,
                                     joint_positions=[0.12, -math.pi + 0.03]))
        self.wait_for(lambda: bool(self.trajectories))
        self.assertAlmostEqual(self.trajectories[-1].points[0].positions[1], math.pi + 0.03)

    def test_feedback_gap_requires_new_stationary_window_before_reset(self):
        self.activate_and_move()
        self.assertTrue(self.call(self.stop))
        self.wait_for(self.bridge.halt_confirmed, self.feed)
        self.wait_for(lambda: not self.bridge.gate.feedback_ready, lambda: self.feed(joints=False))
        self.feed()
        self.assertFalse(self.call(self.reset))
        self.wait_for(self.bridge.halt_confirmed, self.feed)
        self.assertTrue(self.call(self.reset))

    def test_reset_tolerates_encoder_tick_jitter_but_not_motion(self):
        # 실물 XL430: I 게인으로 정지 중 1눈금(0.0015 rad, 속도 0.024 rad/s) 떨림이 있어도 정지 해제 가능, 실제로 움직이면 불가
        self.activate_and_move()
        self.assertTrue(self.call(self.stop))
        base = list(self.positions)
        tick = [0]

        def feed_with(step, velocity):
            tick[0] += 1
            self.positions = [base[0] + step(tick[0]), base[1]]
            stamp = self.stamp()
            self.joint_pub.publish(JointState(header=Header(stamp=stamp), name=NAMES, position=self.positions,
                                              velocity=[velocity if tick[0] % 2 else -velocity, 0.0]))
            self.feed(joints=False)

        deadline = time.monotonic() + 0.6
        while time.monotonic() < deadline:     # 계속 움직임 (프레임마다 0.002 rad): 정지 확인 안 됨
            feed_with(lambda k: 0.002 * k, 0.1)
            self.assertFalse(self.bridge.halt_confirmed())
        base = list(self.positions)
        self.wait_for(self.bridge.halt_confirmed, lambda: feed_with(lambda k: 0.0015 * (k % 2), 0.024))
        self.assertTrue(self.call(self.reset))

    def test_valid_raw_hold_cannot_clear_invalid_hand_coordinates(self):
        self.activate_and_move()

        def invalid_hand():
            stamp = self.stamp()
            self.hand_pub.publish(HandState(header=Header(stamp=stamp), mode=HandState.MODE_MOVE,
                                            hand_detected=True, x=math.nan))
            self.feed(camera=False)

        invalid_hand()
        self.assertEqual(self.bridge.gate.fault.reason, 'INVALID_INPUT')
        self.wait_for(self.bridge.halt_confirmed, invalid_hand)
        self.assertFalse(self.call(self.reset))
        self.feed(HandState.MODE_HOLD)
        self.assertTrue(self.call(self.reset))

    def test_clock_rewind_after_stop_requires_hold_and_feedback_in_new_clock(self):
        self.activate_and_move()
        self.assertTrue(self.call(self.stop))
        self.wait_for(self.bridge.halt_confirmed, self.feed)
        clock = self.probe.create_publisher(Clock, '/clock', 1)
        for node in (self.bridge, self.probe):
            node.set_parameters([Parameter('use_sim_time', value=True)])
        self.wait_for(lambda: clock.get_subscription_count() == 2)
        self.wait_for(lambda: not self.bridge.gate.halt_sent)
        self.assertFalse(self.call(self.reset))
        for i in range(5):
            now = 10_000_000_000 + i * 40_000_000
            clock.publish(Clock(clock=Time(nanoseconds=now).to_msg()))
            self.wait_for(lambda: all(n.get_clock().now().nanoseconds == now
                                      for n in (self.probe, self.bridge)))
            self.feed()
        self.assertEqual(self.bridge.gate.fault.reason, 'OPERATOR_STOP')
        self.assertTrue(self.call(self.reset))


@unittest.skipUnless(rclpy is not None, 'Build and source the Jazzy hand_to_robot workspace')
class BridgeGripperTest(unittest.TestCase):
    """OMX-AI: the gripper joint rides at the end of the arm trajectory (use_gripper_joint)."""
    PARAMS = [Parameter('use_gripper_joint', value=True), Parameter('gripper_open', value=1.0),
              Parameter('gripper_close', value=0.0)] if rclpy is not None else []
    setUp, spin, wait_for, stamp, feed = (BridgeIntegrationTest.setUp, BridgeIntegrationTest.spin,
                                          BridgeIntegrationTest.wait_for, BridgeIntegrationTest.stamp,
                                          BridgeIntegrationTest.feed)

    def last(self):
        return list(self.trajectories[-1].joint_names), list(self.trajectories[-1].points[0].positions)

    def start(self):
        self.activation_pub.publish(Header(stamp=self.stamp()))
        self.wait_for(lambda: self.bridge.gate.state.value == 'RUNNING')
        self.feed(HandState.MODE_MOVE, hold=False)
        self.wait_for(lambda: bool(self.trajectories))
        self.assertEqual(self.last(), (NAMES + ['gripper_joint_1'], [0.22, -0.08, 1.0]))

    def test_gripper_change_during_hold_is_sent_once_with_arm_held(self):
        self.start()
        self.feed(HandState.MODE_HOLD, gripper=1.0)
        self.wait_for(lambda: self.last()[1] == [0.12, -0.18, 0.0])  # feedback pose + closed gripper
        sent = len(self.trajectories)
        self.feed(HandState.MODE_HOLD, gripper=1.0)
        self.assertEqual(len(self.trajectories), sent)  # same value is not resent
        self.assertEqual(list(self.bridge.gate.config.joints), NAMES)  # safety gate checks arm joints only

    def test_skipped_gripper_publish_is_retried(self):
        self.start()
        self.feed(HandState.MODE_HOLD)  # recognition HOLD: arm held, gripper still open
        self.wait_for(lambda: self.last()[1] == [0.12, -0.18, 1.0])
        publish_hold = self.bridge.publish_hold
        self.bridge.publish_hold = lambda: False  # e.g. no joint feedback yet: nothing goes out
        self.feed(HandState.MODE_HOLD, gripper=1.0)
        self.assertEqual(self.last()[1], [0.12, -0.18, 1.0])
        self.bridge.publish_hold = publish_hold
        self.feed(HandState.MODE_HOLD, gripper=1.0)
        self.wait_for(lambda: self.last()[1] == [0.12, -0.18, 0.0])
