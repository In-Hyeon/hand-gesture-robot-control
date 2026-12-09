import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

try:
    import numpy as np
    from hand_teleop import ros_node
    from hand_teleop.clutch import ResumeGuard
    from hand_teleop_msgs.msg import HandState
except ModuleNotFoundError:
    ros_node = None


@unittest.skipUnless(ros_node is not None, 'Requires the Jazzy vision environment')
class PreviewKeysTest(unittest.TestCase):
    def setUp(self):
        self.hand = SimpleNamespace(x=0.3, y=0.4, handedness=1)
        client = Mock()
        client.service_is_ready.return_value = True
        client.call_async.return_value.done.return_value = False
        self.node = SimpleNamespace(
            guard=ResumeGuard(), hand_last=self.hand, activate=Mock(return_value=True),
            publish_activation=Mock(), get_logger=Mock(), other_until=None, two_since=None,
            preview_stop_client=client, preview_stop_future=None, gesture=None,
            tracker=SimpleNamespace(others=[], hands=[]), n=20, last_overlap=-1,
            spd_last=None, spd_warn_t=-1.0, speed_warn=180.0, edge_band=0.10, ctrl_half=None,
            filter=SimpleNamespace(name="stateaware"),
            gestures=SimpleNamespace(cfg=SimpleNamespace(gripper_hand="control")))
        self.node.on_preview_key = lambda key: ros_node.HandStateNode.on_preview_key(self.node, key)

    def test_a_uses_the_safety_activation_event(self):
        self.node.on_preview_key(ord('a'))
        self.node.activate.assert_called_once_with(self.hand)
        self.node.publish_activation.assert_called_once_with()
        self.node.preview_stop_client.call_async.assert_not_called()

    def test_space_and_x_disarm_and_request_stop(self):
        for key in (' ', 'x'):
            with self.subTest(key=key):
                self.node.preview_stop_future = None
                self.node.preview_stop_client.call_async.reset_mock()
                self.assertTrue(self.node.guard.arm(self.hand))
                self.node.on_preview_key(ord(key))
                self.node.on_preview_key(ord(key))
                self.node.on_preview_key(ord('a'))
                self.node.on_preview_key(ord('o'))
                self.assertIsNone(self.node.other_until)
                self.assertFalse(self.node.guard.armed)
                self.node.activate.assert_not_called()
                self.node.publish_activation.assert_not_called()
                self.node.preview_stop_client.call_async.assert_called_once()

    def test_stop_cancels_pending_two_hand_preview_activation(self):
        frame = np.zeros((480, 640, 3), dtype=np.uint8)
        message = HandState(mode=HandState.MODE_IDLE)

        def preview(at, key=-1):
            with patch.object(ros_node.time, 'perf_counter', return_value=at), \
                 patch.object(ros_node.preview_ui, 'show'), \
                 patch.object(ros_node.cv2, 'waitKey', return_value=key):
                ros_node.HandStateNode.show(self.node, frame.copy(), self.hand, message)

        for prepare, stop in (('o', ' '), ('p', 'x')):
            with self.subTest(prepare=prepare, stop=stop):
                self.node.preview_stop_future = None
                self.node.tracker.others = []
                preview(10.0, ord(prepare))
                self.assertIsNotNone(self.node.other_until)
                preview(10.1, ord(stop))
                self.assertIsNone(self.node.other_until)
                self.assertIsNone(self.node.two_since)
                self.node.tracker.others = [SimpleNamespace(x=0.7, y=0.4, handedness=2)]
                preview(10.2)
                preview(10.8)
                self.node.activate.assert_not_called()
                self.assertFalse(self.node.guard.armed)

    def test_failed_camera_read_still_processes_space(self):
        self.node.cap, self.node.get_clock = Mock(), Mock()
        self.node.cap.read.return_value = (False, None)
        self.node.preview, self.node.read_fail = True, 0
        self.assertTrue(self.node.guard.arm(self.hand))
        with patch.object(ros_node.cv2, 'waitKey', return_value=ord(' ')):
            self.assertFalse(ros_node.HandStateNode.step(self.node))
        self.assertIsNone(self.node.hand_last)
        self.assertFalse(self.node.guard.armed)
        self.node.preview_stop_client.call_async.assert_called_once()


@unittest.skipUnless(ros_node is not None, 'Requires the Jazzy vision environment')
class ActivationStampTest(unittest.TestCase):
    def stamp_ns(self, clock_ns, frame_ns):
        from rclpy.time import Time
        pub = Mock()
        node = SimpleNamespace(activation_pub=pub, frame_stamp=None if frame_ns is None else Time(nanoseconds=frame_ns),
                               get_clock=lambda: SimpleNamespace(now=lambda: Time(nanoseconds=clock_ns)))
        ros_node.HandStateNode.publish_activation(node)
        s = pub.publish.call_args.args[0].stamp
        return s.sec * 10**9 + s.nanosec

    def test_activation_is_stamped_after_its_frame_even_when_sim_clock_did_not_advance(self):
        # use_sim_time: the clock is refreshed once per loop, so frame and activation read the same time
        self.assertEqual(self.stamp_ns(5_000_000_000, 5_000_000_000), 5_000_000_001)

    def test_wall_clock_activation_keeps_its_own_time(self):
        self.assertEqual(self.stamp_ns(5_000_000_100, 5_000_000_000), 5_000_000_100)
        self.assertEqual(self.stamp_ns(7, None), 7)


@unittest.skipUnless(ros_node is not None, 'Requires the Jazzy vision environment')
class RobotStatusTest(unittest.TestCase):
    def setUp(self):
        self.node = SimpleNamespace(guard=ResumeGuard(), robot_state=None, get_logger=Mock())
        self.hand = SimpleNamespace(x=0.3, y=0.4, handedness=1)

    def status(self, state):
        from std_msgs.msg import String
        ros_node.HandStateNode.on_robot_status(self.node, String(data='{"state": "%s"}' % state))

    def test_bridge_leaving_running_disarms_so_one_shaka_resumes(self):
        self.status("READY")
        self.assertTrue(self.node.guard.arm(self.hand))
        self.status("READY")  # activation still on its way to the bridge: stays armed
        self.assertTrue(self.node.guard.armed)
        self.status("RUNNING")
        self.status("RUNNING")
        self.assertTrue(self.node.guard.armed)
        self.status("READY")  # input gap or stop on the bridge side
        self.assertFalse(self.node.guard.armed)

    def test_bad_status_is_ignored(self):
        from std_msgs.msg import String
        self.assertTrue(self.node.guard.arm(self.hand))
        ros_node.HandStateNode.on_robot_status(self.node, String(data="not json"))
        self.assertTrue(self.node.guard.armed)
