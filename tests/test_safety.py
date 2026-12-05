from collections.abc import Mapping
import math
from pathlib import Path
import unittest

from hand_teleop.safety import JointCommand, SafetyConfig, SafetyGate, State


ROOT = Path(__file__).resolve().parents[1]
URDF = (ROOT / "tests/fixtures/mock_arm.urdf").read_text(encoding="utf-8")
CONFIG = SafetyConfig.from_file(URDF, ROOT / "config/safety_mock.json")


class SafetyTest(unittest.TestCase):
    def setUp(self):
        self.now = 10.0
        self.stops = []
        self.commands = []
        self.confirmed = True
        self.gate = SafetyGate(CONFIG, lambda: self.stops.append(self.now),
                               lambda: self.confirmed, clock=lambda: self.now)

    def feed(self, joint1=0.0, joint2=0.0, *, stamp=None):
        return self.gate.observe_feedback({"joint1": joint1, "joint2": joint2},
                                          stamp=self.now if stamp is None else stamp,
                                          source_now=self.now)

    def start(self):
        self.assertFalse(self.gate.activate())
        self.assertTrue(self.feed())
        self.assertTrue(self.gate.activate())

    def send(self, joint1=0.1, joint2=0.1):
        return self.gate.submit([JointCommand(velocities={"joint1": joint1, "joint2": joint2})],
                                self.commands.append)

    def test_normal_input_and_dispatch(self):
        self.start()
        self.assertTrue(self.gate.check_input((0.1, 0.2)))
        self.now += 0.1
        self.assertTrue(self.feed(joint1=0.04))
        self.assertTrue(self.send())
        self.assertEqual(self.gate.state, State.RUNNING)
        self.assertEqual(len(self.commands), 1)
        self.assertEqual(self.stops, [])

    def test_invalid_coordinates_lock_output_until_recovered(self):
        self.start()
        self.assertFalse(self.gate.check_input((math.nan, math.inf)))
        self.assertEqual(self.gate.fault.reason, "INVALID_INPUT")
        self.assertFalse(self.send())
        self.assertFalse(self.gate.reset())
        self.assertFalse(self.gate.check_input((0.3, 0.4)))  # Valid sample, still STOPPED.
        self.assertTrue(self.gate.reset())
        self.assertFalse(self.send())
        self.assertTrue(self.gate.activate())
        self.assertTrue(self.send())

    def test_measured_joint_limit_and_recovery(self):
        self.start()
        self.now += 0.1
        self.assertFalse(self.feed(joint1=1.001))
        self.assertEqual((self.gate.fault.reason, self.gate.fault.detail),
                         ("JOINT_LIMIT_EXCEEDED", "joint1"))
        self.assertFalse(self.gate.reset())
        self.now += 0.1
        self.assertTrue(self.feed(joint1=0.5))
        self.assertTrue(self.gate.reset())
        self.assertEqual(self.gate.state, State.READY)

    def test_joint_jump_uses_sample_time_and_continuous_angle_wrap(self):
        self.assertTrue(self.feed(joint2=math.pi - 0.02))
        self.assertTrue(self.gate.activate())
        self.now += 0.1
        self.assertTrue(self.feed(joint1=0.025, joint2=-math.pi + 0.02))
        self.now += 0.1
        self.assertFalse(self.feed(joint1=0.5, joint2=-math.pi + 0.02))
        self.assertEqual(self.gate.fault.reason, "JOINT_JUMP")

    def test_feedback_timeout_and_duplicate_samples(self):
        self.start()
        self.now += 0.4
        self.assertFalse(self.feed(stamp=10.0))
        self.assertTrue(self.send())
        self.now += 0.11
        self.assertFalse(self.send())
        self.assertEqual(self.gate.fault.reason, "JOINT_FEEDBACK_TIMEOUT")
        self.assertTrue(self.feed())
        self.assertFalse(self.send())

    def test_invalid_feedback_and_recovered_link_does_not_restart(self):
        self.start()
        self.now += 0.01
        self.assertFalse(self.feed(joint2=math.inf, stamp=10.0))
        self.assertEqual(self.gate.fault.reason, "INVALID_JOINT_FEEDBACK")
        self.now += 0.01
        self.assertTrue(self.feed())
        self.assertFalse(self.gate.activate())
        self.assertFalse(self.send())

    def test_manual_stop_is_synchronous_and_idempotent(self):
        self.start()
        self.assertTrue(self.send())
        self.now += 0.01
        self.assertTrue(self.gate.stop())
        self.assertEqual(self.stops, [self.now])  # No new input or timer tick required.
        self.assertFalse(self.send())
        self.assertFalse(self.gate.activate())
        self.assertTrue(self.gate.stop("INPUT_TIMEOUT"))
        self.assertEqual(self.gate.fault.reason, "OPERATOR_STOP")
        self.assertEqual(len(self.stops), 1)
        self.assertEqual(len(self.commands), 1)
        self.confirmed = False
        self.assertFalse(self.gate.reset())
        self.confirmed = True
        self.assertTrue(self.gate.reset())
        self.assertFalse(self.send())
        self.assertTrue(self.gate.activate())
        self.assertTrue(self.send())

    def test_final_command_checks_entire_trajectory(self):
        self.start()
        points = [JointCommand(positions={"joint1": 0.1, "joint2": 0.0}),
                  JointCommand(positions={"joint1": 1.01, "joint2": 0.1})]
        self.assertFalse(self.gate.submit(points, self.commands.append))
        self.assertEqual(self.gate.fault.reason, "COMMAND_JOINT_LIMIT")
        self.assertFalse(self.commands)
        self.assertTrue(self.gate.reset())
        self.assertTrue(self.gate.activate())
        self.assertFalse(self.send(joint2=math.inf))
        self.assertEqual(self.gate.fault.reason, "INVALID_COMMAND")

    def test_config_cannot_raise_urdf_velocity_limit(self):
        with self.assertRaises(ValueError):
            SafetyConfig.from_urdf(URDF, {"arm_joint_names": ["joint1"],
                                         "feedback_timeout_s": 0.5, "jump_tolerance_rad": 0.02,
                                         "max_joint_velocity_rad_s": {"joint1": 1.01}})
        self.start()
        self.assertFalse(self.send(joint1=0.501))
        self.assertEqual(self.gate.fault.reason, "JOINT_VELOCITY_LIMIT")

    def test_missing_ik_result_does_not_escape_stop_gate(self):
        self.start()
        self.assertFalse(self.gate.submit([None], self.commands.append))
        self.assertEqual(self.gate.fault.reason, "INVALID_COMMAND")
        self.assertEqual(self.stops, [self.now])

    def test_feedback_expiring_during_command_validation_prevents_dispatch(self):
        self.start()
        self.now += CONFIG.feedback_timeout - 0.01
        test = self

        class SlowPoints(tuple):
            def __iter__(self):
                test.now += 0.02
                return super().__iter__()

        points = SlowPoints([JointCommand(velocities={"joint1": 0.1, "joint2": 0.1})])
        self.assertFalse(self.gate.submit(points, self.commands.append))
        self.assertEqual(self.gate.fault.reason, "JOINT_FEEDBACK_TIMEOUT")
        self.assertFalse(self.commands)

    def test_feedback_validation_does_not_extend_an_expired_sample(self):
        test = self

        positions = {"joint1": 0.0, "joint2": 0.0}

        class SlowPositions(Mapping):
            def __iter__(self):
                return iter(positions)

            def __len__(self):
                return len(positions)

            def __getitem__(self, name):
                test.now += CONFIG.feedback_timeout
                return positions[name]

        stamp = self.now
        self.assertFalse(self.gate.observe_feedback(
            SlowPositions(), stamp=stamp, source_now=stamp))
        self.assertEqual(self.gate.fault.reason, "STALE_JOINT_FEEDBACK")
        self.assertFalse(self.gate.feedback_ready)

    def test_halt_dispatch_failure_stays_latched_and_can_be_retried(self):
        def halt():
            self.stops.append(self.now)
            return len(self.stops) > 1

        self.gate = SafetyGate(CONFIG, halt, lambda: True, clock=lambda: self.now)
        self.start()
        self.assertFalse(self.gate.stop())
        self.assertEqual(self.gate.halt_error, "Backend refused the stop request")
        self.assertFalse(self.gate.reset())
        self.assertFalse(self.send())
        self.assertTrue(self.gate.stop())
        self.assertTrue(self.gate.reset())

    def test_hand_timeout_notification_does_not_reimplement_team_timer(self):
        hand_ready = True
        self.gate = SafetyGate(CONFIG, lambda: self.stops.append(self.now), lambda: True,
                               hand_input_ready=lambda: hand_ready, clock=lambda: self.now)
        self.start()
        hand_ready = False
        self.gate.stop("HAND_INPUT_TIMEOUT")  # Called by the existing controller's watchdog.
        self.assertFalse(self.send())
        self.assertEqual(self.gate.fault.reason, "HAND_INPUT_TIMEOUT")
        self.assertFalse(self.gate.check_input((0.1, 0.2)))
        self.assertFalse(self.gate.reset())
        hand_ready = True
        self.assertTrue(self.gate.reset())
        self.assertFalse(self.send())
        hand_ready = False
        self.assertFalse(self.gate.activate())
        hand_ready = True
        self.assertTrue(self.gate.activate())
        hand_ready = False
        self.assertFalse(self.send())
        self.assertEqual(self.gate.fault.reason, "HAND_INPUT_TIMEOUT")

    def test_hand_timeout_without_a_recovery_checker_fails_closed(self):
        self.start()
        self.gate.stop("HAND_INPUT_TIMEOUT")
        self.assertFalse(self.gate.reset())


if __name__ == "__main__":
    unittest.main()
