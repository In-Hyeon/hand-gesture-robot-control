"""Validate RobotCmd at the boundary that publishes JointTrajectory."""

import math
import time
from xml.etree.ElementTree import ParseError

import rclpy
from builtin_interfaces.msg import Duration
from hand_teleop_msgs.msg import HandState
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from robot_cmd_msgs.msg import RobotCmd
from sensor_msgs.msg import JointState
from std_msgs.msg import Header, String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from hand_teleop.safety import JointCommand, SafetyConfig, SafetyGate, State
from hand_teleop.safety_ros import SafetyROS


INPUT_TIMEOUT = 0.2
STOP_VELOCITY = 0.01
STOP_SETTLE_NS = 50_000_000
FUTURE_SKEW_NS = 50_000_000


class BridgeNode(Node):
    def __init__(self, **kwargs):
        super().__init__('bridge_node', **kwargs)
        self.names = self.declare_parameter(
            'joint_names', ['joint1', 'joint2', 'joint3', 'joint4', 'joint5']).value
        duration = self.declare_parameter('time_from_start_s', 0.15).value
        if not math.isfinite(duration) or duration < 1e-9:
            raise ValueError('time_from_start_s must be positive and finite')
        self.duration_ns = round(duration * 1e9)
        self.duration = Duration(sec=self.duration_ns // 10**9, nanosec=self.duration_ns % 10**9)
        self.safety_config = {
            'arm_joint_names': self.names,
            'feedback_timeout_s': self.declare_parameter('feedback_timeout_s', 0.5).value,
            'jump_tolerance_rad': self.declare_parameter('jump_tolerance_rad', 0.03).value,
        }
        description = self.declare_parameter('robot_description', '').value
        description_topic = self.declare_parameter('robot_description_topic', '/robot_description').value
        input_topic = self.declare_parameter('input_topic', '/robot/cmd_raw').value
        arm_topic = self.declare_parameter('arm_topic', '/arm_controller/joint_trajectory').value
        feedback_topic = self.declare_parameter('joint_state_topic', '/joint_states').value

        self.gate = None
        self.safety = None
        self.hand_stamp = self.hand_deadline = self.command_deadline = 0
        self.activation_stamp = self.get_clock().now().nanoseconds
        self.operator_armed = self.hand_moving = self.moving = False
        self.motion_floor = self.last_move_stamp = 0
        self.feedback = None
        self.hold_stamp = self.stationary_since = 0

        self.pub = self.create_publisher(JointTrajectory, arm_topic, 1)
        self.create_subscription(RobotCmd, input_topic, self.on_cmd, 1)
        self.create_subscription(HandState, '/hand/state', self.on_hand, 1)
        self.create_subscription(Header, '/hand/activated', self.on_activation, 1)
        self.create_subscription(JointState, feedback_topic, self.on_feedback, qos_profile_sensor_data)
        if description:
            self.configure_safety(description)
        else:
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(String, description_topic, self.on_description, qos)
            self.get_logger().info(f'Waiting for robot description on {description_topic}')

    def on_description(self, message):
        if self.gate is None:
            try:
                self.configure_safety(message.data)
            except (ValueError, ParseError) as exc:
                self.get_logger().error(f'Invalid robot description: {exc}')

    def configure_safety(self, description):
        config = SafetyConfig.from_urdf(description, self.safety_config)
        self.gate = SafetyGate(config, self.publish_hold, self.halt_confirmed,
                               hand_input_ready=self.inputs_ready)
        self.safety = SafetyROS(self, self.gate, poll=self.poll_safety, on_reset=self.after_reset)
        self.safety.publish_status()

    def inputs_ready(self):
        now = time.monotonic()
        return now < self.hand_deadline and now < self.command_deadline

    def poll_safety(self):
        now = time.monotonic()
        if self.gate.state is State.RUNNING and now < self.hand_deadline and now >= self.command_deadline:
            self.gate.stop('COMMAND_INPUT_TIMEOUT')
        self.gate.poll()

    def fresh_stamp(self, stamp, now_ns):
        return stamp > 0 and -FUTURE_SKEW_NS <= now_ns - stamp < int(INPUT_TIMEOUT * 1e9)

    def on_hand(self, message):
        if self.gate is None:
            return
        self.poll_safety()
        now = self.get_clock().now().nanoseconds
        stamp = Time.from_msg(message.header.stamp).nanoseconds
        if self.hand_stamp > now + FUTURE_SKEW_NS:
            self.hand_stamp = self.hand_deadline = 0
            self.gate.stop('HAND_CLOCK_RESET')
        if stamp <= self.hand_stamp or not self.fresh_stamp(stamp, now):
            return
        self.hand_stamp = stamp
        self.hand_deadline = time.monotonic() + INPUT_TIMEOUT - max(0, now - stamp) * 1e-9
        active = message.mode in (HandState.MODE_MOVE, HandState.MODE_HEIGHT)
        if (active and not message.hand_detected
                or not active and message.mode not in (HandState.MODE_IDLE, HandState.MODE_HOLD)):
            self.hand_moving = False
            self.gate.stop('INVALID_HAND_STATE')
            return
        self.hand_moving = active
        if active:
            self.gate.check_input((message.x, message.y))
        else:
            self.pause(stamp)
            if message.mode == HandState.MODE_IDLE and stamp > self.activation_stamp:
                self.operator_armed = False
                self.gate.deactivate()

    def on_activation(self, message):
        if self.gate is None:
            return
        self.poll_safety()
        stamp = Time.from_msg(message.stamp).nanoseconds
        if (stamp <= self.activation_stamp
                or not self.fresh_stamp(stamp, self.get_clock().now().nanoseconds)):
            return
        if self.gate.state is State.READY:
            self.gate.activate()
        if self.gate.state is State.RUNNING:
            self.pause(stamp)
            if self.gate.state is State.RUNNING:
                self.activation_stamp = stamp
                self.operator_armed = True
        self.safety.publish_status()

    def after_reset(self):
        self.activation_stamp = self.get_clock().now().nanoseconds
        self.motion_floor = self.last_move_stamp = 0
        self.operator_armed = False

    def on_cmd(self, message):
        if self.gate is None:
            return
        self.poll_safety()
        self.command_deadline = time.monotonic() + INPUT_TIMEOUT
        stamp = Time.from_msg(message.header.stamp).nanoseconds
        if message.hold:
            self.pause(self.hand_stamp)
            return
        if (not self.hand_moving or stamp > self.hand_stamp
                or not self.fresh_stamp(stamp, self.get_clock().now().nanoseconds)):
            return
        target = message.target_xyz
        if not self.gate.check_input((target.x, target.y, target.z)) or not self.operator_armed:
            return
        if stamp <= max(self.activation_stamp, self.motion_floor, self.last_move_stamp):
            return
        if len(message.joint_positions) != len(self.names):
            self.gate.stop('INVALID_COMMAND', 'Unexpected joint position count')
            return
        positions = dict(zip(self.names, message.joint_positions))
        if self.gate.submit([JointCommand(positions=positions)], self.publish_move):
            self.last_move_stamp = stamp

    def pause(self, stamp):
        self.motion_floor = max(self.motion_floor, stamp)
        if not self.moving or self.gate.state is not State.RUNNING:
            return
        try:
            if self.publish_hold():
                return
        except Exception as exc:
            self.gate.stop('HOLD_DISPATCH_FAILED', str(exc))
        else:
            self.gate.stop('HOLD_DISPATCH_FAILED')

    def on_feedback(self, message):
        if self.gate is None:
            return
        self.poll_safety()
        if not self.safety.observe_joint_state(message):
            return
        stamp = Time.from_msg(message.header.stamp).nanoseconds
        by_name = dict(zip(message.name, message.position))
        positions = [by_name[name] for name in self.names]
        previous = self.feedback
        self.feedback = stamp, positions
        if previous is not None:
            elapsed = (stamp - previous[0]) * 1e-9
            settled = elapsed > 0 and all(
                abs(math.remainder(angle - last, math.tau)
                    if self.gate.config.joints[name].lower is None else angle - last)
                < STOP_VELOCITY * elapsed
                for name, angle, last in zip(self.names, positions, previous[1]))
            if message.velocity:
                velocity = dict(zip(message.name, message.velocity))
                settled = settled and all(abs(velocity.get(name, math.inf)) < STOP_VELOCITY
                                          for name in self.names)
            if settled and previous[0] > self.hold_stamp:
                self.stationary_since = self.stationary_since or previous[0]
            else:
                self.stationary_since = 0
        if self.gate.state is State.STOPPED and not self.gate.halt_sent:
            self.gate.stop(self.gate.fault.reason)
            self.safety.publish_status()

    def halt_confirmed(self):
        return (self.gate.feedback_ready and self.hold_stamp > 0 and self.stationary_since > self.hold_stamp
                and self.feedback[0] >= max(self.hold_stamp + self.duration_ns,
                                           self.stationary_since + STOP_SETTLE_NS))

    def publish_hold(self):
        if not self.gate.feedback_ready or self.feedback is None or not self.pub.get_subscription_count():
            return False
        self.hold_stamp = self.publish_trajectory(self.feedback[1], [0.0] * len(self.names))
        self.stationary_since = 0
        self.moving = False
        return True

    def publish_move(self, points):
        if not self.pub.get_subscription_count():
            raise RuntimeError('Arm trajectory controller is not subscribed')
        self.publish_trajectory([points[0].positions[name] for name in self.names], [])
        self.moving = True

    def publish_trajectory(self, positions, velocities):
        stamp = self.get_clock().now()
        message = JointTrajectory()
        message.header.stamp = stamp.to_msg()
        message.joint_names = self.names
        message.points = [JointTrajectoryPoint(positions=positions, velocities=velocities,
                                                time_from_start=self.duration)]
        self.pub.publish(message)
        return stamp.nanoseconds


def main():
    rclpy.init()
    node = BridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
