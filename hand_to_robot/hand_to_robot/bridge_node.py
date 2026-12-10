"""Validate RobotCmd at the boundary that publishes JointTrajectory."""

from collections import deque
import math
import time
from xml.etree.ElementTree import ParseError

import rclpy
from builtin_interfaces.msg import Duration
from hand_teleop_msgs.msg import HandState
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from robot_cmd_msgs.msg import RobotCmd
from sensor_msgs.msg import JointState
from std_msgs.msg import Header, String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from hand_teleop.safety import JointCommand, SafetyConfig, SafetyGate, State
from hand_teleop.safety_ros import SafetyROS


INPUT_TIMEOUT = 0.2
# 정지 확인(정지 해제 조건): 관절이 기준 자세에서 STOP_BAND 안 + 속도 STOP_VELOCITY 미만으로 STOP_SETTLE_NS 동안.
# XL430 엔코더 1눈금 0.0015 rad, 속도 1눈금 0.024 rad/s 라 샘플마다 비교하면 1눈금 떨림(I 게인 유지 동작)도 '움직임'이 된다.
STOP_BAND = 0.005          # [rad] 약 3눈금
STOP_VELOCITY = 0.05       # [rad/s] 약 2눈금
STOP_SETTLE_NS = 100_000_000
FUTURE_SKEW_NS = 50_000_000


def stamp_ns(stamp):
    return stamp.sec * 10**9 + stamp.nanosec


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
        self.use_gripper = bool(self.declare_parameter('use_gripper_joint', False).value)
        self.gripper_name = self.declare_parameter('gripper_joint_name', 'gripper_joint_1').value
        self.gripper_open = float(self.declare_parameter('gripper_open', 0.0).value)
        self.gripper_close = float(self.declare_parameter('gripper_close', 0.0).value)
        self.gripper_target = self.gripper_sent = self.gripper_open  # sent = last value actually published
        if self.use_gripper and self.gripper_open == self.gripper_close:
            self.get_logger().warn('gripper_open == gripper_close: gripper will not move (not configured)')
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
        self.safety = SafetyROS(self, None, poll=self.poll_safety, on_reset=self.after_reset)
        self.hand_stamp = self.command_stamp = 0
        self.hand_deadline = self.command_deadline = 0
        self.activation_stamp = self.get_clock().now().nanoseconds
        self.last_ros_time = self.activation_stamp
        self.move_frames = deque(maxlen=32)
        self.moving = False
        self.pending_move = None
        self.motion_floor = self.last_move_stamp = 0
        self.feedback = None
        self.hold_stamp = self.stationary_since = 0
        self.settle_anchor = None   # (stamp, positions): 정지 확인 창의 기준 자세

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
        self.safety.attach_gate(self.gate)

    def inputs_ready(self):
        now = time.monotonic()
        return now < self.hand_deadline and now < self.command_deadline

    def poll_safety(self):
        ros_now = self.get_clock().now().nanoseconds
        if self.last_ros_time > ros_now + FUTURE_SKEW_NS:
            self.hand_stamp = self.command_stamp = 0
            self.hand_deadline = self.command_deadline = 0
            self.pending_move = self.feedback = None
            self.move_frames.clear()
            self.hold_stamp = self.stationary_since = 0
            self.settle_anchor = None
            self.gate.reset_feedback_clock()
            self.last_ros_time = ros_now
        self.last_ros_time = max(self.last_ros_time, ros_now)
        if self.gate.state is State.RUNNING and not self.inputs_ready():
            reason = 'COMMAND_INPUT_TIMEOUT' if time.monotonic() < self.hand_deadline else 'HAND_INPUT_TIMEOUT'
            self.input_gap(reason, ros_now)
        self.gate.poll()

    def input_gap(self, reason, ros_now):
        """Hand/command input gap: hold the arm and wait for a new activation (shaka) instead of a
        latched STOP that needs a panel reset. Operator stops, limits and feedback faults still latch."""
        self.pending_move = None
        self.move_frames.clear()
        self.pause(ros_now)  # holds the arm; if the hold cannot be sent this latches STOPPED
        if self.gate.state is State.RUNNING:
            self.activation_stamp = max(self.activation_stamp, ros_now)  # older activation events cannot resume
            self.gate.deactivate()
            self.get_logger().warn(f'{reason}: arm held, waiting for a new activation')
            self.safety.publish_status()

    def fresh_stamp(self, stamp, now_ns):
        return stamp > 0 and -FUTURE_SKEW_NS <= now_ns - stamp < int(INPUT_TIMEOUT * 1e9)

    def deadline(self, stamp, now_ns):
        return time.monotonic() + INPUT_TIMEOUT - max(0, now_ns - stamp) * 1e-9

    def on_hand(self, message):
        if self.gate is None:
            return
        self.poll_safety()
        now = self.get_clock().now().nanoseconds
        stamp = stamp_ns(message.header.stamp)
        if stamp <= self.hand_stamp or not self.fresh_stamp(stamp, now):
            return
        self.hand_stamp = stamp
        active = message.mode in (HandState.MODE_MOVE, HandState.MODE_HEIGHT)
        if (active and not message.hand_detected
                or not active and message.mode not in (HandState.MODE_IDLE, HandState.MODE_HOLD)):
            self.move_frames.clear()
            self.hand_deadline = 0
            self.gate.stop('INVALID_HAND_STATE')
            return
        if active and not all(map(math.isfinite, (message.x, message.y))):
            self.move_frames.clear()
            self.hand_deadline = 0
            self.gate.stop('INVALID_INPUT', 'Nonfinite hand coordinates')
            return
        self.hand_deadline = self.deadline(stamp, now)
        if active:
            self.move_frames.append(stamp)
        else:
            self.move_frames.clear()
            self.pause(stamp)
            if message.mode == HandState.MODE_IDLE and stamp > self.activation_stamp:
                self.activation_stamp = stamp
                self.gate.deactivate()
        if self.pending_move is not None and self.pending_move[0] <= stamp:
            cmd_stamp, points = self.pending_move
            self.pending_move = None
            self.try_move(cmd_stamp, points)

    def on_activation(self, message):
        if self.gate is None:
            return
        self.poll_safety()
        stamp = stamp_ns(message.stamp)
        if (stamp <= self.activation_stamp
                or not self.fresh_stamp(stamp, self.get_clock().now().nanoseconds)):
            return
        if self.gate.state is State.READY:
            self.gate.activate()
        if self.gate.state is State.RUNNING:
            self.pause(stamp)
            if self.gate.state is State.RUNNING:
                self.activation_stamp = stamp
        self.safety.publish_status()

    def after_reset(self):
        self.activation_stamp = self.get_clock().now().nanoseconds
        self.motion_floor = self.last_move_stamp = 0
        self.pending_move = None
        self.move_frames.clear()

    def on_cmd(self, message):
        if self.gate is None:
            return
        self.poll_safety()
        now = self.get_clock().now().nanoseconds
        stamp = stamp_ns(message.header.stamp)
        if message.hold:
            # Even a stale HOLD can stop an in-flight trajectory.
            self.pending_move = None
            self.pause(max(self.hand_stamp, stamp) if self.fresh_stamp(stamp, now) else self.hand_stamp)
        if stamp <= self.command_stamp or not self.fresh_stamp(stamp, now):
            return
        self.command_stamp = stamp
        self.pending_move = None
        self.update_gripper(message.gripper_cmd)
        if message.hold:
            self.command_deadline = self.deadline(stamp, now)
            if self.gripper_target != self.gripper_sent and self.gate.state is State.RUNNING:
                # OMX-AI: the gripper joint is part of the arm trajectory, so a pinch that happens
                # while recognition is in HOLD must still be sent (arm held in place + new gripper value).
                # Compared with the last published value, so a skipped publish (no feedback yet) retries.
                try:
                    self.publish_hold()
                except Exception as exc:
                    self.gate.stop('HOLD_DISPATCH_FAILED', str(exc))
            return
        target = message.target_xyz
        if not all(map(math.isfinite, (target.x, target.y, target.z))):
            self.command_deadline = 0
            self.gate.stop('INVALID_INPUT', 'Nonfinite robot target')
            return
        if len(message.joint_positions) != len(self.names):
            self.command_deadline = 0
            self.gate.stop('INVALID_COMMAND', 'Unexpected joint position count')
            return
        positions = dict(zip(self.names, message.joint_positions))
        points = self.gate.checked_points([JointCommand(positions=positions)])
        if points is None:
            self.command_deadline = 0
            return
        if stamp > self.hand_stamp:
            # Different DDS topics may deliver the derived command before its hand frame.
            self.pending_move = stamp, points
        else:
            self.try_move(stamp, points)

    def update_gripper(self, cmd):
        """gripper_cmd(0..1) -> gripper joint target (nonfinite values are ignored)."""
        cmd = float(cmd)
        if self.use_gripper and math.isfinite(cmd):
            self.gripper_target = self.gripper_open + (self.gripper_close - self.gripper_open) * min(max(cmd, 0.0), 1.0)

    def try_move(self, stamp, points):
        if stamp not in self.move_frames or not self.gate.feedback_ready or self.feedback is None:
            return
        for name, current in zip(self.names, self.feedback[1]):
            limit = self.gate.config.joints[name]
            target = points[0].positions[name]
            delta = target - current
            if limit.lower is None and abs(target) <= math.pi:
                # Send the same short path we check at the ±π display boundary.
                delta = math.remainder(delta, math.tau)
                points[0].positions[name] = current + delta
            if abs(delta) > limit.max_velocity * (self.duration_ns * 1e-9):
                self.command_deadline = 0
                self.gate.stop('JOINT_VELOCITY_LIMIT', name)
                return
        self.command_deadline = self.deadline(stamp, self.get_clock().now().nanoseconds)
        if stamp <= max(self.activation_stamp, self.motion_floor, self.last_move_stamp):
            return
        if self.gate.submit(points, self.publish_move):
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
        if self.get_clock().now().nanoseconds == 0:
            # use_sim_time and no /clock yet: our time is 0, so every sample would look stale and latch a STOP
            # at startup (Gazebo). Real time is never 0.
            return
        self.poll_safety()
        previous = self.feedback if self.gate.feedback_ready else None
        if not self.safety.observe_joint_state(message):
            return
        stamp = stamp_ns(message.header.stamp)
        by_name = dict(zip(message.name, message.position))
        positions = [by_name[name] for name in self.names]
        self.feedback = stamp, positions
        if previous is None or (stamp - previous[0]) * 1e-9 > self.gate.config.feedback_timeout:
            self.stationary_since = 0
            self.settle_anchor = None
        else:
            slow = not message.velocity or all(
                abs(dict(zip(message.name, message.velocity)).get(name, math.inf)) < STOP_VELOCITY
                for name in self.names)
            anchor = self.settle_anchor
            in_band = anchor is not None and stamp > anchor[0] and all(
                abs(math.remainder(angle - ref, math.tau)
                    if self.gate.config.joints[name].lower is None else angle - ref) < STOP_BAND
                for name, angle, ref in zip(self.names, positions, anchor[1]))
            if not (slow and in_band) or anchor[0] <= self.hold_stamp:
                # 움직였거나 정지 명령 전 기준이면 지금 자세에서 창을 새로 연다
                self.settle_anchor = (stamp, positions) if slow else None
            anchor = self.settle_anchor
            self.stationary_since = anchor[0] if anchor and anchor[0] > self.hold_stamp else 0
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
        names = list(self.names)
        positions = list(positions)
        velocities = list(velocities)
        if self.use_gripper:
            # The safety gate only knows the arm joints; the gripper joint is appended at publish time.
            names.append(self.gripper_name)
            positions.append(self.gripper_target)
            self.gripper_sent = self.gripper_target
            if velocities:
                velocities.append(0.0)
        message = JointTrajectory()
        message.header.stamp = stamp.to_msg()
        message.joint_names = names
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
