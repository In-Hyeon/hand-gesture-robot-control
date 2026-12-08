"""Fail-safe command gate. Call from one serialized controller callback group."""

from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from enum import Enum
import json
import math
from pathlib import Path
import time
from types import MappingProxyType
import xml.etree.ElementTree as ET


class State(str, Enum):
    READY = "READY"
    RUNNING = "RUNNING"
    STOPPED = "STOPPED"


@dataclass(frozen=True)
class StopEvent:
    reason: str
    detail: str
    detected_at: float


@dataclass(frozen=True)
class JointLimit:
    lower: float | None
    upper: float | None
    max_velocity: float


@dataclass(frozen=True)
class JointCommand:
    """One point in a position or velocity command, indexed by URDF joint name."""

    positions: Mapping[str, float] | None = None
    velocities: Mapping[str, float] | None = None


def _finite(value):
    try:
        return not isinstance(value, bool) and math.isfinite(value)
    except (TypeError, OverflowError):
        return False


@dataclass(frozen=True)
class SafetyConfig:
    joints: Mapping[str, JointLimit]
    feedback_timeout: float
    jump_tolerance_rad: float

    @classmethod
    def from_urdf(cls, robot_description: str, settings: Mapping):
        names = settings["arm_joint_names"]
        if (not isinstance(names, list) or not names
                or any(not isinstance(name, str) or not name for name in names)
                or len(set(names)) != len(names)):
            raise ValueError("arm_joint_names must be a list of distinct joint names")
        timeout = settings["feedback_timeout_s"]
        tolerance = settings["jump_tolerance_rad"]
        overrides = settings.get("max_joint_velocity_rad_s", {})
        if not _finite(timeout) or timeout <= 0 or not _finite(tolerance) or tolerance < 0:
            raise ValueError("feedback timeout must be positive and jump tolerance nonnegative")
        if not isinstance(overrides, Mapping) or set(overrides) - set(names):
            raise ValueError("velocity overrides must refer to configured arm joints")

        model = ET.fromstring(robot_description)
        joint_limits = {}
        for name in names:
            matches = [joint for joint in model.findall("joint") if joint.get("name") == name]
            if len(matches) != 1 or matches[0].get("type") not in ("revolute", "continuous"):
                raise ValueError(f"{name}: expected one revolute or continuous URDF joint")
            joint = matches[0]
            bound = joint.find("limit")
            if bound is None:
                raise ValueError(f"{name}: missing URDF limit")
            velocity = float(bound.get("velocity", "nan"))
            configured = overrides.get(name, velocity)
            if not _finite(velocity) or not _finite(configured) or not 0 < configured <= velocity:
                raise ValueError(f"{name}: velocity cap must be positive and within the URDF limit")
            lower = upper = None
            if joint.get("type") == "revolute":
                lower = float(bound.get("lower", "nan"))
                upper = float(bound.get("upper", "nan"))
                if not _finite(lower) or not _finite(upper) or lower >= upper:
                    raise ValueError(f"{name}: invalid URDF position interval")
            joint_limits[name] = JointLimit(lower, upper, configured)
        return cls(MappingProxyType(joint_limits), timeout, tolerance)

    @classmethod
    def from_file(cls, robot_description: str, path):
        return cls.from_urdf(robot_description, json.loads(Path(path).read_text(encoding="utf-8")))


class SafetyGate:
    """Validate feedback and the exact joint command before calling the backend.

    request_halt dispatches the backend's stop/cancel and raises or returns
    False on dispatch failure. halt_confirmed is true only once that backend
    is ready for another motion session. hand_input_ready queries the existing
    controller's hand watchdog; it must check sample age even while stopped.
    """

    def __init__(self, config, request_halt, halt_confirmed, *,
                 hand_input_ready=None, clock=time.monotonic):
        self.config = config
        self._request_halt = request_halt
        self._halt_confirmed = halt_confirmed
        self._hand_input_ready = hand_input_ready
        self._clock = clock
        self.state = State.READY
        self.fault = None
        self.halt_sent = False
        self.halt_error = None
        self._feedback = None
        self._stamp = None
        self._feedback_deadline = None
        self._input_valid = True
        self._needs_hand_recovery = False

    @property
    def feedback_ready(self):
        return self._feedback_deadline is not None and self._clock() <= self._feedback_deadline

    def stop(self, reason="OPERATOR_STOP", detail="", *, detected_at=None):
        if reason == "HAND_INPUT_TIMEOUT":
            self._needs_hand_recovery = True
        if self.state is not State.STOPPED:
            self.state = State.STOPPED
            self.fault = StopEvent(reason, detail, self._clock() if detected_at is None else detected_at)
        if not self.halt_sent:
            try:
                if self._request_halt() is False:
                    raise RuntimeError("Backend refused the stop request")
            except Exception as exc:
                self.halt_error = str(exc) or type(exc).__name__
            else:
                self.halt_sent = True
                self.halt_error = None
        return self.halt_sent

    def activate(self):
        if self.state is not State.READY or not self._hand_link_ok() or not self.feedback_ready:
            return False
        self.state = State.RUNNING
        return True

    def deactivate(self):
        """Return to ready after a normal IDLE without releasing a stop."""
        if self.state is State.RUNNING:
            self.state = State.READY

    def reset(self):
        if (self.state is not State.STOPPED or not self.feedback_ready
                or not self.halt_sent or not self._input_valid):
            return False
        try:
            if not self._halt_confirmed():
                return False
        except Exception as exc:
            self.halt_error = str(exc) or type(exc).__name__
            return False
        if not self._hand_link_ok() or not self.feedback_ready:
            return False
        self.state = State.READY
        self.fault = None
        self.halt_sent = False
        self.halt_error = None
        self._needs_hand_recovery = False
        return True

    def _hand_link_ok(self):
        if self._hand_input_ready is None:
            return not self._needs_hand_recovery
        try:
            return bool(self._hand_input_ready())
        except Exception:
            return False

    def poll(self):
        if self.state is not State.RUNNING:
            return
        if not self._hand_link_ok():
            self.stop("HAND_INPUT_TIMEOUT")
        elif not self.feedback_ready:
            self.stop("JOINT_FEEDBACK_TIMEOUT")

    def _reject_feedback(self, reason, detail=""):
        self._feedback = self._stamp = self._feedback_deadline = None
        self.stop(reason, detail)
        return False

    def reset_feedback_clock(self):
        """Discard feedback and halt evidence from the old ROS time line."""
        self.halt_sent = False
        self._reject_feedback("ROS_CLOCK_RESET")

    def observe_feedback(self, positions: Mapping[str, float], *, stamp, source_now):
        """Use a source-clock timestamp and a local monotonic expiry deadline."""
        received_at = self._clock()
        self.poll()  # A delayed arrival cannot clear a gap that already occurred.
        timeout = self.config.feedback_timeout
        if not _finite(stamp) or not _finite(source_now) or stamp <= 0:
            return self._reject_feedback("INVALID_JOINT_FEEDBACK", "Invalid feedback timestamp")
        age = source_now - stamp
        if not -0.05 <= age <= timeout:
            return self._reject_feedback("STALE_JOINT_FEEDBACK")
        if self._stamp is not None and self._stamp > source_now + 0.05:
            return self._reject_feedback("JOINT_CLOCK_RESET")
        try:
            feedback = dict(positions)
        except (TypeError, ValueError):
            return self._reject_feedback("INVALID_JOINT_FEEDBACK", "Malformed joint positions")
        if set(feedback) != set(self.config.joints):
            return self._reject_feedback("INVALID_JOINT_FEEDBACK", "Unexpected joint names")

        advances = self._stamp is None or stamp > self._stamp
        compare = advances and self._stamp is not None and self.feedback_ready
        for name, limit in self.config.joints.items():
            angle = feedback[name]
            if not _finite(angle):
                return self._reject_feedback("INVALID_JOINT_FEEDBACK", name)
            if limit.lower is not None and not limit.lower <= angle <= limit.upper:
                return self._reject_feedback("JOINT_LIMIT_EXCEEDED", name)
            if compare:
                delta = angle - self._feedback[name]
                if not _finite(delta):
                    return self._reject_feedback("JOINT_JUMP", name)
                if limit.lower is None:  # A continuous joint can wrap through ±π.
                    delta = math.remainder(delta, math.tau)
                permitted = limit.max_velocity * (stamp - self._stamp) + self.config.jump_tolerance_rad
                if abs(delta) > permitted:
                    return self._reject_feedback("JOINT_JUMP", name)

        if not advances:
            return False  # Duplicate or reordered feedback does not refresh the deadline.
        deadline = received_at + timeout - max(0.0, age)
        if self._clock() > deadline:
            return self._reject_feedback("STALE_JOINT_FEEDBACK", "Feedback expired during validation")
        self._feedback = feedback
        self._stamp = stamp
        self._feedback_deadline = deadline
        return True

    def check_input(self, coordinates: Sequence[float] | None):
        """Check incoming coordinates, even while stopped, to recognize recovery."""
        self.poll()
        try:
            self._input_valid = len(coordinates) > 0 and all(_finite(value) for value in coordinates)
        except TypeError:
            self._input_valid = False
        if not self._input_valid:
            self.stop("INVALID_INPUT", "Nonfinite or missing input coordinates")
        return self._input_valid and self.state is State.RUNNING

    def checked_points(self, points: Sequence[JointCommand]):
        """Return a validated snapshot, including when checking recovery during STOP."""
        try:
            checked = tuple(JointCommand(
                None if point.positions is None else dict(point.positions),
                None if point.velocities is None else dict(point.velocities),
            ) for point in points)
        except (AttributeError, TypeError, ValueError):
            self.stop("INVALID_COMMAND", "Malformed joint command")
            return None
        if not checked or any(point.positions is None and point.velocities is None for point in checked):
            self.stop("INVALID_COMMAND", "Missing joint command")
            return None
        for point in checked:
            for values, is_velocity in ((point.positions, False), (point.velocities, True)):
                if values is None:
                    continue
                if set(values) != set(self.config.joints):
                    self.stop("INVALID_COMMAND", "Unexpected command joint names")
                    return None
                for name, value in values.items():
                    limit = self.config.joints[name]
                    if not _finite(value):
                        self.stop("INVALID_COMMAND", name)
                        return None
                    if is_velocity and abs(value) > limit.max_velocity:
                        self.stop("JOINT_VELOCITY_LIMIT", name)
                        return None
                    if not is_velocity and limit.lower is not None and not limit.lower <= value <= limit.upper:
                        self.stop("COMMAND_JOINT_LIMIT", name)
                        return None
        return checked

    def submit(self, points: Sequence[JointCommand], send):
        """Validate a complete command, then send only the checked snapshot."""
        self.poll()
        if self.state is not State.RUNNING:
            return False
        checked = self.checked_points(points)
        if checked is None:
            return False
        self.poll()  # Validation can consume the remainder of a feedback deadline.
        if self.state is not State.RUNNING:
            return False
        try:
            send(checked)
        except Exception as exc:
            self.stop("COMMAND_DISPATCH_FAILED", str(exc))
            return False
        return True
