"""Exercise the Gazebo demo with synthetic hand data. Start on a fresh model."""

import json
import time

import rclpy
from hand_teleop_msgs.msg import HandState
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger

rclpy.init(args=["--ros-args", "-p", "use_sim_time:=true"])
node = Node("gazebo_safety_probe")
current = [HandState.MODE_IDLE, 0.4, False]
data = dict(status=None, joints=None, event=None)
publisher = node.create_publisher(HandState, "/hand/state", 1)
node.create_subscription(JointState, "/safety_mock/joint_states",
                         lambda m: data.update(joints=m), qos_profile_sensor_data)
node.create_subscription(String, "/robot_safety/status", lambda m: data.update(status=json.loads(m.data)), 1)
node.create_subscription(String, "/safety_mock/output", lambda m: data.update(event=json.loads(m.data)), 10)
activate = node.create_client(Trigger, "/safety_mock/activate")
stop = node.create_client(Trigger, "/robot_safety/stop")
reset = node.create_client(Trigger, "/robot_safety/reset")


def tick(send_hand=True):
    if send_hand:
        mode, x, detected = current
        msg = HandState()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.mode, msg.x, msg.y, msg.hand_detected = mode, x, 0.4, detected
        publisher.publish(msg)
    deadline = time.monotonic() + 0.027
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.003)


def wait(predicate, timeout=12, send_hand=True):
    deadline = time.monotonic() + timeout
    while not predicate():
        assert time.monotonic() < deadline, (
            data, node.get_clock().now().nanoseconds, publisher.get_subscription_count(),
        )
        tick(send_hand)


def call(client):
    result = client.call_async(Trigger.Request())
    wait(result.done, timeout=5)
    if not result.result().success:
        print("Service refused:", result.result().message, data["status"], flush=True)
    return result.result().success


def position(name="joint1"):
    joints = data["joints"]
    return dict(zip(joints.name, joints.position))[name]


def hold_for(seconds, send_hand=True):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        tick(send_hand)


try:
    wait(lambda: data["status"] and data["status"]["feedback_ready"] and data["joints"] is not None
         and node.get_clock().now().nanoseconds > 0 and all(c.service_is_ready() for c in (activate, stop, reset)))
    print("Feedback ready", data["joints"].name, list(data["joints"].velocity), flush=True)
    hold_for(0.15)
    assert call(activate)
    baseline = position()
    current[:] = [HandState.MODE_MOVE, 0.4, True]
    hold_for(0.15)
    current[1] = 0.8
    wait(lambda: position() - baseline > 0.03, 5)
    print(f"Gazebo joint1 actually moved {position() - baseline:.4f} rad", flush=True)
    current[:] = [HandState.MODE_HOLD, 0.8, False]
    wait(lambda: data["event"] and data["event"]["event"] == "HOLD", 3)
    hold_for(0.15)
    held = position()
    hold_for(0.25)
    assert abs(position() - held) < 0.003, data
    current[:] = [HandState.MODE_MOVE, 0.6, True]
    hold_for(0.1)
    current[1] = 0.9
    wait(lambda: position() - held > 0.02, 5)
    assert call(stop)
    wait(lambda: data["status"]["state"] == "STOPPED")
    hold_for(0.15)
    stopped = position()
    current[1] = 0.1
    hold_for(0.35)
    assert abs(position() - stopped) < 0.003, (stopped, position(), data["status"])
    print(f"STOP latched while MOVE persisted; joint drift {abs(position() - stopped):.6f} rad", flush=True)
    assert call(reset)
    wait(lambda: data["status"]["state"] == "READY")
    hold_for(0.22)
    assert abs(position() - stopped) < 0.003
    assert call(activate)
    hold_for(0.15)  # Let the first post-activation frame set the neutral point.
    current[1] = 0.5
    wait(lambda: position() - stopped > 0.02, 5)
    wait(lambda: data["status"]["state"] == "STOPPED", 3, send_hand=False)
    assert data["status"]["fault"]["reason"] == "HAND_INPUT_TIMEOUT", data["status"]
    hold_for(0.12, send_hand=False)
    quiet = position()
    hold_for(0.25, send_hand=False)
    assert abs(position() - quiet) < 0.003
    print("Gazebo verified: HOLD, manual STOP, explicit RESET/reactivation, and camera-stream timeout", flush=True)
finally:
    node.destroy_node()
    rclpy.shutdown()
