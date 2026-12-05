"""가짜 인식 노드: 실제 인식 노드 없이 /hand/state 를 흉내 낸다 (HandState v0.1.2 규칙).
실제 인식 노드와 함께 쓰지 말 것 (둘 다 /hand/state 로 발행하면 섞인다)."""
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from hand_teleop_msgs.msg import HandState

from .core.scenario import demo_hand


class FakeHandNode(Node):
    def __init__(self):
        super().__init__('fake_hand_node')
        self.declare_parameter('rate_hz', 30.0)
        qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                         history=HistoryPolicy.KEEP_LAST, depth=1)
        self.pub = self.create_publisher(HandState, '/hand/state', qos)
        self.t0 = self.get_clock().now().nanoseconds * 1e-9
        self.create_timer(1.0 / self.get_parameter('rate_hz').value, self.tick)
        self.get_logger().info('fake_hand_node started (24s loop: 활성화, MOVE/HEIGHT, 그리퍼, 짧은 끊김, 정지, 인식부 고장)')

    def tick(self):
        t = self.get_clock().now().nanoseconds * 1e-9 - self.t0
        s = demo_hand(t)
        if s is None:                    # 인식부 고장 시뮬레이션: 메시지를 내지 않는다
            return
        detected, x, y, mode, grip = s
        m = HandState()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'camera'
        m.hand_detected = bool(detected)
        m.handedness = HandState.HANDEDNESS_RIGHT if detected else HandState.HANDEDNESS_UNKNOWN
        m.confidence = 0.9 if detected else 0.0
        m.x = float(x)
        m.y = float(y)
        m.mode = int(mode)
        m.gripper = int(grip)
        self.pub.publish(m)


def main():
    rclpy.init()
    node = FakeHandNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
