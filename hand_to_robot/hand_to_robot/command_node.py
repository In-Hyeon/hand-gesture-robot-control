"""명령 생성 노드: /hand/state(hand_teleop_msgs/HandState) + /joint_states -> /robot/cmd_raw(robot_cmd_msgs/RobotCmd)"""
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from hand_teleop_msgs.msg import HandState
from robot_cmd_msgs.msg import RobotCmd

from .core import generator as G
from .core.generator import CommandGenerator, GenParams, HandInput
from .core.kinematics import ArmModel, fk

# 인식부 메시지의 상수와 이 노드의 상수가 어긋나면 바로 알 수 있게 시작할 때 검사한다.
assert (HandState.MODE_IDLE, HandState.MODE_MOVE, HandState.MODE_HEIGHT, HandState.MODE_HOLD,
        HandState.GRIPPER_OPEN, HandState.GRIPPER_CLOSE) == \
       (G.MODE_IDLE, G.MODE_MOVE, G.MODE_HEIGHT, G.MODE_HOLD, G.GRIPPER_OPEN, G.GRIPPER_CLOSE), \
       'hand_teleop_msgs/HandState 상수가 core/generator.py 와 다릅니다'


class CommandNode(Node):
    def __init__(self):
        super().__init__('command_node')
        d = self.declare_parameter
        d('rate_hz', 30.0)
        d('frame_id', 'link0')                           # omx_f URDF 의 베이스 링크 (world 와 일치)
        d('joint_names', ['joint1', 'joint2', 'joint3', 'joint4', 'joint5'])  # omx_f URDF/컨트롤러 설정 확인됨
        d('rotation', [0., 1., 0., -1., 0., 0., 0., 0., 1.])
        d('mirror_x', True)
        d('gain_xy', 0.5)
        d('gain_z', 0.4)
        gp = GenParams()
        d('ws_min', list(gp.ws_min))
        d('ws_max', list(gp.ws_max))
        d('max_speed', 0.15)
        d('max_joint_speed', 1.0)
        d('max_joint_lead', 0.5)
        d('timeout_s', 0.2)
        d('home_xyz', list(gp.home_xyz))
        d('gripper_lock_s', 0.6)
        d('edge_band', gp.edge_band)                     # 가장자리 이동 띠 폭 [영상 너비 비율]
        d('edge_speed', gp.edge_speed)                   # [m/s], 0 이면 가장자리 이동 끔
        d('frame_h', gp.frame_h)                         # 영상 높이/너비
        d('require_joint_state', True)
        a = ArmModel()                       # 기본값은 omx_f URDF 에서 가져온 값 (kinematics.py 참고)
        d('arm.base_x', a.base_x)
        d('arm.base_height', a.base_height)
        d('arm.l2', a.l2)
        d('arm.l3', a.l3)
        d('arm.tool', a.tool)
        d('arm.tool_pitch', a.tool_pitch)    # 수직 하향 (-pi/2)
        d('arm.sign', list(a.sign))
        d('arm.offset', list(a.offset))

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        arm = ArmModel(base_x=g('arm.base_x'), base_height=g('arm.base_height'), l2=g('arm.l2'), l3=g('arm.l3'),
                       tool=g('arm.tool'), tool_pitch=g('arm.tool_pitch'),
                       sign=tuple(g('arm.sign')), offset=tuple(g('arm.offset')))
        self.arm = arm
        self.joint_names = list(g('joint_names'))
        self.frame_id = g('frame_id')
        self.gen = CommandGenerator(GenParams(
            rotation=tuple(g('rotation')), mirror_x=g('mirror_x'),
            gain_xy=g('gain_xy'), gain_z=g('gain_z'),
            ws_min=tuple(g('ws_min')), ws_max=tuple(g('ws_max')),
            max_speed=g('max_speed'), max_joint_speed=g('max_joint_speed'), max_joint_lead=g('max_joint_lead'),
            timeout_s=g('timeout_s'), home_xyz=tuple(g('home_xyz')),
            gripper_lock_s=g('gripper_lock_s'), require_joint_state=g('require_joint_state'),
            edge_band=g('edge_band'), edge_speed=g('edge_speed'), frame_h=g('frame_h'),
            arm=arm))

        self.hand = None
        self.hand_stamp = None
        self.joints_meas = None
        self.last_state = None

        # 인식 노드와 같은 QoS (README: Reliable, KeepLast(1))
        qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                         history=HistoryPolicy.KEEP_LAST, depth=1)
        self.create_subscription(HandState, '/hand/state', self.on_hand, qos)
        self.create_subscription(JointState, '/joint_states', self.on_joint, 10)
        self.pub = self.create_publisher(RobotCmd, '/robot/cmd_raw', 10)
        self.pub_state = self.create_publisher(String, '/hand_to_robot/state', 10)
        self.create_timer(1.0 / g('rate_hz'), self.tick)
        self.get_logger().info('command_node started (timeout %.2fs, confidence 는 사용하지 않음)' % g('timeout_s'))

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def on_hand(self, msg):
        self.hand_stamp = msg.header.stamp          # 카메라 프레임 획득 시각을 그대로 전달
        self.hand = HandInput(bool(msg.hand_detected), float(msg.x), float(msg.y),
                              int(msg.mode), int(msg.gripper), self.now())

    def on_joint(self, msg):
        pos = dict(zip(msg.name, msg.position))
        if all(n in pos for n in self.joint_names):
            self.joints_meas = [float(pos[n]) for n in self.joint_names]

    def tick(self):
        ee = fk(self.joints_meas, self.arm) if self.joints_meas else None
        cmd = self.gen.update(self.hand, self.now(), ee, self.joints_meas)

        out = RobotCmd()
        out.header.stamp = self.hand_stamp if self.hand_stamp is not None \
            else self.get_clock().now().to_msg()
        out.header.frame_id = self.frame_id
        out.hold = cmd.hold
        out.target_xyz.x, out.target_xyz.y, out.target_xyz.z = cmd.target
        out.joint_positions = [float(v) for v in cmd.joints]
        out.gripper_cmd = float(cmd.gripper)
        self.pub.publish(out)                       # IDLE/HOLD 에서도 30Hz 로 계속 발행 (로봇 워치독용)

        if cmd.state != self.last_state:
            self.last_state = cmd.state
            self.pub_state.publish(String(data=cmd.state))
            self.get_logger().info('state -> %s' % cmd.state)


def main():
    rclpy.init()
    node = CommandNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
