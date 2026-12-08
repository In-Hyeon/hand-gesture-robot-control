"""임시 브리지: RobotCmd -> JointTrajectory.
!! 안전 모듈(SafetyGate)이 연결되기 전까지 시뮬레이션 시험용 !!
로봇 구성별 기본값은 launch 의 variant 인자로 정한다 (launch/hand_to_robot.launch.py).
  omx_f_follower_ai(OMX-AI): 6관절 궤적(그리퍼 포함), 입력 토픽 /leader/joint_trajectory
  omx_f                    : 5관절 궤적 /arm_controller/joint_trajectory, 그리퍼는 별도 액션(미구현)
그리퍼 열림/닫힘 값(gripper_open/gripper_close)이 같으면 그리퍼는 움직이지 않는다(미설정). 시뮬레이션에서 확인한 값을 넣을 것.
"""
import rclpy
from builtin_interfaces.msg import Duration
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from robot_cmd_msgs.msg import RobotCmd

from .core.trajectory import TrajectoryBuilder


class BridgeNode(Node):
    def __init__(self):
        super().__init__('bridge_node')
        self.declare_parameter('input_topic', '/robot/cmd_raw')      # 안전 모듈 연결 후 변경
        self.declare_parameter('arm_topic', '/leader/joint_trajectory')
        self.declare_parameter('arm_joint_names', ['joint1', 'joint2', 'joint3', 'joint4', 'joint5'])
        self.declare_parameter('use_gripper_joint', True)
        self.declare_parameter('gripper_joint_name', 'gripper_joint_1')
        self.declare_parameter('gripper_open', 0.0)                   # TODO: 시뮬레이션/실물에서 확인
        self.declare_parameter('gripper_close', 0.0)                  # TODO: 시뮬레이션/실물에서 확인
        self.declare_parameter('time_from_start_s', 0.15)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.names = list(g('arm_joint_names'))
        self.use_grip = bool(g('use_gripper_joint'))
        if self.use_grip:
            self.names.append(g('gripper_joint_name'))
        self.tfs = float(g('time_from_start_s'))
        self.builder = TrajectoryBuilder(len(g('arm_joint_names')), self.use_grip,
                                         float(g('gripper_open')), float(g('gripper_close')))
        self.pub = self.create_publisher(JointTrajectory, g('arm_topic'), 10)
        self.create_subscription(RobotCmd, g('input_topic'), self.on_cmd, 10)
        self.warned = False
        if self.use_grip and not self.builder.gripper_configured:
            self.get_logger().warn('gripper_open == gripper_close: 그리퍼는 움직이지 않습니다 (값 미설정)')
        self.get_logger().info('bridge_node: %s -> %s' % (g('input_topic'), g('arm_topic')))

    def on_cmd(self, msg):
        pos = self.builder.build(bool(msg.hold), list(msg.joint_positions), float(msg.gripper_cmd))
        if pos is None:
            return
        traj = JointTrajectory()
        traj.header.stamp = self.get_clock().now().to_msg()
        traj.joint_names = self.names
        pt = JointTrajectoryPoint()
        pt.positions = pos
        sec = int(self.tfs)
        pt.time_from_start = Duration(sec=sec, nanosec=int((self.tfs - sec) * 1e9))
        traj.points = [pt]
        self.pub.publish(traj)
        if not self.use_grip and not self.warned and msg.gripper_cmd != 0.0:
            self.warned = True
            self.get_logger().warn('이 구성(omx_f)의 그리퍼는 별도 액션 컨트롤러입니다 - 브리지에는 아직 구현되지 않았습니다 (TODO)')


def main():
    rclpy.init()
    node = BridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
