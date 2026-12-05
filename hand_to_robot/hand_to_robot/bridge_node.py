"""임시 브리지: RobotCmd -> JointTrajectory.
!! 안전 감시 노드/제어 인터페이스가 생기기 전까지 시뮬레이션 시험용 !!
   기본 토픽/관절 이름은 추정값이다. 실제 컨트롤러 설정을 확인해 params.yaml 에서 바꿀 것.
   그리퍼는 컨트롤러 종류를 확인한 뒤 구현해야 한다 (TODO).
"""
import rclpy
from builtin_interfaces.msg import Duration
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from robot_cmd_msgs.msg import RobotCmd


class BridgeNode(Node):
    def __init__(self):
        super().__init__('bridge_node')
        self.declare_parameter('input_topic', '/robot/cmd_raw')      # 안전 노드 추가 후 /robot/cmd_safe
        self.declare_parameter('arm_topic', '/arm_controller/joint_trajectory')  # TODO: 확인 필요(추정값)
        self.declare_parameter('joint_names', ['joint1', 'joint2', 'joint3', 'joint4', 'joint5'])  # TODO
        self.declare_parameter('time_from_start_s', 0.15)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.names = list(g('joint_names'))
        self.tfs = float(g('time_from_start_s'))
        self.pub = self.create_publisher(JointTrajectory, g('arm_topic'), 10)
        self.create_subscription(RobotCmd, g('input_topic'), self.on_cmd, 10)
        self.warned = False

    def on_cmd(self, msg):
        if msg.hold or len(msg.joint_positions) != len(self.names):
            return
        traj = JointTrajectory()
        traj.header.stamp = self.get_clock().now().to_msg()
        traj.joint_names = self.names
        pt = JointTrajectoryPoint()
        pt.positions = [float(v) for v in msg.joint_positions]
        sec = int(self.tfs)
        pt.time_from_start = Duration(sec=sec, nanosec=int((self.tfs - sec) * 1e9))
        traj.points = [pt]
        self.pub.publish(traj)
        if not self.warned:
            self.warned = True
            self.get_logger().warn('그리퍼 명령은 아직 브리지에 구현되지 않았습니다 (TODO)')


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
