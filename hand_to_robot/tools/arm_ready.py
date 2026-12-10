"""실물 OMX-AI bringup 직후 준비: 현재 자세 유지 -> 토크 켜기 -> 준비 자세(그리퍼 수직 하향)로 천천히 이동.

ROBOTIS 설정(disable_torque_at_init)이라 bringup 직후엔 토크가 꺼져 있다. 그냥 토크를 켜면 컨트롤러가 기억하는
마지막 목표로 팔이 튈 수 있어서, 먼저 현재 자세를 목표로 보낸 뒤 켠다.
우리 노드(브리지)가 꺼져 있거나 RUNNING 이 아닐 때만 실행한다. 진행자는 전원 스위치에서 대기.

    python3 hand_to_robot/tools/arm_ready.py            # 준비 자세 (앞 16cm, 높이 10cm)
    python3 hand_to_robot/tools/arm_ready.py --stay     # 토크만 켜고 그 자리 유지
"""
import sys
import time

import rclpy
from builtin_interfaces.msg import Duration
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5']
READY = [0.0, -0.274, 0.256, 1.589, 0.0]   # ik((0.16, 0.0, 0.10)), params.yaml home_xyz
TOPIC = '/leader/joint_trajectory'
TORQUE_SRV = '/dynamixel_hardware_interface/set_dxl_torque'


def main():
    rclpy.init()
    node = Node('arm_ready')
    joints = {}
    node.create_subscription(JointState, '/joint_states', lambda m: joints.update(zip(m.name, m.position)), 10)
    pub = node.create_publisher(JointTrajectory, TOPIC, 10)
    torque = node.create_client(SetBool, TORQUE_SRV)

    def spin(sec):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.02)

    def send(q, sec):
        pub.publish(JointTrajectory(joint_names=JOINTS, points=[
            JointTrajectoryPoint(positions=list(q), time_from_start=Duration(sec=sec))]))

    spin(1.5)
    if not all(j in joints for j in JOINTS):
        sys.exit('no /joint_states: bringup(T1) 이 켜져 있는지 확인')
    if not torque.wait_for_service(timeout_sec=3.0):
        sys.exit(f'{TORQUE_SRV} 없음: 실물 bringup 이 아님')

    here = [joints[j] for j in JOINTS]
    print('1) 현재 자세 유지:', [round(v, 3) for v in here])
    send(here, 1)
    spin(1.5)

    print('2) 토크 켜기')
    future = torque.call_async(SetBool.Request(data=True))
    rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)
    result = future.result()
    print('   ', result.message if result else 'timeout')
    if result is None or not result.success and 'already' not in result.message:
        sys.exit('토크를 켜지 못함: T1 로그 확인')
    spin(1.0)

    if '--stay' not in sys.argv:
        print('3) 준비 자세로 이동 (5초)')
        send(READY, 5)
        spin(6.0)
    print('완료:', [round(joints[j], 3) for j in JOINTS])
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
