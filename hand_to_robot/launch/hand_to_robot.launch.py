import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    params = os.path.join(get_package_share_directory('hand_to_robot'), 'config', 'params.yaml')
    robot = LaunchConfiguration('robot')
    variant = LaunchConfiguration('variant')
    need_js = ParameterValue(PythonExpression(["'", robot, "' == 'true'"]), value_type=bool)
    is_ai = PythonExpression(["'", robot, "' == 'true' and '", variant, "' == 'omx_f_follower_ai'"])
    is_omx_f = PythonExpression(["'", robot, "' == 'true' and '", variant, "' == 'omx_f'"])
    return LaunchDescription([
        DeclareLaunchArgument('fake', default_value='true',
                              description='true: 가짜 손 입력 노드 실행'),
        DeclareLaunchArgument('robot', default_value='false',
                              description='true: 로봇(또는 시뮬레이션)과 연결, 브리지 실행, joint_states 필수'),
        DeclareLaunchArgument('variant', default_value='omx_f_follower_ai',
                              description='robot:=true 일 때 로봇 구성: omx_f_follower_ai(OMX-AI) | omx_f'),
        Node(package='hand_to_robot', executable='command_node', name='command_node',
             parameters=[params, {'require_joint_state': need_js}], output='screen'),
        Node(package='hand_to_robot', executable='fake_hand_node', name='fake_hand_node',
             parameters=[params], condition=IfCondition(LaunchConfiguration('fake')),
             output='screen'),
        # OMX-AI: 6관절 궤적(그리퍼 포함), 입력 토픽 /leader/joint_trajectory (params.yaml 의 bridge_node 값)
        Node(package='hand_to_robot', executable='bridge_node', name='bridge_node',
             parameters=[params], condition=IfCondition(is_ai), output='screen'),
        # omx_f: 5관절 궤적 /arm_controller/joint_trajectory
        Node(package='hand_to_robot', executable='bridge_node', name='bridge_node',
             parameters=[params, {'arm_topic': '/arm_controller/joint_trajectory', 'use_gripper_joint': False}],
             condition=IfCondition(is_omx_f), output='screen'),
    ])
