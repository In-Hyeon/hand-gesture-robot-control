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
    need_js = ParameterValue(PythonExpression(["'", robot, "' == 'true'"]), value_type=bool)
    return LaunchDescription([
        DeclareLaunchArgument('fake', default_value='true',
                              description='true: 가짜 손 입력 노드 실행'),
        DeclareLaunchArgument('robot', default_value='false',
                              description='true: 로봇(또는 시뮬레이션)과 연결, 브리지 실행, joint_states 필수'),
        Node(package='hand_to_robot', executable='command_node', name='command_node',
             parameters=[params, {'require_joint_state': need_js}], output='screen'),
        Node(package='hand_to_robot', executable='fake_hand_node', name='fake_hand_node',
             parameters=[params], condition=IfCondition(LaunchConfiguration('fake')),
             output='screen'),
        Node(package='hand_to_robot', executable='bridge_node', name='bridge_node',
             parameters=[params], condition=IfCondition(robot), output='screen'),
    ])
