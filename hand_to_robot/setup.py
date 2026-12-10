from setuptools import find_packages, setup

package_name = 'hand_to_robot'

setup(
    name=package_name,
    version='0.2.0',
    packages=find_packages(exclude=['test']) + ['hand_teleop'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/hand_to_robot.launch.py', 'launch/omx_ai_bringup.launch.py']),
        ('share/' + package_name + '/urdf', ['urdf/omx_f_teleop.urdf.xacro', 'urdf/omx_f_teleop.ros2_control.xacro']),
        ('share/' + package_name + '/config', ['config/params.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Team The-Hand',
    maintainer_email='todo@example.com',
    description='Hand state to robot arm command generation',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'command_node = hand_to_robot.command_node:main',
            'fake_hand_node = hand_to_robot.fake_hand_node:main',
            'bridge_node = hand_to_robot.bridge_node:main',
        ],
    },
)
